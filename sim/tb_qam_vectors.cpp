// ============================================================================
// Golden-vector bench for the QAM receive path (make_qam_vectors.py output)
// ============================================================================
// Built twice by run_checks.sh, with -DTB_DEMAP or -DTB_DEINT:
//   TB_DEMAP: rtl/dvbt_qam_demap.v (W = 20) fed every carrier of carriers.i32;
//             its y0..y(v-1) must equal llr.i32 exactly (integer model of
//             dvbt_qam_softbits_ref.py)
//   TB_DEINT: rtl/sym_deinterleaver.v fed llr.i32 saturated to 8 bits (as
//             pilot_eq.v does), one carrier per clock in pilot_eq output order,
//             with sym_odd.u8; its groups x0..x(v-1) must equal serial.i32
//             saturated the same way, symbol after symbol
//   tb <vector dir>        (v and nsym from meta.json)
// ============================================================================
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "verilated.h"
#ifdef TB_DEMAP
#include "Vdvbt_qam_demap.h"
#else
#include "Vsym_deinterleaver.h"
#endif

template <typename T>
static std::vector<T> load(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) { std::fprintf(stderr, "cannot open %s\n", path.c_str()); std::exit(2); }
    std::vector<char> raw((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    std::vector<T> v(raw.size() / sizeof(T));
    std::copy(raw.begin(), raw.begin() + v.size() * sizeof(T), reinterpret_cast<char*>(v.data()));
    return v;
}

static int json_int(const std::string& js, const char* key) {
    std::string k = std::string("\"") + key + "\":";
    size_t p = js.find(k);
    if (p == std::string::npos) { std::fprintf(stderr, "meta.json: no %s\n", key); std::exit(2); }
    return std::atoi(js.c_str() + p + k.size());
}

static inline int sat8(int32_t x) { return x > 127 ? 127 : (x < -127 ? -127 : x); }

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    if (argc < 2) { std::fprintf(stderr, "usage: tb <vector dir>\n"); return 2; }
    const std::string dir = argv[1];
    std::ifstream mf(dir + "/meta.json");
    std::stringstream ss; ss << mf.rdbuf();
    const std::string meta = ss.str();
    const int v = json_int(meta, "v");
    const int nsym = json_int(meta, "nsym");
    const int constel = v == 4 ? 1 : (v == 6 ? 2 : 0);
    const int N = 1512;
    auto llr = load<int32_t>(dir + "/llr.i32");
    if ((int)llr.size() != nsym * N * v) { std::fprintf(stderr, "llr.i32 size\n"); return 2; }

#ifdef TB_DEMAP
    auto car = load<int32_t>(dir + "/carriers.i32");
    Vdvbt_qam_demap dut;
    dut.constel = constel;
    long errs = 0, n = 0;
    for (int s = 0; s < nsym; ++s) {
        for (int q = 0; q < N; ++q) {
            const int32_t* c = &car[(static_cast<size_t>(s) * N + q) * 3];
            dut.zr = static_cast<uint32_t>(c[0]) & 0xFFFFF;
            dut.zi = static_cast<uint32_t>(c[1]) & 0xFFFFF;
            dut.hh = static_cast<uint32_t>(c[2]) & 0xFFFFF;
            dut.eval();
            const uint32_t y[6] = {dut.y0, dut.y1, dut.y2, dut.y3, dut.y4, dut.y5};
            for (int e = 0; e < v; ++e) {
                int32_t got = static_cast<int32_t>(y[e] << 10) >> 10;   // 22-bit signed
                int32_t exp = llr[(static_cast<size_t>(s) * N + q) * v + e];
                if (got != exp && errs++ < 5)
                    std::printf("[demap] sym %d q %d y%d: got %d expected %d\n", s, q, e, got, exp);
                ++n;
            }
        }
    }
    std::printf("[demap] %s: %ld LLRs, %ld mismatches -> %s\n", dir.c_str(), n, errs, errs ? "FAIL" : "PASS");
    return errs ? 1 : 0;
#else
    auto ser = load<int32_t>(dir + "/serial.i32");
    auto odd = load<uint8_t>(dir + "/sym_odd.u8");
    Vsym_deinterleaver dut;
    dut.clk = 0; dut.rst_n = 0; dut.constel = constel; dut.in_valid = 0;
    auto tick = [&]() { dut.clk = 1; dut.eval(); dut.clk = 0; dut.eval(); };
    for (int i = 0; i < 8; ++i) tick();
    dut.rst_n = 1;
    std::vector<int> got;
    got.reserve(static_cast<size_t>(nsym) * N * v);
    auto capture = [&]() {
        if (dut.grp_valid) {
            uint64_t g = dut.grp_llr;
            for (int k = 0; k < v; ++k) got.push_back(static_cast<int8_t>((g >> (8 * k)) & 0xFF));
        }
    };
    for (int s = 0; s < nsym; ++s) {
        for (int q = 0; q < N; ++q) {
            uint64_t w = 0;
            for (int e = 0; e < v; ++e)
                w |= static_cast<uint64_t>(static_cast<uint8_t>(sat8(llr[(static_cast<size_t>(s) * N + q) * v + e]))) << (8 * e);
            dut.in_valid = 1; dut.in_llr = w; dut.in_q = q; dut.in_sym_odd = odd[s]; dut.in_last = (q == N - 1);
            tick(); capture();
        }
        dut.in_valid = 0; dut.in_last = 0;
        for (int i = 0; i < 700; ++i) { tick(); capture(); }   // a 6 MHz symbol is 2112 clocks
    }
    for (int i = 0; i < 2000; ++i) { tick(); capture(); }
    long errs = 0;
    const size_t n = static_cast<size_t>(nsym) * N * v;
    if (got.size() != n) std::printf("[deint] got %zu values, expected %zu\n", got.size(), n);
    for (size_t i = 0; i < n && i < got.size(); ++i)
        if (got[i] != sat8(ser[i]) && errs++ < 5)
            std::printf("[deint] sym %zu pos %zu: got %d expected %d\n", i / (N * v), i % (N * v), got[i], sat8(ser[i]));
    const bool ok = (errs == 0) && (got.size() == n);
    std::printf("[deint] %s: %zu coded bits, %ld mismatches -> %s\n", dir.c_str(), n, errs, ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
#endif
}
