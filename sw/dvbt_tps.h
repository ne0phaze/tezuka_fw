// DVB-T TPS (Transmission Parameter Signalling) frame decoder, ETSI EN 300 744 4.6.
//
// The RX core (fpga/dvbt/rtl/pilot_eq.v) DBPSK-decodes the 17 TPS carriers, aligns
// on the sync word and latches each complete 68-bit frame s0..s67 into three
// registers (RX 0x40 TPS_LO, 0x44 TPS_MID, 0x48 TPS_STAT; CAP_VER bit 4). This header
// checks such a frame (sync word, length indicator, BCH(67,53) parity) and unpacks
// the transmitter's parameters. Shared by dvbt_rx_daemon and the Verilator bench
// fpga/dvbt/sim/tb_dvbt_rx_axi.cpp; the encoder side is fpga/dvbt/rtl/dvbt_tx_tps.v.
#ifndef DVBT_TPS_H
#define DVBT_TPS_H

#include <stdint.h>

typedef struct {
    int valid;          // 1 = sync word, length indicator and BCH parity all check
    int frame_num;      // 0..3 within the superframe
    int constellation;  // 0 = QPSK, 1 = 16-QAM, 2 = 64-QAM, 3 = reserved
    int hierarchy;      // 0 = non-hierarchical
    int rate_hp;        // 0 = 1/2, 1 = 2/3, 2 = 3/4, 3 = 5/6, 4 = 7/8, 5..7 reserved
    int rate_lp;
    int gi;             // 0 = 1/32, 1 = 1/16, 2 = 1/8, 3 = 1/4
    int mode;           // 0 = 2K, 1 = 8K
    int length;         // length indicator: 23 (no cell id) or 31 (with cell id)
    int cell_id_byte;   // s40..s47 when length == 31, else 0
} DvbtTps;

// Bit s<i> (i = 0..67) of a frame latched as in the RX core: s0 in bit 67, s67 in bit 0,
// lo = bits [31:0], mid = bits [63:32], stat[3:0] = bits [67:64].
static inline int dvbt_tps_bit(uint32_t lo, uint32_t mid, uint32_t stat, int i) {
    int b = 67 - i;
    if (b < 32) return (int)((lo >> b) & 1U);
    if (b < 64) return (int)((mid >> (b - 32)) & 1U);
    return (int)((stat >> (b - 64)) & 1U);
}

static inline unsigned dvbt_tps_field(uint32_t lo, uint32_t mid, uint32_t stat, int first, int n) {
    unsigned v = 0;
    for (int i = 0; i < n; ++i) v = (v << 1) | (unsigned)dvbt_tps_bit(lo, mid, stat, first + i);
    return v;
}

// Decode one frame. Returns 1 when it is valid (and fills *t), 0 otherwise.
static inline int dvbt_tps_decode(uint32_t lo, uint32_t mid, uint32_t stat, DvbtTps* t) {
    t->valid = 0;
    unsigned sync = dvbt_tps_field(lo, mid, stat, 1, 16);
    if (sync != 0x35EEU && sync != 0xCA11U) return 0;
    unsigned len = dvbt_tps_field(lo, mid, stat, 17, 6);
    if (len != 23U && len != 31U) return 0;

    // BCH(67,53): shortened BCH(127,113), g(x) = x^14 + x^9 + x^8 + x^6 + x^5 + x^4 + x^2 + x + 1,
    // over the information bits s1..s53 (s1 first); s54..s67 carry the parity.
    unsigned par = 0;
    for (int i = 1; i <= 53; ++i) {
        unsigned fb = ((par >> 13) & 1U) ^ (unsigned)dvbt_tps_bit(lo, mid, stat, i);
        par = ((par << 1) & 0x3FFFU) ^ (fb ? 0x0377U : 0U);
    }
    if (par != dvbt_tps_field(lo, mid, stat, 54, 14)) return 0;

    t->length        = (int)len;
    t->frame_num     = (int)dvbt_tps_field(lo, mid, stat, 23, 2);
    t->constellation = (int)dvbt_tps_field(lo, mid, stat, 25, 2);
    t->hierarchy     = (int)dvbt_tps_field(lo, mid, stat, 27, 3);
    t->rate_hp       = (int)dvbt_tps_field(lo, mid, stat, 30, 3);
    t->rate_lp       = (int)dvbt_tps_field(lo, mid, stat, 33, 3);
    t->gi            = (int)dvbt_tps_field(lo, mid, stat, 36, 2);
    t->mode          = (int)dvbt_tps_field(lo, mid, stat, 38, 2);
    t->cell_id_byte  = (len == 31U) ? (int)dvbt_tps_field(lo, mid, stat, 40, 8) : 0;
    t->valid = 1;
    return 1;
}

// Same transmission parameters (the frame number and cell id byte change from frame to frame)
static inline int dvbt_tps_same_params(const DvbtTps* a, const DvbtTps* b) {
    return a->constellation == b->constellation && a->hierarchy == b->hierarchy &&
           a->rate_hp == b->rate_hp && a->rate_lp == b->rate_lp &&
           a->gi == b->gi && a->mode == b->mode;
}

static inline const char* dvbt_tps_const_str(int c) {
    switch (c) { case 0: return "QPSK"; case 1: return "16-QAM"; case 2: return "64-QAM"; default: return "reserved"; }
}
static inline const char* dvbt_tps_rate_str(int r) {
    switch (r) { case 0: return "1/2"; case 1: return "2/3"; case 2: return "3/4";
                 case 3: return "5/6"; case 4: return "7/8"; default: return "reserved"; }
}
static inline const char* dvbt_tps_gi_str(int g) {
    switch (g & 3) { case 0: return "1/32"; case 1: return "1/16"; case 2: return "1/8"; default: return "1/4"; }
}

#endif // DVBT_TPS_H
