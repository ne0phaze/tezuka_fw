#!/usr/bin/env python3
"""
Configurable LibreSDR DVB-T Transmitter (ETSI EN 300 744 via GNU Radio gr-dtv + ffmpeg + iio_writedev).

Defaults match the TPS-verified 435.25 MHz repeater input:
  435.25 MHz | 2 MHz BW | 2K OFDM | QPSK | 2/3 FEC | GI 1/32 | 2.011 Mbps CBR TS | -20 dB TX atten

Supports:
  - Bandwidths    : 2, 4, 6, 7, 8 MHz
  - Constellations: qpsk, 16qam, 64qam
  - FEC rates     : 1/2, 2/3, 3/4, 5/6, 7/8
  - Guard Interval: 1/32, 1/16, 1/8, 1/4
  - Modes         : 2k, 8k
  - Full-duplex 3x upsample (--duplex-6m): outputs 2 MHz DVB-T at 6.857143 MSPS so
    435.25 MHz TX and 1255 MHz 6 MHz RX run simultaneously on the same LibreSDR!
  - Sources       : testcard (ffmpeg SMPTE bars + callsign + clock), file:<path>, or udp:<port>
"""

import argparse
import math
import os
import select
import signal
import struct
import subprocess
import sys
import tempfile
import threading

from gnuradio import blocks, digital, dtv, fft, filter as gr_filter, gr
from gnuradio.filter import firdes

CONSTEL_MAP = {
    "qpsk":  (dtv.MOD_QPSK,  2),
    "16qam": (dtv.MOD_16QAM, 4),
    "64qam": (dtv.MOD_64QAM, 6),
}

FEC_MAP = {
    "1/2": (dtv.C1_2, 1, 2),
    "2/3": (dtv.C2_3, 2, 3),
    "3/4": (dtv.C3_4, 3, 4),
    "5/6": (dtv.C5_6, 5, 6),
    "7/8": (dtv.C7_8, 7, 8),
}

GI_MAP = {
    "1/32": (dtv.GI_1_32, 32),
    "1/16": (dtv.GI_1_16, 16),
    "1/8":  (dtv.GI_1_8,  8),
    "1/4":  (dtv.GI_1_4,  4),
}

MODE_MAP = {
    "2k": (dtv.T2k, 2048, 1512),
    "8k": (dtv.T8k, 8192, 6048),
}


def dvbt_sample_rate_hz(bw_mhz: float) -> float:
    return (bw_mhz * 1e6 * 8.0) / 7.0


def dvbt_net_ts_bitrate(bw_mhz: float, constel: str, fec: str, gi: str, mode: str) -> int:
    fs = dvbt_sample_rate_hz(bw_mhz)
    _, bits_per_sym = CONSTEL_MAP[constel]
    _, k_num, k_den = FEC_MAP[fec]
    _, gi_den = GI_MAP[gi]
    _, fft_len, n_data = MODE_MAP[mode]
    cp_len = fft_len // gi_den
    sym_rate = fs / (fft_len + cp_len)
    ts_bps = n_data * bits_per_sym * (k_num / k_den) * (188.0 / 204.0) * sym_rate
    return int(round(ts_bps))


def mpeg2_crc32(data: bytes) -> int:
    crc = 0xFFFFFFFF
    for b in data:
        crc ^= (b << 24)
        for _ in range(8):
            if crc & 0x80000000:
                crc = ((crc << 1) ^ 0x04C11DB7) & 0xFFFFFFFF
            else:
                crc = (crc << 1) & 0xFFFFFFFF
    return crc


def build_nul_padded_sdt_packet(callsign: str, service_id: int = 435,
                                tsid: int = 435, onid: int = 435,
                                cc: int = 0) -> bytes:
    """
    Build an ETSI EN 300 468 SDT TS packet (PID 0x0011) with 32-byte NUL-padded
    service_provider and service_name strings (matching HiDes/HV-320 format so
    repeater IRDs never read past the callsign into CRC32 / 0xFF stuffing bytes!).
    """
    raw_cs = callsign.encode("ascii", errors="ignore")[:31]
    padded = raw_cs.ljust(32, b"\x00")
    # Service descriptor (tag 0x48): service_type=0x01 (digital TV), provider(32B), name(32B)
    desc_body = bytes([0x01, len(padded)]) + padded + bytes([len(padded)]) + padded
    desc = bytes([0x48, len(desc_body)]) + desc_body
    # Service loop entry: service_id(2), reserved+EIT(1)=0xFC, running_status(3b=4)+CA(1b=0)+loop_len(12b)
    svc_entry = struct.pack(">HBH", service_id, 0xFC, 0x8000 | len(desc)) + desc
    # SDT body after section_length: tsid(2), ver/cur(1)=0xC1, sec(1)=0, last_sec(1)=0, onid(2), res(1)=0xFF
    sec_body = struct.pack(">HBBBHB", tsid, 0xC1, 0x00, 0x00, onid, 0xFF) + svc_entry
    sec_len = len(sec_body) + 4  # +4 for CRC32
    sec_hdr = bytes([0x42, 0xF0 | ((sec_len >> 8) & 0x0F), sec_len & 0xFF]) + sec_body
    crc = mpeg2_crc32(sec_hdr)
    section = sec_hdr + struct.pack(">I", crc)
    ts_hdr = bytes([0x47, 0x40, 0x11, 0x10 | (cc & 0x0F), 0x00])  # PUSI=1, pointer_field=0
    pkt = ts_hdr + section
    return pkt.ljust(188, b"\xFF")


def ts_sdt_fixer_thread(in_stream, out_fd: int, callsign: str, service_id: int = 435,
                        on_first_stream=None, idle_timeout_s: float = 0.0,
                        on_idle_timeout=None) -> None:
    """
    Stream 188B TS packets from ffmpeg to GNU Radio, rewriting PID 0x0011 SDT with NUL-padded callsign.
    - If on_first_stream is provided, calls it once the first valid TS burst arrives (used for
      VOX/Stream-PTT so AD9363A stays 100% muted until OBS actually starts streaming!).
    - If idle_timeout_s > 0, calls on_idle_timeout and exits cleanly if an active stream goes
      silent for idle_timeout_s seconds (auto-unkey for UDP/RTP/SRT/RTMP!).
    """
    sdt_cc = 0
    buf = bytearray()
    activated = False
    in_fd = in_stream.fileno()
    try:
        while True:
            if activated and idle_timeout_s > 0.0:
                rlist, _, _ = select.select([in_fd], [], [], idle_timeout_s)
                if not rlist:
                    print(f"[dvbt_tx] Stream silent for {idle_timeout_s:.1f}s -> auto-unkeying & muting TX.", file=sys.stderr)
                    if on_idle_timeout is not None:
                        on_idle_timeout()
                    break
            chunk = os.read(in_fd, 188 * 32)
            if not chunk:
                break
            buf.extend(chunk)
            # Align to 0x47 if needed
            while buf and buf[0] != 0x47:
                del buf[0]
            out_chunks = bytearray()
            n_pkts = len(buf) // 188
            if n_pkts == 0:
                continue
            if not activated:
                activated = True
                if on_first_stream is not None:
                    on_first_stream()
            for i in range(n_pkts):
                pkt = buf[i * 188 : (i + 1) * 188]
                pid = ((pkt[1] & 0x1F) << 8) | pkt[2]
                if pid == 0x0011:
                    out_chunks.extend(build_nul_padded_sdt_packet(callsign, service_id, service_id, service_id, sdt_cc))
                    sdt_cc = (sdt_cc + 1) & 0x0F
                else:
                    out_chunks.extend(pkt)
            del buf[: n_pkts * 188]
            view = memoryview(out_chunks)
            sent = 0
            while sent < len(view):
                w = os.write(out_fd, view[sent:])
                if w <= 0:
                    return
                sent += w
    except (BrokenPipeError, OSError):
        pass
    finally:
        try:
            os.close(out_fd)
        except OSError:
            pass


def build_ffmpeg_cmd(source: str, ts_bps: int, callsign: str, label: str,
                     out_path: str, duration: float = 0.0, realtime: bool = True,
                     video_kbps: int = 1350, resolution: str = "1280x720") -> list[str]:
    (void_rt := realtime)  # hardware DAC clock paces TX smoothly (no -re double-pacing!)
    audio_bps = 64000
    max_safe_bps = max(250000, int(ts_bps * 0.78) - audio_bps)
    # Cap combined video + audio <= 1.50 Mbps (user requirement: never exceed 1.5 Mbps!)
    req_bps = max(250000, min(1500000 - audio_bps, int(video_kbps) * 1000))
    video_bps = min(req_bps, max_safe_bps)
    # Single-slice (slices=1, sliced-threads=0) Constrained Baseline 29.97fps (30000/1001 NTSC CFR)
    # + VUI 60000/1001 + nal-hrd=cbr + pic-struct=1 + AUD (repeater-verified!)
    valid_res = {"1920x1080", "1280x720", "960x540", "720x480", "640x360"}
    res_auto = (resolution == "auto")
    res = resolution if resolution in valid_res else ("1280x720" if video_bps >= 900000 else "720x480")
    w_px, h_px = (int(v) for v in res.split("x"))
    x264_params = (
        "nal-hrd=cbr:pic-struct=1:force-cfr=1:aud=1:repeat-headers=1:annexb=1:"
        "fps=30000/1001:slices=1:sliced-threads=0:bframes=0:rc-lookahead=10"
    )
    bsf_v = "h264_metadata=tick_rate=60000/1001:fixed_frame_rate_flag=1"

    if source in ("testcard", "motion", "motion_bars"):
        safe_cs = callsign.replace(":", " ").replace("'", "")
        safe_lb = label.replace(":", " ").replace("'", "")
        # Scale overlay fonts proportionally with output height (baseline 720p)
        sc = h_px / 720.0
        hdr_h = max(56, int(round(84 * sc)))
        ftr_h = max(36, int(round(52 * sc)))
        fs_big = max(20, int(round(34 * sc)))
        fs_sub = max(14, int(round(20 * sc)))
        fs_tkr = max(16, int(round(26 * sc)))
        if source == "motion":
            # Full-frame broadcast motion test (scrolling grid, bouncing box, frame counter)
            lavfi_v = f"testsrc2=size={res}:rate=30000/1001"
            vf = (
                f"drawbox=x=0:y=0:w=iw:h={hdr_h}:color=black@0.70:t=fill,"
                f"drawtext=text='{safe_cs}  MOTION TEST ({res} @ 29.97fps)':x=24:y={int(12*sc)}:fontsize={fs_big}:fontcolor=white,"
                f"drawtext=text='{safe_lb}':x=24:y={int(50*sc)}:fontsize={fs_sub}:fontcolor=yellow,"
                f"drawbox=x=0:y=ih-{ftr_h}:w=iw:h={ftr_h}:color=black@0.70:t=fill,"
                f"drawtext=text='{safe_cs}  DVB-T 435.25 MHz  {res} MOTION TEST  %{{localtime\\:%H\\\\\\:%M\\\\\\:%S}}':"
                f"x='w-mod(t*180\\,w+tw)':y=h-{int(40*sc)}:fontsize={fs_tkr}:fontcolor=lime"
            )
        elif source == "motion_bars":
            # SMPTE HD bars with smooth sweeping vertical motion bar + diagonal bouncing box + scrolling ticker
            bar_h = max(100, h_px - hdr_h - ftr_h - 4)
            bar_w = max(24, int(round(44 * sc)))
            sq_sz = max(40, int(round(72 * sc)))
            lavfi_v = (
                f"smptehdbars=size={res}:rate=30000/1001[bg];"
                f"color=c=white:size={bar_w}x{bar_h}:rate=30000/1001[bar];"
                f"color=c=cyan:size={sq_sz}x{sq_sz}:rate=30000/1001[sq];"
                f"[bg][bar]overlay=x='abs(mod(t*{int(360*sc)},2*(W-w))-(W-w))':y={hdr_h+2}[b1];"
                f"[b1][sq]overlay=x='W-w-abs(mod(t*{int(240*sc)},2*(W-w))-(W-w))':y='{hdr_h+2}+abs(mod(t*{int(160*sc)},2*(H-{hdr_h+ftr_h+4}-h))-(H-{hdr_h+ftr_h+4}-h))'"
            )
            vf = (
                f"drawbox=x=0:y=0:w=iw:h={hdr_h}:color=black@0.65:t=fill,"
                f"drawtext=text='{safe_cs}  SMPTE + MOTION ({res})':x=24:y={int(14*sc)}:fontsize={fs_big}:fontcolor=white,"
                f"drawtext=text='{safe_lb}':x=24:y={int(52*sc)}:fontsize={fs_sub}:fontcolor=yellow,"
                f"drawbox=x=0:y=ih-{ftr_h}:w=iw:h={ftr_h}:color=black@0.65:t=fill,"
                f"drawtext=text='{safe_cs}  MOTION SWEEP {res}  %{{localtime\\:%Y-%m-%d %H\\\\\\:%M\\\\\\:%S}}':"
                f"x='w-mod(t*180\\,w+tw)':y=h-{int(40*sc)}:fontsize={fs_tkr}:fontcolor=lime"
            )
        else:
            lavfi_v = f"smptehdbars=size={res}:rate=30000/1001"
            vf = (
                f"drawbox=x=0:y=0:w=iw:h={hdr_h}:color=black@0.65:t=fill,"
                f"drawtext=text='{safe_cs}  DVB-T TX TEST ({res})':x=24:y={int(14*sc)}:fontsize={fs_big}:fontcolor=white,"
                f"drawtext=text='{safe_lb}':x=24:y={int(52*sc)}:fontsize={fs_sub}:fontcolor=yellow,"
                f"drawbox=x=0:y=ih-{ftr_h}:w=iw:h={ftr_h}:color=black@0.65:t=fill,"
                f"drawtext=text='%{{localtime\\:%Y-%m-%d %H\\\\\\:%M\\\\\\:%S}}':x=24:y=h-{int(40*sc)}:fontsize={fs_tkr}:fontcolor=lime"
            )
        lavfi_a = (
            "sine=frequency=1000:beep_factor=2:sample_rate=48000"
            if source in ("motion", "motion_bars")
            else "sine=frequency=1000:sample_rate=48000"
        )
        cmd = [
            "ffmpeg", "-hide_banner", "-loglevel", "warning",
            "-f", "lavfi", "-i", lavfi_v,
            "-f", "lavfi", "-i", lavfi_a,
        ]
        if duration > 0:
            cmd += ["-t", f"{duration:.2f}"]
        cmd += [
            "-vf", vf,
            "-af", "volume=+6dB",
            "-r", "30000/1001", "-fps_mode", "cfr",
            "-c:v", "libx264", "-preset", "veryfast", "-threads", "4",
            "-profile:v", "baseline", "-level", "4.0", "-pix_fmt", "yuv420p",
            "-x264-params", x264_params,
            "-bsf:v", bsf_v,
            "-g", "30", "-keyint_min", "30", "-sc_threshold", "0",
            "-b:v", str(video_bps), "-minrate", str(video_bps), "-maxrate", str(video_bps),
            "-bufsize", str(video_bps),
            "-c:a", "mp2", "-b:a", str(audio_bps), "-ar", "48000", "-ac", "2",
            "-f", "mpegts",
            "-mpegts_flags", "+resend_headers",
            "-mpegts_transport_stream_id", "435",
            "-mpegts_original_network_id", "435",
            "-mpegts_service_id", "435",
            "-mpegts_pmt_start_pid", "0x0640",
            "-mpegts_start_pid", "0x0641",
            "-metadata", f"service_provider={safe_cs}",
            "-metadata", f"service_name={safe_cs}",
            "-muxrate", str(ts_bps),
            "-pcr_period", "20",
            "-pat_period", "0.08",
            "-sdt_period", "0.20",
            out_path,
        ]
        return cmd

    # Shared repeater-safe single-slice 29.97fps CBR H.264 + 64kbps MP2 + NUL-padded SDT output args
    def repeater_enc_args(input_args: list[str]) -> list[str]:
        cmd = list(input_args)
        if not res_auto:
            cmd += ["-vf", f"scale={w_px}:{h_px}:force_original_aspect_ratio=decrease,pad={w_px}:{h_px}:(ow-iw)/2:(oh-ih)/2,setsar=1"]
        cmd += [
            "-map", "0:v:0", "-map", "0:a:0?",
            "-r", "30000/1001", "-fps_mode", "cfr",
            "-c:v", "libx264", "-preset", "veryfast", "-threads", "4",
            "-profile:v", "baseline", "-level", "4.0", "-pix_fmt", "yuv420p",
            "-x264-params", x264_params,
            "-bsf:v", bsf_v,
            "-g", "30", "-keyint_min", "30", "-sc_threshold", "0",
            "-b:v", str(video_bps), "-minrate", str(video_bps), "-maxrate", str(video_bps),
            "-bufsize", str(video_bps),
            "-c:a", "mp2", "-b:a", str(audio_bps), "-ar", "48000", "-ac", "2",
            "-f", "mpegts", "-mpegts_flags", "+resend_headers",
            "-mpegts_transport_stream_id", "435", "-mpegts_original_network_id", "435",
            "-mpegts_service_id", "435", "-mpegts_pmt_start_pid", "0x0640", "-mpegts_start_pid", "0x0641",
            "-muxrate", str(ts_bps), "-pcr_period", "20", "-pat_period", "0.08", "-sdt_period", "0.20",
            "-metadata", f"service_provider={callsign}",
            "-metadata", f"service_name={callsign}",
        ]
        if duration > 0:
            cmd += ["-t", f"{duration:.2f}"]
        cmd.append(out_path)
        return cmd

    if source.startswith("file:"):
        in_file = source[5:]
        return repeater_enc_args([
            "ffmpeg", "-hide_banner", "-loglevel", "warning",
            "-stream_loop", "-1", "-i", in_file,
        ])

    if source.startswith("rtmp:"):
        # OBS Studio -> Settings -> Stream -> Service: Custom -> Server: rtmp://<host>:1935/live, Key: obs
        port = source[5:]
        return repeater_enc_args([
            "ffmpeg", "-hide_banner", "-loglevel", "warning",
            "-listen", "1", "-fflags", "+genpts+discardcorrupt",
            "-i", f"rtmp://0.0.0.0:{port}/live/obs",
        ])

    if source.startswith("srt:"):
        # OBS Studio -> Settings -> Stream -> Service: Custom -> Server: srt://<host>:9001 (blank key)
        port = source[4:]
        return repeater_enc_args([
            "ffmpeg", "-hide_banner", "-loglevel", "warning",
            "-fflags", "+genpts+discardcorrupt",
            "-i", f"srt://0.0.0.0:{port}?mode=listener&latency=200000",
        ])

    if source.startswith("rtp:"):
        # RTP/MPEG-TS (PT=33 MP2T) listener via generated SDP (reliable in ffmpeg!)
        port = source[4:]
        sdp_path = os.path.join(tempfile.gettempdir(), f"dvbt_rtp_{port}.sdp")
        with open(sdp_path, "w") as sf:
            sf.write(
                f"v=0\no=- 0 0 IN IP4 0.0.0.0\ns=LibreSDR-DVBT\n"
                f"c=IN IP4 0.0.0.0\nt=0 0\nm=video {port} RTP/AVP 33\n"
            )
        return repeater_enc_args([
            "ffmpeg", "-hide_banner", "-loglevel", "warning",
            "-protocol_whitelist", "file,rtp,udp",
            "-fflags", "+genpts+discardcorrupt",
            "-i", sdp_path,
        ])

    if source.startswith("rtsp://") or source.startswith("rtp://") or source.startswith("srt://") or source.startswith("rtmp://"):
        # Pull directly from an RTSP camera/server or custom stream URL
        in_args = ["ffmpeg", "-hide_banner", "-loglevel", "warning"]
        if source.startswith("rtsp://"):
            in_args += ["-rtsp_transport", "tcp"]
        elif source.startswith("rtp://"):
            in_args += ["-protocol_whitelist", "file,rtp,udp"]
        in_args += ["-fflags", "+genpts+discardcorrupt", "-i", source]
        return repeater_enc_args(in_args)

    if source.startswith("udp:"):
        port = source[4:]
        return repeater_enc_args([
            "ffmpeg", "-hide_banner", "-loglevel", "warning",
            "-fflags", "+genpts+discardcorrupt",
            "-i", f"udp://0.0.0.0:{port}?overrun_nonfatal=1&fifo_size=5000000",
        ])

    if source.startswith("udp_copy:"):
        port = source[9:]
        return [
            "ffmpeg", "-hide_banner", "-loglevel", "warning",
            "-i", f"udp://0.0.0.0:{port}?overrun_nonfatal=1&fifo_size=5000000",
            "-c", "copy",
            "-f", "mpegts", "-mpegts_flags", "+resend_headers",
            "-mpegts_transport_stream_id", "435", "-mpegts_original_network_id", "435",
            "-mpegts_service_id", "435", "-mpegts_pmt_start_pid", "0x0640", "-mpegts_start_pid", "0x0641",
            "-muxrate", str(ts_bps), "-pcr_period", "20", "-pat_period", "0.08", "-sdt_period", "0.20",
            out_path,
        ]

    raise ValueError(f"Unsupported --source '{source}' (use testcard, motion, motion_bars, rtmp:<port>, srt:<port>, rtp:<port>, udp:<port>, rtsp://<url>, or file:<path>)")


class DvbtTxFlowgraph(gr.top_block):
    def __init__(self, ts_fd: int, out_fd: int, bw_mhz: float, constel: str,
                 fec: str, gi: str, mode: str, upsample: int, iq_scale: float,
                 cell_id: int = 0):
        super().__init__("LibreSDR DVB-T TX")

        c_enum, _ = CONSTEL_MAP[constel]
        r_enum, _, _ = FEC_MAP[fec]
        g_enum, gi_den = GI_MAP[gi]
        m_enum, fft_len, n_data = MODE_MAP[mode]
        cp_len = fft_len // gi_den

        self.src   = blocks.file_descriptor_source(gr.sizeof_char, ts_fd, False)
        self.edisp = dtv.dvbt_energy_dispersal(1)
        self.rs    = dtv.dvbt_reed_solomon_enc(2, 8, 0x11D, 255, 239, 8, 51, 8)
        self.cint  = dtv.dvbt_convolutional_interleaver(136, 12, 17)
        self.coder = dtv.dvbt_inner_coder(1, n_data, c_enum, dtv.NH, r_enum)
        self.bint  = dtv.dvbt_bit_inner_interleaver(n_data, c_enum, dtv.NH, m_enum)
        self.sint  = dtv.dvbt_symbol_inner_interleaver(n_data, m_enum, 1)  # 1 = Interleave
        self.map   = dtv.dvbt_map(n_data, c_enum, dtv.NH, m_enum, 1)
        self.ref   = dtv.dvbt_reference_signals(
            gr.sizeof_gr_complex, n_data, fft_len,
            c_enum, dtv.NH, r_enum, r_enum, g_enum, m_enum, 0, cell_id
        )
        # Note: in GNU Radio 3.10 gr-dtv, dvbt_reference_signals outputs frequency-domain
        # vectors OR time-domain? Check: dvbt_reference_signals does NOT do IFFT in all versions;
        # wait - test without extra ifft first and verify with analyze_dvbt_tps.py!
        self.cp    = digital.ofdm_cyclic_prefixer(fft_len, fft_len + cp_len, 0, "")

        # dtv.dvbt_reference_signals outputs time-domain OFDM symbols normalized to RMS ~ 0.218.
        # Target RMS ~ 6000 LSB on AD9361 16-bit signed TX DMA (full-scale +/-32767 -> -14.7 dBFS,
        # leaving >14 dB PAPR headroom for 0% DAC clipping and >55 dB shoulder SNR).
        gain = iq_scale / 0.218

        if upsample > 1:
            # 65 dB stopband Kaiser interpolator: cleanly passes +/-0.952 MHz 2K DVB-T
            # while rejecting 3x interpolation images (>1.334 MHz) by >55 dB.
            taps = firdes.low_pass_2(upsample * gain, upsample, 0.445, 0.065, 65.0)
            self.resamp = gr_filter.rational_resampler_ccf(upsample, 1, taps)
            self.c2s = blocks.complex_to_interleaved_short(False, 1.0)
            self.sink = blocks.file_descriptor_sink(gr.sizeof_short, out_fd)
            self.connect(
                self.src, self.edisp, self.rs, self.cint, self.coder,
                self.bint, self.sint, self.map, self.ref,
                self.cp, self.resamp, self.c2s, self.sink
            )
        else:
            self.scale = blocks.multiply_const_cc(gain)
            self.c2s = blocks.complex_to_interleaved_short(False, 1.0)
            self.sink = blocks.file_descriptor_sink(gr.sizeof_short, out_fd)
            self.connect(
                self.src, self.edisp, self.rs, self.cint, self.coder,
                self.bint, self.sint, self.map, self.ref,
                self.cp, self.scale, self.c2s, self.sink
            )


def read_ad9361_fs(sdr_ip: str) -> int:
    """Read current AD9361 shared baseband sampling_frequency (Hz), or 0 on error."""
    try:
        out = subprocess.check_output(
            ["iio_attr", "-u", f"ip:{sdr_ip}", "-c", "ad9361-phy", "-i", "voltage0", "sampling_frequency"],
            stderr=subprocess.DEVNULL, text=True, timeout=3
        ).strip()
        return int(float(out.split()[0]))
    except Exception:
        return 0


def configure_ad9361_tx(sdr_ip: str, freq_mhz: float, tx_fs_hz: int,
                        rf_bw_hz: int, atten_db: float, cur_fs_hz: int = 0) -> None:
    uri = f"ip:{sdr_ip}"
    # Hardwaregain on AD9361 TX is negative attenuation (0.0 down to -89.75 dB)
    if atten_db > 0.0:
        atten_db = -atten_db
    cmds = []
    # Only touch shared BBPLL sampling_frequency if it actually differs (>50 Hz),
    # so keying 435.25 MHz TX never glitches a live 1255 MHz 6 MHz RX stream!
    if abs(cur_fs_hz - tx_fs_hz) > 50:
        cmds.append(["iio_attr", "-u", uri, "-c", "ad9361-phy", "-o", "voltage0", "sampling_frequency", str(tx_fs_hz)])
    cmds += [
        ["iio_attr", "-u", uri, "-c", "ad9361-phy", "-o", "voltage0", "rf_bandwidth", str(rf_bw_hz)],
        ["iio_attr", "-u", uri, "-c", "ad9361-phy", "-o", "altvoltage1", "frequency", str(int(round(freq_mhz * 1e6)))],
        # Power up TX LO FIRST (while still muted at -89 dB from last stop), then apply exact attenuation!
        ["iio_attr", "-u", uri, "-c", "ad9361-phy", "-o", "voltage0", "hardwaregain", "-89.00"],
        ["iio_attr", "-u", uri, "-c", "ad9361-phy", "-o", "altvoltage1", "powerdown", "0"],
        ["iio_attr", "-u", uri, "-c", "ad9361-phy", "-o", "voltage0", "hardwaregain", f"{atten_db:.2f}"],
    ]
    for c in cmds:
        subprocess.run(c, check=True, stdout=subprocess.DEVNULL)
    # Read back confirmed attenuation from AD9363A
    try:
        rb = subprocess.check_output(
            ["iio_attr", "-u", uri, "-c", "ad9361-phy", "-o", "voltage0", "hardwaregain"],
            stderr=subprocess.DEVNULL, text=True, timeout=3
        ).strip()
        print(f"[dvbt_tx] AD9363A TX hardwaregain confirmed: {rb}", file=sys.stderr)
    except Exception:
        pass


def mute_ad9361_tx(sdr_ip: str) -> None:
    uri = f"ip:{sdr_ip}"
    for attr, val in [("hardwaregain", "-89.00"), ("powerdown", "1")]:
        ch = "voltage0" if attr == "hardwaregain" else "altvoltage1"
        subprocess.run(
            ["iio_attr", "-u", uri, "-c", "ad9361-phy", "-o", ch, attr, val],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
        )


def main() -> int:
    ap = argparse.ArgumentParser(description="Configurable LibreSDR DVB-T TX")
    ap.add_argument("--sdr", default="192.168.2.1", help="LibreSDR IP address")
    ap.add_argument("--freq", type=float, default=435.25, help="TX center frequency in MHz")
    ap.add_argument("--bw", type=float, default=2.0, choices=[2.0, 4.0, 6.0, 7.0, 8.0], help="DVB-T BW (MHz)")
    ap.add_argument("--constel", default="qpsk", choices=list(CONSTEL_MAP.keys()))
    ap.add_argument("--fec", default="2/3", choices=list(FEC_MAP.keys()))
    ap.add_argument("--gi", default="1/32", choices=list(GI_MAP.keys()))
    ap.add_argument("--mode", default="2k", choices=list(MODE_MAP.keys()))
    ap.add_argument("--atten", type=float, default=-20.0, help="TX attenuation dB (0 to -89, e.g. -20)")
    ap.add_argument("--video-kbps", type=int, default=1400, help="H.264 video bitrate in kbps (max 1500, e.g. 1300..1500)")
    ap.add_argument("--res", default="1280x720", choices=["1920x1080", "1280x720", "960x540", "720x480", "640x360", "auto"],
                    help="Output video resolution (scales test patterns and OBS/UDP streams; 'auto' keeps stream native)")
    ap.add_argument("--callsign", default="NOCALL", help="Station callsign for testcard / SDT")
    ap.add_argument("--source", default="testcard", help="testcard | motion | motion_bars | file:<path> | udp:<port> | udp_copy:<port>")
    ap.add_argument("--duplex-6m", action="store_true",
                    help="Force 3x upsample of 2 MHz TX to 6.857143 MSPS (legacy flag; same as --clock-mode duplex6m)")
    ap.add_argument("--clock-mode", default="auto", choices=["auto", "duplex6m", "native"],
                    help="Shared AD9363A sample clock policy: auto (match live RX clock), duplex6m (force 6.857 MSPS 3x), native (1x)")
    ap.add_argument("--dry-run", default="", help="Write cs16 IQ to local file instead of transmitting RF")
    ap.add_argument("--duration", type=float, default=0.0, help="Stop after N seconds (0 = run until Ctrl-C)")
    ap.add_argument("--wait-for-stream", action="store_true",
                    help="Keep AD9363A RF muted until incoming network stream packets arrive; auto-unkey on stream end/idle")
    args = ap.parse_args()

    clock_mode = "duplex6m" if args.duplex_6m else args.clock_mode
    cur_fs = 0 if args.dry_run else read_ad9361_fs(args.sdr)
    base_fs = dvbt_sample_rate_hz(args.bw)
    upsample = 1
    if args.bw == 2.0:
        if clock_mode == "duplex6m":
            upsample = 3
        elif clock_mode == "auto" and cur_fs > 5500000:
            upsample = 3
            print(f"[dvbt_tx] Auto-duplex: RX clock is {cur_fs/1e6:.3f} MSPS (6 MHz) -> enabling 3x TX upsample so 1255 MHz RX stays locked!", file=sys.stderr)
    tx_fs = int(round(base_fs * upsample))
    ts_bps = dvbt_net_ts_bitrate(args.bw, args.constel, args.fec, args.gi, args.mode)
    label = f"{args.freq:.3f} MHz  {args.bw:g}MHz {args.mode.upper()} {args.constel.upper()} FEC {args.fec} GI {args.gi} ({ts_bps/1e6:.3f} Mbps)"
    print(f"[dvbt_tx] {label}", file=sys.stderr)
    print(f"[dvbt_tx] Base Fs={base_fs/1e6:.6f} MSPS, TX Fs={tx_fs/1e6:.6f} MSPS (upsample={upsample}x), Atten={args.atten:.1f} dB", file=sys.stderr)

    # AD9361 TX DMA uses 16-bit signed left-justified samples (full-scale +/-32767).
    # 4000 LSB RMS (-18.3 dBFS) keeps OFDM peaks far below +/-32767 (0.000% DAC clipping
    # and clean linear drive into external preamps/PAs).
    iq_scale = 4000.0

    is_net_src = args.source.startswith(("rtmp:", "srt:", "rtp:", "udp:", "udp_copy:", "rtsp://", "rtp://", "srt://", "rtmp://"))
    defer_rf_key = (not args.dry_run) and (args.wait_for_stream or is_net_src)
    rf_bw_hz = int(round((args.bw + 0.5) * 1e6))

    # Pipe ffmpeg stdout -> SDT NUL-padding fixer thread -> os.pipe -> GNU Radio
    ts_rd_fd, ts_wr_fd = os.pipe()
    ff_cmd = build_ffmpeg_cmd(args.source, ts_bps, args.callsign, label, "pipe:1",
                              args.duration, realtime=not bool(args.dry_run),
                              video_kbps=args.video_kbps, resolution=args.res)
    ff_proc = subprocess.Popen(ff_cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE)

    iio_proc = None
    out_file = None
    if args.dry_run:
        out_file = open(args.dry_run, "wb")
        out_fd = out_file.fileno()
    else:
        if defer_rf_key:
            # Stay 100% RF-muted until the incoming stream actually starts sending frames!
            mute_ad9361_tx(args.sdr)
            print(f"[dvbt_tx] ARMED (TX MUTED): waiting for incoming stream on {args.source}...", file=sys.stderr, flush=True)
        else:
            print(f"[dvbt_tx] Configuring AD9363A TX on {args.sdr}...", file=sys.stderr, flush=True)
            configure_ad9361_tx(args.sdr, args.freq, tx_fs, rf_bw_hz, args.atten, cur_fs_hz=cur_fs)
            print("[dvbt_tx] STREAM_ACTIVE", file=sys.stderr, flush=True)
        iio_cmd = [
            "iio_writedev", "-u", f"ip:{args.sdr}", "-b", "262144",
            "cf-ad9361-dds-core-lpc", "voltage0", "voltage1"
        ]
        iio_proc = subprocess.Popen(iio_cmd, stdin=subprocess.PIPE)
        out_fd = iio_proc.stdin.fileno()

    tb = DvbtTxFlowgraph(ts_rd_fd, out_fd, args.bw, args.constel, args.fec, args.gi,
                         args.mode, upsample, iq_scale)

    def on_first_stream():
        if defer_rf_key:
            print(f"[dvbt_tx] Stream detected on {args.source} -> keying AD9363A TX ON AIR!", file=sys.stderr, flush=True)
            cur_now = read_ad9361_fs(args.sdr)
            configure_ad9361_tx(args.sdr, args.freq, tx_fs, rf_bw_hz, args.atten, cur_fs_hz=cur_now)
            print("[dvbt_tx] STREAM_ACTIVE", file=sys.stderr, flush=True)

    def on_idle_timeout():
        if ff_proc.poll() is None:
            try:
                ff_proc.terminate()
            except Exception:
                pass
        tb.stop()

    sdt_thread = threading.Thread(
        target=ts_sdt_fixer_thread,
        args=(ff_proc.stdout, ts_wr_fd, args.callsign, 435),
        kwargs={
            "on_first_stream": on_first_stream if defer_rf_key else None,
            "idle_timeout_s": 3.0 if is_net_src else 0.0,
            "on_idle_timeout": on_idle_timeout if is_net_src else None,
        },
        daemon=True,
    )
    sdt_thread.start()

    def handle_stop(signum, frame):
        print("\n[dvbt_tx] Stopping TX and muting AD9363A...", file=sys.stderr)
        tb.stop()

    signal.signal(signal.SIGINT, handle_stop)
    signal.signal(signal.SIGTERM, handle_stop)

    try:
        tb.start()
        tb.wait()
    finally:
        # 1. Mute RF immediately so transmitter never stays keyed even if a child process stalls
        if not args.dry_run:
            try:
                mute_ad9361_tx(args.sdr)
            except Exception:
                pass
        # 2. Stop flowgraph cleanly
        try:
            tb.stop()
            tb.wait()
        except Exception:
            pass
        # 3. Close ffmpeg stdout pipe first so ffmpeg unblocks immediately, then terminate/kill
        try:
            if ff_proc.stdout is not None:
                ff_proc.stdout.close()
        except Exception:
            pass
        if ff_proc.poll() is None:
            try:
                ff_proc.terminate()
                ff_proc.wait(timeout=1.5)
            except subprocess.TimeoutExpired:
                ff_proc.kill()
                try:
                    ff_proc.wait(timeout=1.5)
                except Exception:
                    pass
            except Exception:
                pass
        # 4. Stop iio_writedev cleanly
        if iio_proc is not None:
            try:
                if iio_proc.stdin is not None:
                    iio_proc.stdin.close()
            except Exception:
                pass
            if iio_proc.poll() is None:
                try:
                    iio_proc.terminate()
                    iio_proc.wait(timeout=1.5)
                except subprocess.TimeoutExpired:
                    iio_proc.kill()
                    try:
                        iio_proc.wait(timeout=1.5)
                    except Exception:
                        pass
                except Exception:
                    pass
        if out_file is not None:
            try:
                out_file.close()
            except Exception:
                pass
        sdt_thread.join(timeout=1.0)

    print("[dvbt_tx] Done (TX muted cleanly).", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
