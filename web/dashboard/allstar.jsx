// ============================================================================
// allstar.jsx — LibreSDR FPGA AllStar & EchoLink Hotspot Portal (SHARI-style)
// ============================================================================
// Reuses Tezuka Dashboard primitives & RBAC auth (:8089 -> /api/allstar/*).
// Shown ONLY when the active FPGA core is in AllStar mode (activeMode="allstar");
// completely hidden when running in DVB-T mode!
// ============================================================================
const { useState: useAslS, useEffect: useAslE, useRef: useAslR } = React;

const ALLSTAR_CTCSS_TONES = [
  0, 67.0, 69.3, 71.9, 74.4, 77.0, 79.7, 82.5, 85.4, 88.5, 91.5, 94.8, 97.4,
  100.0, 103.5, 107.2, 110.9, 114.8, 118.8, 123.0, 127.3, 131.8, 136.5, 141.3,
  146.2, 151.4, 156.7, 159.8, 162.2, 165.5, 167.9, 171.3, 173.8, 177.3, 179.9,
  183.5, 186.2, 189.9, 192.8, 196.6, 199.5, 203.5, 206.5, 210.7, 218.1, 225.7,
  229.1, 233.6, 241.8, 250.3, 254.1
];

const ALLSTAR_DCS_CODES = [
  0, 23, 25, 26, 31, 32, 36, 43, 47, 51, 53, 54, 65, 71, 72, 73, 74, 114, 115,
  116, 122, 125, 131, 132, 134, 143, 145, 152, 155, 156, 162, 165, 172, 174,
  205, 212, 223, 225, 226, 243, 244, 245, 246, 251, 252, 255, 261, 263, 265,
  266, 271, 274, 306, 311, 315, 325, 331, 332, 343, 346, 351, 356, 364, 365,
  371, 411, 412, 413, 423, 431, 432, 445, 446, 452, 454, 455, 462, 464, 465,
  466, 503, 506, 516, 523, 526, 532, 546, 565, 606, 612, 624, 627, 631, 632,
  654, 662, 664, 703, 712, 723, 731, 732, 734, 743, 754
];

// Official WWARA (Western Washington Amateur Relay Association) Shared Non-Protected (SNP)
// pairs (2m & 1.25m) and uncoordinated 70cm low-power hotspot allocations (20-50 mW;
// calling & general voice simplex channels intentionally omitted).
const ALLSTAR_WWARA_2M_SNP = [
  { label: "2m SNP", rx: 144.690, tx: 145.290, desc: "144.690 / 145.290" },
];

const ALLSTAR_WWARA_2M_SIMPLEX = [
  { label: "146.540", rx: 146.540, tx: 146.540 },
  { label: "146.560", rx: 146.560, tx: 146.560 },
  { label: "146.580", rx: 146.580, tx: 146.580 },
  { label: "147.520", rx: 147.520, tx: 147.520 },
  { label: "147.540", rx: 147.540, tx: 147.540 },
  { label: "147.560", rx: 147.560, tx: 147.560 },
  { label: "147.580", rx: 147.580, tx: 147.580 },
  { label: "147.600", rx: 147.600, tx: 147.600 },
];

const ALLSTAR_WWARA_125M_SNP = [
  { label: "1.25m SNP 1", rx: 222.400, tx: 224.000, desc: "222.400 / 224.000" },
  { label: "1.25m SNP 2", rx: 223.120, tx: 224.720, desc: "223.120 / 224.720" },
  { label: "1.25m SNP 3", rx: 223.240, tx: 224.840, desc: "223.240 / 224.840" },
];

const ALLSTAR_WWARA_SIMPLEX = [
  { label: "430.4125", rx: 430.4125, tx: 430.4125 },
  { label: "430.4250", rx: 430.4250, tx: 430.4250 },
  { label: "439.4125", rx: 439.4125, tx: 439.4125 },
  { label: "439.4250", rx: 439.4250, tx: 439.4250 },
];

const ALLSTAR_WWARA_DUPLEX = [
  { label: "Pair 1", rx: 430.4375, tx: 439.4375, desc: "430.4375 / 439.4375" },
  { label: "Pair 2", rx: 430.4500, tx: 439.4500, desc: "430.4500 / 439.4500" },
  { label: "Pair 3", rx: 430.4625, tx: 439.4625, desc: "430.4625 / 439.4625" },
  { label: "Pair 4", rx: 430.4750, tx: 439.4750, desc: "430.4750 / 439.4750" },
];

const ALLSTAR_MACRO_ACTIONS = [
  { id: "connect_allstar",   label: "Connect AllStar Node (Transceive)" },
  { id: "monitor_allstar",   label: "Monitor AllStar Node (RX Only)" },
  { id: "connect_echolink",  label: "Connect EchoLink Node" },
  { id: "disconnect_node",   label: "Disconnect Specific Node" },
  { id: "disconnect_all",    label: "Disconnect All Links" },
  { id: "switch_preset",     label: "Switch RF Channel Preset (index 0..15)" },
  { id: "parrot_test",       label: "Arm Local RF Audio Parrot" },
  { id: "cw_id",             label: "Transmit Hardware CW Station ID" },
  { id: "announce_status",   label: "Announce Active Link Count (CW)" },
  { id: "toggle_tx_inhibit", label: "Toggle RF TX Safety Inhibit" },
];

function aslApiBase() {
  return (typeof txApiBase === "function") ? txApiBase() : "";
}

function aslAuthHeaders(json = true) {
  const base = json ? { "Content-Type": "application/json" } : {};
  return (typeof dashAuthHeaders === "function") ? dashAuthHeaders(base) : base;
}

function fmtDcs(code) {
  if (!code || code <= 0) return "Off";
  return "D" + String(code).padStart(3, "0") + "N";
}

function codecPillTone(codec) {
  if (!codec || codec === "IDLE") return "muted";
  if (codec === "SLIN" || codec === "ULAW" || codec === "ALAW" || codec === "G726" || codec === "G726-AAL2" || codec === "ADPCM") return "ok";
  if (codec === "GSM" || codec === "CONNECTING" || codec === "DETECTING") return "warn";
  if (codec === "UNDETECTED" || codec === "UNSUPPORTED" || codec === "NONE") return "bad";
  return "muted";
}

function fmtCodecBadge(codec, kbps) {
  if (!codec || codec === "IDLE") return "Codec: Idle";
  if (codec === "CONNECTING") return "Connecting...";
  if (codec === "DETECTING") return "Detecting codec...";
  if (codec === "UNDETECTED") return "No Codec Detected";
  if (codec === "UNSUPPORTED") return "Unsupported Codec";
  return kbps > 0 ? `${codec} · ${kbps}k` : codec;
}

function fmtElapsed(sec) {
  const s = Math.max(0, Number(sec || 0));
  const h = Math.floor(s / 3600);
  const m = Math.floor((s % 3600) / 60);
  const r = s % 60;
  return h > 0 ? `${h}h ${m}m` : (m > 0 ? `${m}m ${r}s` : `${r}s`);
}

function useAllstarState(pollMs = 1000) {
  const [status, setStatus] = useAslS(null);
  const [cfg, setCfg] = useAslS(null);
  const [err, setErr] = useAslS("");

  const loadConfig = async () => {
    try {
      const r = await fetch(aslApiBase() + "/api/allstar/config", {
        cache: "no-store", credentials: "same-origin", headers: aslAuthHeaders(false)
      });
      const j = await r.json().catch(() => null);
      if (r.ok && j && j.ok) { setCfg(j); setErr(""); }
      else if (j && j.error) setErr(j.error);
    } catch (e) {
      setErr("AllStar daemon unreachable (:8090)");
    }
  };

  const loadStatus = async () => {
    try {
      const r = await fetch(aslApiBase() + "/api/allstar/status", {
        cache: "no-store", credentials: "same-origin", headers: aslAuthHeaders(false)
      });
      const j = await r.json().catch(() => null);
      if (r.ok && j && j.ok) { setStatus(j); setErr(""); }
      else if (j && j.error) setErr(j.error);
    } catch (e) {
      setErr("AllStar daemon offline — verify AllStar FPGA core is active.");
    }
  };

  useAslE(() => {
    loadConfig();
    loadStatus();
    if (!pollMs) return;
    const t = setInterval(loadStatus, pollMs);
    return () => clearInterval(t);
  }, [pollMs]);

  return { status, setStatus, cfg, setCfg, err, setErr, loadConfig, loadStatus };
}

// ============================================================================
// 1. AllStar Hotspot Dashboard (Live RF Telemetry, Active Links & DTMF Keypad)
// ============================================================================
function AllstarNodePage({ isAdmin, canOperate }) {
  const { status, setStatus, cfg, err, loadConfig, loadStatus } = useAllstarState(350);
  const [dialNode, setDialNode] = useAslS("");
  const [dialNet, setDialNet] = useAslS("allstar");
  const [dialMode, setDialMode] = useAslS("transceive");
  const [dtmfInput, setDtmfInput] = useAslS("");
  const [busy, setBusy] = useAslS(false);
  const [msg, setMsg] = useAslS("");
  const [actErr, setActErr] = useAslS("");
  const lastRxPlRef = useAslR(100.0);
  const lastTxPlRef = useAslR(100.0);

  useAslE(() => {
    if (cfg && Number(cfg.rx_ctcss_hz || 0) > 50) lastRxPlRef.current = Number(cfg.rx_ctcss_hz);
    if (cfg && Number(cfg.tx_ctcss_hz || 0) > 50) lastTxPlRef.current = Number(cfg.tx_ctcss_hz);
  }, [cfg]);

  const rxPlEnabled = !!(cfg && Number(cfg.rx_ctcss_hz || 0) > 50);
  const txPlEnabled = !!(cfg && Number(cfg.tx_ctcss_hz || 0) > 50);
  const inboundAllowed = !!(cfg && cfg.allstar_allow_inbound !== false);

  const toggleInbound = async () => {
    if (!isAdmin || !cfg) return;
    const next = !inboundAllowed;
    await doPost("/api/allstar/config", { allstar_allow_inbound: next },
      next ? "Incoming AllStar node connections ALLOWED" : "Incoming AllStar node connections BLOCKED (outbound only)");
    loadConfig();
  };

  const toggleRxPl = async () => {
    if (!isAdmin || !cfg) return;
    if (rxPlEnabled) {
      lastRxPlRef.current = Number(cfg.rx_ctcss_hz);
      await doPost("/api/allstar/config", {
        rx_ctcss_hz: 0,
        sql_mode: (cfg.sql_mode === "ctcss" || !cfg.sql_mode) ? "carrier" : cfg.sql_mode
      }, "RX PL Gate (HT -> Node) turned OFF — Carrier Squelch active");
    } else {
      const tone = lastRxPlRef.current > 50 ? lastRxPlRef.current : (lastTxPlRef.current > 50 ? lastTxPlRef.current : 100.0);
      await doPost("/api/allstar/config", {
        rx_ctcss_hz: tone,
        sql_mode: "ctcss"
      }, `RX PL Gate (HT -> Node) turned ON (${tone.toFixed(1)} Hz)`);
    }
    loadConfig();
  };

  const toggleTxPl = async () => {
    if (!isAdmin || !cfg) return;
    if (txPlEnabled) {
      lastTxPlRef.current = Number(cfg.tx_ctcss_hz);
      await doPost("/api/allstar/config", {
        tx_ctcss_hz: 0
      }, "TX PL Encode (Node -> HT) turned OFF");
    } else {
      const tone = lastTxPlRef.current > 50 ? lastTxPlRef.current : (lastRxPlRef.current > 50 ? lastRxPlRef.current : 100.0);
      await doPost("/api/allstar/config", {
        tx_ctcss_hz: tone
      }, `TX PL Encode (Node -> HT) turned ON (${tone.toFixed(1)} Hz)`);
    }
    loadConfig();
  };

  const doPost = async (path, payload, okMsg) => {
    setBusy(true); setMsg(""); setActErr("");
    try {
      const r = await fetch(aslApiBase() + path, {
        method: "POST", credentials: "same-origin",
        headers: aslAuthHeaders(true), body: JSON.stringify(payload || {})
      });
      const j = await r.json().catch(() => ({}));
      if (!r.ok || !j.ok) {
        setActErr(j.error || `HTTP ${r.status}`);
      } else {
        if (j.links !== undefined) setStatus(j);
        else loadStatus();
        if (okMsg) setMsg(okMsg);
      }
    } catch (e) {
      setActErr("Request failed — check AllStar daemon connection.");
    } finally {
      setBusy(false);
    }
  };

  const applyPreset = async (pr) => {
    if (!isAdmin) return;
    await doPost("/api/allstar/config", {
      rx_freq_mhz: pr.rx_freq_mhz,
      tx_freq_mhz: pr.tx_freq_mhz,
      rx_ctcss_hz: pr.rx_ctcss_hz,
      tx_ctcss_hz: pr.tx_ctcss_hz,
      rx_dcs_code: pr.rx_dcs_code || 0,
      tx_dcs_code: pr.tx_dcs_code || 0,
      bw_narrow: !!pr.bw_narrow,
      sql_mode: pr.sql_mode || "ctcss",
    }, `Tuned RF channel to ${pr.label} (${Number(pr.rx_freq_mhz).toFixed(4)} MHz)`);
    loadConfig();
  };

  const rssiDbm = status ? Number(status.rssi_dbm ?? -120) : -120;
  const rssiPct = Math.max(0, Math.min(100, ((rssiDbm + 120) / 90) * 100));
  const devKhz  = status ? Number(status.peak_dev_khz ?? 0) : 0;
  const devPct  = Math.max(0, Math.min(100, (devKhz / 5.5) * 100));
  const aslAudioDb  = status ? Number(status.allstar_audio_dbfs ?? -60) : -60;
  const aslAudioPct = Math.max(0, Math.min(100, ((aslAudioDb + 60) / 60) * 100));
  const aslAudioDir = (status && status.allstar_audio_dir) || "idle";
  const nodeTxKeyed = !!(status && (status.node_tx_keyed || status.ptt_active));
  const nodeTxSrc   = (status && status.node_tx_source) || (nodeTxKeyed ? "TX Active" : "Standby");
  const netRxKeyed  = !!(status && status.net_rx_keyed);
  const netTxKeyed  = !!(status && status.net_tx_keyed);
  const links   = (status && Array.isArray(status.links)) ? status.links : [];
  const dtmfLog = (status && Array.isArray(status.dtmf_log)) ? status.dtmf_log : [];
  const presets = (cfg && Array.isArray(cfg.presets)) ? cfg.presets : [];
  const favs    = (cfg && Array.isArray(cfg.favorites)) ? cfg.favorites : [];

  const keys = ["1","2","3","A", "4","5","6","B", "7","8","9","C", "*","0","#","D"];

  return (
    <div className="page">
      <div className="grid">
        {err && (
          <Card title="AllStar Hotspot Status" className="span-12">
            <Pill tone="warn" dot>{err}</Pill>
          </Card>
        )}

        {/* Top Live Status Strip */}
        <Card
          title="AllStar / EchoLink FPGA Hotspot"
          sub={status ? `${Number(status.rx_freq_mhz).toFixed(4)} MHz ${Math.abs(status.rx_freq_mhz - status.tx_freq_mhz) < 0.0001 ? "Simplex" : `Split TX ${Number(status.tx_freq_mhz).toFixed(4)} MHz`} · ${status.bw_khz} kHz FM · ${status.sim_mode ? "Sim Mode" : "Zynq-7020 FPGA HW"}` : "Connecting..."}
          className="span-12"
          right={
            <div style={{ display: "flex", gap: 8, flexWrap: "wrap", alignItems: "center" }}>
              <Pill tone={status && status.ptt_active ? "bad" : (status && status.cor_active ? "ok" : "muted")} dot>
                {status && status.ptt_active ? "TX ON AIR" : (status && status.cor_active ? "RX COR ACTIVE" : "STANDBY")}
              </Pill>
              {status && status.active_codec && status.active_codec !== "IDLE" && (
                <Pill tone={codecPillTone(status.active_codec)} dot>
                  Audio: {fmtCodecBadge(status.active_codec, status.active_codec_kbps)}
                </Pill>
              )}
              {status && status.tx_inhibit && <Pill tone="warn" dot>TX INHIBITED</Pill>}
              {status && status.tot_tripped && <Pill tone="bad" dot>TOT TRIPPED</Pill>}
              {status && status.parrot_armed && <Pill tone="ok" dot>PARROT ARMED</Pill>}
            </div>
          }
        >
          <div className="asl-meter-grid">
            <div style={{ padding: 12, borderRadius: 10, background: "var(--surface-2, rgba(255,255,255,0.03))", border: "1px solid var(--border)" }}>
              <div style={{ display: "flex", justifyContent: "space-between", fontSize: "0.78rem", marginBottom: 6 }}>
                <span className="dim">RF Carrier S-Meter</span>
                <b className="mono">{rssiDbm.toFixed(1)} dBm</b>
              </div>
              <div style={{ height: 10, borderRadius: 6, background: "rgba(255,255,255,0.08)", overflow: "hidden" }}>
                <div style={{ width: `${rssiPct}%`, height: "100%", background: "linear-gradient(90deg, #22c55e, #eab308, #ef4444)", transition: "width 120ms" }} />
              </div>
              <div style={{ display: "flex", gap: 6, flexWrap: "wrap", marginTop: 10 }}>
                <Pill tone={status && status.sql_open ? "ok" : "muted"} dot>SQL</Pill>
                <Pill tone={status && status.ctcss_lock ? "ok" : "muted"} dot>PL</Pill>
                <Pill tone={status && status.dcs_lock ? "ok" : "muted"} dot>DCS</Pill>
                <Pill tone={status && status.dtmf_active ? "warn" : "muted"} dot>DTMF</Pill>
                <Pill tone={status && status.cw_busy ? "warn" : "muted"} dot>CW</Pill>
              </div>
            </div>

            <div style={{ padding: 12, borderRadius: 10, background: "var(--surface-2, rgba(255,255,255,0.03))", border: "1px solid var(--border)" }}>
              <div style={{ display: "flex", justifyContent: "space-between", fontSize: "0.78rem", marginBottom: 6 }}>
                <span className="dim">Peak FM Deviation (0–5 kHz)</span>
                <b className="mono">{devKhz.toFixed(2)} kHz</b>
              </div>
              <div style={{ height: 10, borderRadius: 6, background: "rgba(255,255,255,0.08)", overflow: "hidden" }}>
                <div style={{ width: `${devPct}%`, height: "100%", background: devKhz > 4.6 ? "#ef4444" : "#38bdf8", transition: "width 120ms" }} />
              </div>
              <div className="mono dim" style={{ fontSize: "0.75rem", marginTop: 10 }}>
                Ports: RX{status ? status.rx_port : 1} / TX{status ? status.tx_port : 1} · FIFOs: RX {status ? status.rx_fifo : 0} / TX {status ? status.tx_fifo : 0}
              </div>
            </div>

            <div style={{ padding: 12, borderRadius: 10, background: nodeTxKeyed ? "rgba(239,68,68,0.08)" : "var(--surface-2, rgba(255,255,255,0.03))", border: nodeTxKeyed ? "1px solid rgba(239,68,68,0.45)" : "1px solid var(--border)", transition: "border-color 150ms, background 150ms" }}>
              <div style={{ display: "flex", justifyContent: "space-between", alignItems: "center", gap: 6, fontSize: "0.78rem", marginBottom: 6 }}>
                <span className="dim">AllStar Audio Meter</span>
                <b className="mono">{aslAudioDb <= -59.5 ? "— dBFS" : `${aslAudioDb.toFixed(1)} dBFS`}</b>
              </div>
              <div style={{ height: 10, borderRadius: 6, background: "rgba(255,255,255,0.08)", overflow: "hidden" }}>
                <div style={{ width: `${aslAudioPct}%`, height: "100%", background: aslAudioDb > -6 ? "#ef4444" : (aslAudioDb > -14 ? "#f59e0b" : "#22c55e"), transition: "width 90ms" }} />
              </div>
              <div style={{ display: "flex", gap: 6, flexWrap: "wrap", marginTop: 10 }}>
                <Pill tone={nodeTxKeyed ? "bad" : "muted"} dot>
                  {nodeTxKeyed ? `NODE TX: KEYED (${nodeTxSrc})` : "NODE TX: IDLE"}
                </Pill>
                {(() => {
                  const dirTone = (aslAudioDir === "rx" || netRxKeyed) ? "ok" : ((aslAudioDir === "tx" || netTxKeyed) ? "warn" : "muted");
                  const dirLbl  = (aslAudioDir === "rx" || netRxKeyed) ? "AUDIO: LINK → RF" : ((aslAudioDir === "tx" || netTxKeyed) ? "AUDIO: RF → LINK" : "AUDIO: IDLE");
                  return <Pill tone={dirTone} dot>{dirLbl}</Pill>;
                })()}
              </div>
            </div>

            <div style={{ padding: 12, borderRadius: 10, background: "var(--surface-2, rgba(255,255,255,0.03))", border: "1px solid var(--border)" }}>
              <div style={{ fontSize: "0.78rem", marginBottom: 6 }} className="dim">Network Registration</div>
              <div style={{ display: "flex", flexDirection: "column", gap: 6, alignItems: "flex-start" }}>
                <span className={`pill pill-wrap pill-${status && status.allstar_registered ? "ok" : (status && status.allstar_enabled ? "warn" : "neutral")}`}>
                  <span className="pill-dot" />
                  AllStar {status && status.allstar_node ? `#${status.allstar_node}` : "(Unset)"}: {status ? status.allstar_reg_status : "—"}
                </span>
                <span className={`pill pill-wrap pill-${status && status.echolink_registered ? "ok" : (status && status.echolink_enabled ? "warn" : "neutral")}`}>
                  <span className="pill-dot" />
                  EchoLink {status && status.echolink_callsign ? status.echolink_callsign : "(Unset)"}: {status ? status.echolink_reg_status : "—"}
                </span>
              </div>
            </div>
          </div>

          {canOperate && (
            <div style={{ display: "flex", gap: 8, flexWrap: "wrap", alignItems: "center", paddingTop: 10, borderTop: "1px solid var(--border)" }}>
              {isAdmin && cfg && (
                <>
                  <button
                    type="button"
                    className={`btn sm ${rxPlEnabled ? "primary" : "ghost"}`}
                    disabled={busy}
                    onClick={toggleRxPl}
                    title="Gate HT transmissions into the node with RX CTCSS PL tone (Off = Carrier Squelch)"
                  >
                    {rxPlEnabled ? `RX PL: ${Number(cfg.rx_ctcss_hz).toFixed(1)} Hz` : "RX PL: OFF"}
                  </button>
                  <button
                    type="button"
                    className={`btn sm ${txPlEnabled ? "primary" : "ghost"}`}
                    disabled={busy}
                    onClick={toggleTxPl}
                    title="Encode TX CTCSS PL tone from the node to your handheld (usually Off)"
                  >
                    {txPlEnabled ? `TX PL: ${Number(cfg.tx_ctcss_hz).toFixed(1)} Hz` : "TX PL: OFF"}
                  </button>
                  <button
                    type="button"
                    className={`btn sm ${inboundAllowed ? "primary" : "ghost"}`}
                    disabled={busy}
                    onClick={toggleInbound}
                    title="Allow or reject incoming IAX2 connections initiated by remote AllStarLink nodes (requires UDP 4569 port forward on WAN)"
                  >
                    {inboundAllowed ? "Inbound: ON" : "Inbound: OFF"}
                  </button>
                </>
              )}
              <button type="button" className="btn ghost sm" disabled={busy} onClick={() => doPost("/api/allstar/cw_id", {}, "Triggered Hardware CW ID")}>
                Send CW ID
              </button>
              <button type="button" className="btn ghost sm" disabled={busy} onClick={() => doPost("/api/allstar/dtmf", { digits: "*55" }, "RF Parrot armed (*55)")}>
                Parrot (*55)
              </button>
              <button type="button" className="btn ghost sm" disabled={busy} onClick={() => doPost("/api/allstar/test_tone", {}, "Sent Courtesy Test Beep")}>
                Test Beep
              </button>
              {(() => {
                const carrierOn = !!(status && status.test_carrier_active);
                const el = status ? Number(status.tx_elapsed_s || 0) : 0;
                const tot = status ? Number(status.tot_sec || 180) : 180;
                const fmt = (s) => `${Math.floor(s / 60)}:${String(s % 60).padStart(2, "0")}`;
                return (
                  <button
                    type="button"
                    className={`btn sm ${carrierOn ? "danger" : "ghost"}`}
                    style={carrierOn ? { background: "#dc2626", color: "#fff", borderColor: "#ef4444" } : undefined}
                    disabled={busy || (status && status.tx_inhibit && !carrierOn)}
                    onClick={() => doPost("/api/allstar/test_carrier", { active: !carrierOn }, carrierOn ? "Continuous Carrier unkeyed" : "Continuous Carrier TX ON (3m TOT)")}
                    title="Key a continuous unmodulated carrier for RF/audio bench testing (auto-unkeys at 3-minute TOT)"
                  >
                    {carrierOn ? `Unkey Carrier (${fmt(el)} / ${fmt(tot)})` : "Key Carrier (3m TOT)"}
                  </button>
                );
              })()}
            </div>
          )}
          {status && status.codec_warning && (
            <div style={{ marginTop: 10, padding: "8px 12px", borderRadius: 8, background: "rgba(239,68,68,0.14)", border: "1px solid rgba(239,68,68,0.45)", color: "#fca5a5", fontSize: "0.82rem", display: "flex", flexWrap: "wrap", alignItems: "center", gap: 8 }}>
              <Pill tone="bad" dot>CODEC ALERT</Pill>
              <span style={{ minWidth: 0, overflowWrap: "anywhere" }}>{status.codec_warning}</span>
            </div>
          )}
          {status && status.link_alert && (
            <div style={{ marginTop: 10, padding: "8px 12px", borderRadius: 8, background: "rgba(245,158,11,0.14)", border: "1px solid rgba(245,158,11,0.45)", color: "#fcd34d", fontSize: "0.82rem", display: "flex", flexWrap: "wrap", alignItems: "center", gap: 8 }}>
              <Pill tone="warn" dot>LINK ALERT</Pill>
              <span style={{ minWidth: 0, overflowWrap: "anywhere" }}>{status.link_alert}</span>
            </div>
          )}
          {status && status.status_msg && (
            <div className="mono dim" style={{ fontSize: "0.78rem", marginTop: 10 }}>Last Event: {status.status_msg}</div>
          )}
          {msg && <div style={{ marginTop: 8 }}><Pill tone="ok" dot>{msg}</Pill></div>}
          {actErr && <div style={{ marginTop: 8 }}><Pill tone="bad" dot>{actErr}</Pill></div>}
        </Card>

        {/* Active Connections & Quick Connect */}
        <Card title="Active Links &amp; Quick Connect" sub="Connect AllStarLink (IAX2) or EchoLink nodes over your local handheld RF link" className="span-7">
          {canOperate && (
            <div className="asl-connect-row">
              <select className="inp" style={{ width: 120 }} value={dialNet} onChange={(e) => setDialNet(e.target.value)}>
                <option value="allstar">AllStar</option>
                <option value="echolink">EchoLink</option>
              </select>
              <input
                type="text"
                className="inp mono"
                style={{ flex: 1, minWidth: 130 }}
                placeholder={dialNet === "echolink" ? "EchoLink Node # (e.g. 9999)" : "AllStar Node # (e.g. 55553)"}
                value={dialNode}
                onChange={(e) => setDialNode(e.target.value.replace(/[^0-9A-Za-z-]/g, ""))}
              />
              <select className="inp" style={{ width: 130 }} value={dialMode} onChange={(e) => setDialMode(e.target.value)}>
                <option value="transceive">Transceive (*3)</option>
                <option value="monitor">Monitor (*2)</option>
              </select>
              <button
                type="button"
                className="btn primary"
                disabled={busy || !dialNode.trim()}
                onClick={() => doPost("/api/allstar/connect", { network: dialNet, node: dialNode.trim(), mode: dialMode }, `Connecting ${dialNet} ${dialNode.trim()}...`)}
              >
                Connect
              </button>
              {links.length > 0 && (
                <button
                  type="button"
                  className="btn ghost"
                  style={{ borderColor: "var(--bad)", color: "var(--bad)" }}
                  disabled={busy}
                  onClick={() => doPost("/api/allstar/disconnect", { node: "all" }, "Disconnected all links")}
                >
                  Drop All (*73)
                </button>
              )}
            </div>
          )}

          {favs.length > 0 && canOperate && (
            <div style={{ display: "flex", gap: 6, flexWrap: "wrap", marginBottom: 14, alignItems: "center" }}>
              <span className="dim" style={{ fontSize: "0.78rem" }}>Favorites:</span>
              {favs.map((fv, idx) => (
                <button
                  key={idx}
                  type="button"
                  className="btn ghost sm"
                  disabled={busy}
                  onClick={() => doPost("/api/allstar/connect", { network: fv.network, node: fv.node, mode: fv.mode, label: fv.label }, `Connecting ${fv.label || fv.node}...`)}
                >
                  {fv.label || `${fv.network.toUpperCase()} ${fv.node}`}
                </button>
              ))}
            </div>
          )}

          {links.length === 0 ? (
            <div className="dim" style={{ padding: "18px 8px", textAlign: "center", fontSize: "0.86rem" }}>
              No remote AllStar or EchoLink nodes connected. Dial via your handheld DTMF (<span className="mono">*3&lt;node&gt;</span>) or click Connect above.
            </div>
          ) : (
            <div className="asl-table-wrap">
              <table className="tbl asl-links-tbl" style={{ width: "100%", fontSize: "0.84rem" }}>
                <thead>
                  <tr>
                    <th className="col-hide-sm">Network</th><th>Node</th><th className="col-hide-sm">Mode</th><th>Codec</th><th>State</th><th className="col-hide-sm">Connected</th><th></th>
                  </tr>
                </thead>
                <tbody>
                  {links.map((lk, idx) => (
                    <tr key={idx}>
                      <td className="col-hide-sm"><Pill tone={lk.network === "echolink" ? "warn" : "ok"}>{lk.network === "echolink" ? "EchoLink" : "AllStar"}</Pill></td>
                      <td className="mono col-node"><b>{lk.node}</b> {lk.label && lk.label !== lk.node ? <span className="dim">({lk.label})</span> : null}</td>
                      <td className="col-hide-sm">{lk.mode}</td>
                      <td className="col-pill">
                        <Pill tone={codecPillTone(lk.codec)} dot title={lk.codec_warn || `Negotiated audio codec: ${lk.codec || "Unknown"}`}>
                          {fmtCodecBadge(lk.codec, lk.codec_kbps)}
                        </Pill>
                      </td>
                      <td className="col-pill"><Pill tone={lk.established === false ? "warn" : (lk.keyed ? "ok" : "muted")} dot>{lk.established === false ? "Connecting..." : (lk.keyed ? "RX Audio" : "Idle")}</Pill></td>
                      <td className="mono dim col-hide-sm">{fmtElapsed(lk.elapsed_s)}</td>
                      <td className="col-pill" style={{ textAlign: "right" }}>
                        {canOperate && (
                          <button type="button" className="btn ghost sm" disabled={busy} onClick={() => doPost("/api/allstar/disconnect", { node: lk.node }, `Disconnected ${lk.node}`)}>
                            Disconnect
                          </button>
                        )}
                      </td>
                    </tr>
                  ))}
                </tbody>
              </table>
            </div>
          )}
          <div className="dim mono" style={{ fontSize: "0.73rem", marginTop: 10, paddingTop: 8, borderTop: "1px solid var(--border)" }}>
            Codec priority (highest → lowest): SLIN (128k) → ULAW (64k) → ALAW (64k) → G.726 (32k) → G.726-AAL2 (32k) → ADPCM (32k) → GSM (13k)
          </div>
        </Card>

        {/* Interactive DTMF Keypad & Hardware Decoder Log */}
        <Card title="DTMF Remote Keypad &amp; Hardware Log" sub="Send commands remotely or watch live FPGA Goertzel RF DTMF decodes" className="span-5">
          {canOperate && (
            <>
              <div className="asl-dtmf-row">
                <input
                  type="text"
                  className="inp mono"
                  style={{ fontSize: "1rem", letterSpacing: 2 }}
                  placeholder="*355553"
                  value={dtmfInput}
                  onChange={(e) => setDtmfInput(e.target.value.toUpperCase().replace(/[^0-9A-D*#]/g, ""))}
                />
                <button
                  type="button"
                  className="btn primary"
                  disabled={busy || !dtmfInput}
                  onClick={() => { doPost("/api/allstar/dtmf", { digits: dtmfInput }, `Sent DTMF ${dtmfInput}`); setDtmfInput(""); }}
                >
                  Send
                </button>
                <button type="button" className="btn ghost" onClick={() => setDtmfInput("")}>Clr</button>
              </div>
              <div style={{ display: "grid", gridTemplateColumns: "repeat(4, 1fr)", gap: 6, marginBottom: 14 }}>
                {keys.map((k) => (
                  <button
                    key={k}
                    type="button"
                    className="btn ghost mono asl-keypad-btn"
                    onClick={() => setDtmfInput((prev) => (prev + k).slice(0, 20))}
                  >
                    {k}
                  </button>
                ))}
              </div>
            </>
          )}
          <div style={{ maxHeight: 170, overflowY: "auto", borderTop: "1px solid var(--border)", paddingTop: 8 }}>
            {dtmfLog.length === 0 ? (
              <div className="dim" style={{ fontSize: "0.8rem" }}>No DTMF commands decoded yet.</div>
            ) : dtmfLog.slice(0, 10).map((e, i) => (
              <div key={i} style={{ display: "flex", gap: 8, fontSize: "0.78rem", padding: "4px 0", borderBottom: "1px solid rgba(255,255,255,0.05)" }}>
                <Pill tone={e.source === "rf_hw" ? "ok" : "muted"}>{e.source === "rf_hw" ? "RF HW" : "WEB"}</Pill>
                <b className="mono">{e.digits}</b>
                <span className="dim" style={{ flex: 1 }}>{e.result}</span>
              </div>
            ))}
          </div>
        </Card>
      </div>
    </div>
  );
}

// ============================================================================
// 2. RF, Simplex Frequency, Squelch, PL/DCS, Audio & CW ID Settings
// ============================================================================
function AllstarRfPage({ isAdmin }) {
  const { cfg, setCfg, loadConfig } = useAllstarState(0);
  const [form, setForm] = useAslS(null);
  const [simplex, setSimplex] = useAslS(true);
  const [busy, setBusy] = useAslS(false);
  const [msg, setMsg] = useAslS("");
  const [err, setErr] = useAslS("");
  const [newPrLabel, setNewPrLabel] = useAslS("");
  const lastRxPlRef = useAslR(100.0);
  const lastTxPlRef = useAslR(100.0);

  useAslE(() => {
    if (cfg && !form) {
      setForm({ ...cfg });
      setSimplex(Math.abs(Number(cfg.rx_freq_mhz) - Number(cfg.tx_freq_mhz)) < 0.0001);
      if (Number(cfg.rx_ctcss_hz || 0) > 50) lastRxPlRef.current = Number(cfg.rx_ctcss_hz);
      if (Number(cfg.tx_ctcss_hz || 0) > 50) lastTxPlRef.current = Number(cfg.tx_ctcss_hz);
    }
  }, [cfg]);

  if (!form) {
    return <div className="page"><Card title="RF &amp; Audio Configuration" className="span-12"><div className="dim">Loading AllStar RF configuration...</div></Card></div>;
  }

  const rxPlOn = Number(form.rx_ctcss_hz || 0) > 50;
  const txPlOn = Number(form.tx_ctcss_hz || 0) > 50;

  const upd = (k, v) => setForm((p) => {
    const n = { ...p, [k]: v };
    if (simplex && k === "rx_freq_mhz") n.tx_freq_mhz = v;
    if (k === "rx_ctcss_hz") {
      if (v > 50) {
        lastRxPlRef.current = v;
        if (n.sql_mode === "carrier") n.sql_mode = "ctcss";
      } else if (n.sql_mode === "ctcss") {
        n.sql_mode = "carrier";
      }
    }
    if (k === "tx_ctcss_hz" && v > 50) {
      lastTxPlRef.current = v;
    }
    if (simplex && k === "rx_dcs_code") n.tx_dcs_code = v;
    return n;
  });

  const setRxPlToggle = (enabled) => setForm((p) => {
    if (enabled) {
      const tone = lastRxPlRef.current > 50 ? lastRxPlRef.current : (lastTxPlRef.current > 50 ? lastTxPlRef.current : 100.0);
      return { ...p, rx_ctcss_hz: tone, sql_mode: "ctcss" };
    }
    if (Number(p.rx_ctcss_hz || 0) > 50) lastRxPlRef.current = Number(p.rx_ctcss_hz);
    return { ...p, rx_ctcss_hz: 0, sql_mode: p.sql_mode === "ctcss" ? "carrier" : p.sql_mode };
  });

  const setTxPlToggle = (enabled) => setForm((p) => {
    if (enabled) {
      const tone = lastTxPlRef.current > 50 ? lastTxPlRef.current : (lastRxPlRef.current > 50 ? lastRxPlRef.current : 100.0);
      return { ...p, tx_ctcss_hz: tone };
    }
    if (Number(p.tx_ctcss_hz || 0) > 50) lastTxPlRef.current = Number(p.tx_ctcss_hz);
    return { ...p, tx_ctcss_hz: 0 };
  });

  const save = async (overrideForm = null) => {
    setBusy(true); setMsg(""); setErr("");
    try {
      const payload = overrideForm || form;
      const r = await fetch(aslApiBase() + "/api/allstar/config", {
        method: "POST", credentials: "same-origin",
        headers: aslAuthHeaders(true), body: JSON.stringify(payload)
      });
      const j = await r.json().catch(() => ({}));
      if (!r.ok || !j.ok) {
        setErr(j.error || `HTTP ${r.status}`);
      } else {
        setCfg(j); setForm({ ...j });
        setMsg("Saved & applied live to LibreSDR FPGA NBFM core + AD9363A.");
      }
    } catch (e) {
      setErr("Failed to save RF configuration.");
    } finally {
      setBusy(false);
    }
  };

  const addPreset = () => {
    const lbl = (newPrLabel.trim() || `${Number(form.rx_freq_mhz).toFixed(3)} MHz`);
    const nextPresets = [...(form.presets || []), {
      label: lbl,
      rx_freq_mhz: Number(form.rx_freq_mhz),
      tx_freq_mhz: Number(simplex ? form.rx_freq_mhz : form.tx_freq_mhz),
      rx_ctcss_hz: Number(form.rx_ctcss_hz || 0),
      tx_ctcss_hz: Number(form.tx_ctcss_hz || 0),
      rx_dcs_code: Number(form.rx_dcs_code || 0),
      tx_dcs_code: Number(form.tx_dcs_code || 0),
      bw_narrow: !!form.bw_narrow,
      sql_mode: form.sql_mode || "ctcss",
    }];
    const nf = { ...form, presets: nextPresets };
    setForm(nf);
    setNewPrLabel("");
    save(nf);
  };

  const delPreset = (idx) => {
    const nf = { ...form, presets: (form.presets || []).filter((_, i) => i !== idx) };
    setForm(nf);
    save(nf);
  };

  return (
    <div className="page">
      <div className="grid">
        <Card title="Hotspot RF Frequency &amp; Band Setup" sub="2m (144–148 MHz), 1.25m (222–225 MHz), 70cm (420–450 MHz), and 33cm (902–928 MHz) — keep calling &amp; voice simplex channels clear" className="span-12">
          <div style={{ display: "grid", gap: 8, marginBottom: 14 }}>
            <div style={{ display: "flex", gap: 8, flexWrap: "wrap", alignItems: "center", justifyContent: "space-between", paddingBottom: 6, borderBottom: "1px solid var(--border)" }}>
              <label style={{ display: "inline-flex", alignItems: "center", gap: 6, fontSize: "0.84rem", cursor: "pointer", fontWeight: 600 }}>
                <input type="checkbox" checked={simplex} onChange={(e) => {
                  setSimplex(e.target.checked);
                  if (e.target.checked) setForm((p) => ({ ...p, tx_freq_mhz: p.rx_freq_mhz }));
                }} />
                Simplex Mode (TX Freq = RX Freq)
              </label>
              {!simplex && isAdmin && (
                <button
                  type="button"
                  className="btn ghost sm"
                  title="Swap Node RX and TX frequencies"
                  onClick={() => setForm((p) => ({ ...p, rx_freq_mhz: p.tx_freq_mhz, tx_freq_mhz: p.rx_freq_mhz }))}
                >
                  ⇄ Swap RX/TX
                </button>
              )}
            </div>
            {simplex ? (
              <>
                <div style={{ display: "flex", gap: 6, flexWrap: "wrap", alignItems: "center" }}>
                  <span className="dim asl-wwara-lbl">WWARA 2m Simplex (non-calling):</span>
                  {ALLSTAR_WWARA_2M_SIMPLEX.map((b) => (
                    <button
                      key={b.label}
                      type="button"
                      className="btn ghost sm mono"
                      disabled={!isAdmin}
                      onClick={() => { setSimplex(true); setForm((p) => ({ ...p, rx_freq_mhz: b.rx, tx_freq_mhz: b.tx })); }}
                    >
                      {b.label} MHz
                    </button>
                  ))}
                </div>
                <div style={{ display: "flex", gap: 6, flexWrap: "wrap", alignItems: "center" }}>
                  <span className="dim asl-wwara-lbl">WWARA 70cm Simplex Hotspots:</span>
                  {ALLSTAR_WWARA_SIMPLEX.map((b) => (
                    <button
                      key={b.label}
                      type="button"
                      className="btn ghost sm mono"
                      disabled={!isAdmin}
                      onClick={() => { setSimplex(true); setForm((p) => ({ ...p, rx_freq_mhz: b.rx, tx_freq_mhz: b.tx })); }}
                    >
                      {b.label} MHz
                    </button>
                  ))}
                </div>
              </>
            ) : (
              <>
                <div style={{ display: "flex", gap: 6, flexWrap: "wrap", alignItems: "center" }}>
                  <span className="dim asl-wwara-lbl">WWARA 2m SNP Pair (-600k):</span>
                  {ALLSTAR_WWARA_2M_SNP.map((b) => (
                    <button
                      key={b.label}
                      type="button"
                      className="btn ghost sm mono"
                      disabled={!isAdmin}
                      title={`Node RX ${b.rx.toFixed(3)} / Node TX ${b.tx.toFixed(3)} MHz (HT ${b.tx.toFixed(3)} -0.6 MHz)`}
                      onClick={() => { setSimplex(false); setForm((p) => ({ ...p, rx_freq_mhz: b.rx, tx_freq_mhz: b.tx })); }}
                    >
                      {b.desc}
                    </button>
                  ))}
                </div>
                <div style={{ display: "flex", gap: 6, flexWrap: "wrap", alignItems: "center" }}>
                  <span className="dim asl-wwara-lbl">WWARA 1.25m SNP Pairs (-1.6M):</span>
                  {ALLSTAR_WWARA_125M_SNP.map((b) => (
                    <button
                      key={b.label}
                      type="button"
                      className="btn ghost sm mono"
                      disabled={!isAdmin}
                      title={`Node RX ${b.rx.toFixed(3)} / Node TX ${b.tx.toFixed(3)} MHz (HT ${b.tx.toFixed(3)} -1.6 MHz)`}
                      onClick={() => { setSimplex(false); setForm((p) => ({ ...p, rx_freq_mhz: b.rx, tx_freq_mhz: b.tx })); }}
                    >
                      {b.desc}
                    </button>
                  ))}
                </div>
                <div style={{ display: "flex", gap: 6, flexWrap: "wrap", alignItems: "center" }}>
                  <span className="dim asl-wwara-lbl">WWARA 70cm Duplex Pairs (±9M):</span>
                  {ALLSTAR_WWARA_DUPLEX.map((b) => (
                    <button
                      key={b.label}
                      type="button"
                      className="btn ghost sm mono"
                      disabled={!isAdmin}
                      title={`Node RX ${b.rx} / Node TX ${b.tx} MHz (TX/RX swappable per WWARA)`}
                      onClick={() => { setSimplex(false); setForm((p) => ({ ...p, rx_freq_mhz: b.rx, tx_freq_mhz: b.tx })); }}
                    >
                      {b.desc}
                    </button>
                  ))}
                </div>
              </>
            )}
          </div>

          <div className="form-grid">
            <Field label="RX Frequency (MHz)" hint="Local handheld TX -> LibreSDR RX">
              <input type="number" step="0.0005" className="inp mono" value={form.rx_freq_mhz} onChange={(e) => upd("rx_freq_mhz", parseFloat(e.target.value) || 430.4125)} disabled={!isAdmin} />
            </Field>
            {!simplex && (
              <Field label="TX Frequency (MHz)" hint="LibreSDR TX -> Local handheld RX">
                <input type="number" step="0.0005" className="inp mono" value={form.tx_freq_mhz} onChange={(e) => upd("tx_freq_mhz", parseFloat(e.target.value) || 439.4375)} disabled={!isAdmin} />
              </Field>
            )}
            <Field label="FM Channel Bandwidth">
              <select className="inp" value={form.bw_narrow ? "12.5" : "25"} onChange={(e) => upd("bw_narrow", e.target.value === "12.5")} disabled={!isAdmin}>
                <option value="25">Wide FM — 25 kHz (±5.0 kHz dev)</option>
                <option value="12.5">Narrow FM — 12.5 kHz (±2.5 kHz dev)</option>
              </select>
            </Field>
            <Field label="RF Ports (AD9363A)">
              <div style={{ display: "flex", gap: 8 }}>
                <select className="inp" value={form.rx_port} onChange={(e) => upd("rx_port", Number(e.target.value))} disabled={!isAdmin}>
                  <option value={1}>RX1</option><option value={2}>RX2</option>
                </select>
                <select className="inp" value={form.tx_port} onChange={(e) => upd("tx_port", Number(e.target.value))} disabled={!isAdmin}>
                  <option value={1}>TX1</option><option value={2}>TX2</option>
                </select>
              </div>
            </Field>
            <Field label={`TX Attenuation (${Number(form.tx_atten_db).toFixed(1)} dB)`} hint="-89 dB min to 0 dB max (use -25 to -15 dB for local handheld)">
              <input type="range" min="-60" max="0" step="0.5" value={form.tx_atten_db} onChange={(e) => upd("tx_atten_db", parseFloat(e.target.value))} disabled={!isAdmin} />
            </Field>
            <Field label="RX Gain Mode &amp; Level">
              <div style={{ display: "flex", gap: 8 }}>
                <select className="inp" value={form.rx_gain_mode} onChange={(e) => upd("rx_gain_mode", e.target.value)} disabled={!isAdmin}>
                  <option value="slow_attack">AGC (Slow Attack)</option>
                  <option value="manual">Manual Gain</option>
                </select>
                {form.rx_gain_mode === "manual" && (
                  <input type="number" min="0" max="71" className="inp mono" style={{ width: 80 }} value={form.rx_gain_db} onChange={(e) => upd("rx_gain_db", Number(e.target.value))} disabled={!isAdmin} />
                )}
              </div>
            </Field>
            <Field label="Crystal PPM Trim" hint="Fine LO offset (-25 to +25 ppm)">
              <input type="number" step="0.1" min="-25" max="25" className="inp mono" value={form.ppm_trim} onChange={(e) => upd("ppm_trim", parseFloat(e.target.value) || 0)} disabled={!isAdmin} />
            </Field>
            <Field label="AD9363A IF Architecture" hint="192 kHz Low-IF removes Zero-IF DC/PL buzz">
              <select className="inp" value={form.low_if_en !== false ? "192" : "0"} onChange={(e) => upd("low_if_en", e.target.value === "192")} disabled={!isAdmin}>
                <option value="192">+192 kHz Low-IF (Fs/8, Recommended)</option>
                <option value="0">0 kHz Zero-IF (Direct Conversion)</option>
              </select>
            </Field>
            <Field label="Simplex VCO Isolation" hint="Powers down RX LO during simplex TX (<500 kHz split) to stop dual-VCO pulling on 70cm">
              <label style={{ display: "inline-flex", alignItems: "center", gap: 8, cursor: "pointer", paddingTop: 6 }}>
                <input type="checkbox" checked={form.simplex_rx_lo_pd !== false} onChange={(e) => upd("simplex_rx_lo_pd", e.target.checked)} disabled={!isAdmin} />
                <span>Power down RX LO during simplex TX</span>
              </label>
            </Field>
            <Field label="RF TX Safety">
              <label style={{ display: "inline-flex", alignItems: "center", gap: 8, cursor: "pointer", paddingTop: 6 }}>
                <input type="checkbox" checked={!!form.tx_inhibit} onChange={(e) => upd("tx_inhibit", e.target.checked)} disabled={!isAdmin} />
                <span style={{ color: form.tx_inhibit ? "var(--warn)" : "inherit" }}>TX INHIBIT (Receive-Only Safety Lock)</span>
              </label>
            </Field>
          </div>
        </Card>

        <Card title="Hardware Squelch, CTCSS (PL) &amp; DCS (FPGA DSP)" sub="Independent RX (HT -> Node) and TX (Node -> HT) PL tone gating in Zynq-7020 FPGA" className="span-6">
          <div style={{ display: "grid", gap: 8, marginBottom: 12 }}>
            <div style={{ display: "flex", alignItems: "center", justifyContent: "space-between", gap: 10, padding: "8px 12px", borderRadius: 8, background: "var(--inset)", border: "1px solid var(--border)" }}>
              <div>
                <div style={{ fontWeight: 600, fontSize: "0.84rem" }}>RX PL Gate (HT → Node)</div>
                <div className="dim" style={{ fontSize: "0.74rem" }}>
                  {rxPlOn
                    ? `Required (${Number(form.rx_ctcss_hz).toFixed(1)} Hz) — only HT transmissions with this PL tone open the node`
                    : "Off — pure Carrier + Noise Squelch (no PL tone needed from your HT)"}
                </div>
              </div>
              <button
                type="button"
                className={`btn sm ${rxPlOn ? "primary" : "ghost"}`}
                disabled={!isAdmin}
                onClick={() => setRxPlToggle(!rxPlOn)}
              >
                {rxPlOn ? "RX PL: ON" : "RX PL: OFF"}
              </button>
            </div>
            <div style={{ display: "flex", alignItems: "center", justifyContent: "space-between", gap: 10, padding: "8px 12px", borderRadius: 8, background: "var(--inset)", border: "1px solid var(--border)" }}>
              <div>
                <div style={{ fontWeight: 600, fontSize: "0.84rem" }}>TX PL Encode (Node → HT)</div>
                <div className="dim" style={{ fontSize: "0.74rem" }}>
                  {txPlOn
                    ? `Transmitting ${Number(form.tx_ctcss_hz).toFixed(1)} Hz PL tone to gate your handheld's tone squelch`
                    : "Off (recommended default) — clean voice carrier to your handheld with no PL tone"}
                </div>
              </div>
              <button
                type="button"
                className={`btn sm ${txPlOn ? "primary" : "ghost"}`}
                disabled={!isAdmin}
                onClick={() => setTxPlToggle(!txPlOn)}
              >
                {txPlOn ? "TX PL: ON" : "TX PL: OFF"}
              </button>
            </div>
          </div>
          <div className="form-grid">
            <Field label="COR Squelch Mode">
              <select className="inp" value={form.sql_mode} onChange={(e) => upd("sql_mode", e.target.value)} disabled={!isAdmin}>
                <option value="carrier">Carrier + Noise Squelch Only (No PL)</option>
                <option value="ctcss">Carrier + CTCSS (PL Tone)</option>
                <option value="dcs">Carrier + DCS (Digital Squelch)</option>
                <option value="open">Open Squelch (Bench Monitor)</option>
              </select>
            </Field>
            {rxPlOn && (
              <Field label="RX PL Tone (HT → Node)">
                <select className="inp mono" value={form.rx_ctcss_hz} onChange={(e) => upd("rx_ctcss_hz", parseFloat(e.target.value))} disabled={!isAdmin}>
                  {ALLSTAR_CTCSS_TONES.map((t) => <option key={t} value={t}>{t === 0 ? "Off" : `${t.toFixed(1)} Hz`}</option>)}
                </select>
              </Field>
            )}
            {txPlOn && (
              <Field label="TX PL Tone (Node → HT)">
                <select className="inp mono" value={form.tx_ctcss_hz} onChange={(e) => upd("tx_ctcss_hz", parseFloat(e.target.value))} disabled={!isAdmin}>
                  {ALLSTAR_CTCSS_TONES.map((t) => <option key={t} value={t}>{t === 0 ? "Off" : `${t.toFixed(1)} Hz`}</option>)}
                </select>
              </Field>
            )}
            <Field label="RX DCS Code">
              <select className="inp mono" value={form.rx_dcs_code} onChange={(e) => upd("rx_dcs_code", Number(e.target.value))} disabled={!isAdmin}>
                {ALLSTAR_DCS_CODES.map((c) => <option key={c} value={c}>{fmtDcs(c)}</option>)}
              </select>
            </Field>
            <Field label={`RSSI Open / Close (${form.rssi_open_th} / ${form.rssi_close_th})`}>
              <input type="range" min="200" max="8000" step="100" value={form.rssi_open_th} onChange={(e) => {
                const v = Number(e.target.value);
                setForm((p) => ({ ...p, rssi_open_th: v, rssi_close_th: Math.max(100, Math.round(v * 0.7)) }));
              }} disabled={!isAdmin} />
            </Field>
            <Field label={`HF Noise Squelch (${form.noise_open_th})`} hint="Lower = tighter noise squelch (0 = disabled)">
              <input type="range" min="0" max="10000" step="200" value={form.noise_open_th} onChange={(e) => {
                const v = Number(e.target.value);
                setForm((p) => ({ ...p, noise_open_th: v, noise_close_th: Math.round(v * 1.45) }));
              }} disabled={!isAdmin} />
            </Field>
          </div>
          <div style={{ display: "flex", gap: 16, flexWrap: "wrap", marginTop: 12 }}>
            <label style={{ display: "inline-flex", alignItems: "center", gap: 6, fontSize: "0.84rem" }}>
              <input type="checkbox" checked={!!form.rev_burst_en} onChange={(e) => upd("rev_burst_en", e.target.checked)} disabled={!isAdmin} />
              180° Reverse Burst (Squelch-Tail Elimination)
            </label>
            <label style={{ display: "inline-flex", alignItems: "center", gap: 6, fontSize: "0.84rem" }}>
              <input type="checkbox" checked={!!form.dcs_invert} onChange={(e) => upd("dcs_invert", e.target.checked)} disabled={!isAdmin} />
              Invert DCS Polarity
            </label>
          </div>
        </Card>

        <Card title="Audio DSP, Courtesy Tone &amp; Hardware Morse CW ID" sub="Pre/De-emphasis, 300 Hz HPF washout, TOT, and FCC Part 97.119 FPGA CW ID" className="span-6">
          <div className="form-grid">
            <Field label={`RX Audio Gain (${Number(form.rx_audio_gain).toFixed(2)}x)`}>
              <input type="range" min="0.2" max="3.0" step="0.05" value={form.rx_audio_gain} onChange={(e) => upd("rx_audio_gain", parseFloat(e.target.value))} disabled={!isAdmin} />
            </Field>
            <Field label={`TX Audio Gain (${Number(form.tx_audio_gain).toFixed(2)}x)`}>
              <input type="range" min="0.2" max="3.0" step="0.05" value={form.tx_audio_gain} onChange={(e) => upd("tx_audio_gain", parseFloat(e.target.value))} disabled={!isAdmin} />
            </Field>
            <Field label="Max TX Time-Out Timer (sec)">
              <input type="number" min="15" max="600" className="inp mono" value={form.tot_sec} onChange={(e) => upd("tot_sec", Number(e.target.value) || 180)} disabled={!isAdmin} />
            </Field>
            <Field label="TX Hang Time (ms)">
              <input type="number" min="0" max="3000" step="50" className="inp mono" value={form.hang_ms} onChange={(e) => upd("hang_ms", Number(e.target.value) || 0)} disabled={!isAdmin} />
            </Field>
            <Field label="CW Station ID Text (max 32 chars)">
              <input type="text" maxLength={32} className="inp mono" value={form.cw_id_text} onChange={(e) => upd("cw_id_text", e.target.value.toUpperCase())} disabled={!isAdmin} />
            </Field>
            <Field label="CW Interval (sec) / WPM">
              <div style={{ display: "flex", gap: 8 }}>
                <input type="number" min="60" max="900" className="inp mono" value={form.cw_id_interval_sec} onChange={(e) => upd("cw_id_interval_sec", Number(e.target.value) || 600)} disabled={!isAdmin} />
                <input type="number" min="12" max="32" className="inp mono" style={{ width: 80 }} value={form.cw_wpm} onChange={(e) => upd("cw_wpm", Number(e.target.value) || 20)} disabled={!isAdmin} />
              </div>
            </Field>
          </div>
          <div style={{ display: "flex", gap: 14, flexWrap: "wrap", marginTop: 12 }}>
            <label style={{ display: "inline-flex", alignItems: "center", gap: 6, fontSize: "0.82rem" }}>
              <input type="checkbox" checked={!!form.deemph_en} onChange={(e) => upd("deemph_en", e.target.checked)} disabled={!isAdmin} /> RX De-emph
            </label>
            <label style={{ display: "inline-flex", alignItems: "center", gap: 6, fontSize: "0.82rem" }}>
              <input type="checkbox" checked={!!form.preemph_en} onChange={(e) => upd("preemph_en", e.target.checked)} disabled={!isAdmin} /> TX Pre-emph
            </label>
            <label style={{ display: "inline-flex", alignItems: "center", gap: 6, fontSize: "0.82rem" }}>
              <input type="checkbox" checked={!!form.hpf_en} onChange={(e) => upd("hpf_en", e.target.checked)} disabled={!isAdmin} /> 300 Hz HPF
            </label>
            <label style={{ display: "inline-flex", alignItems: "center", gap: 6, fontSize: "0.82rem" }}>
              <input type="checkbox" checked={!!form.courtesy_en} onChange={(e) => upd("courtesy_en", e.target.checked)} disabled={!isAdmin} /> Courtesy Beep
            </label>
            <label style={{ display: "inline-flex", alignItems: "center", gap: 6, fontSize: "0.82rem" }}>
              <input type="checkbox" checked={!!form.cw_id_en} onChange={(e) => upd("cw_id_en", e.target.checked)} disabled={!isAdmin} /> Periodic CW ID
            </label>
          </div>
        </Card>

        <Card title="Saved RF Channel Presets" sub="1-click simplex / split frequency profiles (also callable via DTMF macros!)" className="span-12">
          {isAdmin && (
            <div className="asl-connect-row" style={{ marginBottom: 12 }}>
              <input type="text" className="inp" style={{ flex: 1, minWidth: 200 }} placeholder="Preset label (e.g. WWARA Hotspot 430.4375 / 439.4375)" value={newPrLabel} onChange={(e) => setNewPrLabel(e.target.value)} />
              <button type="button" className="btn ghost" disabled={busy} onClick={addPreset}>+ Save Current RF Settings as Preset</button>
              <button type="button" className="btn primary" disabled={busy} onClick={() => save()}>{busy ? "Applying..." : "Apply & Save RF Settings"}</button>
            </div>
          )}
          <div style={{ display: "flex", gap: 8, flexWrap: "wrap" }}>
            {(form.presets || []).map((pr, idx) => (
              <div key={idx} style={{ display: "inline-flex", alignItems: "center", gap: 8, padding: "6px 10px", borderRadius: 8, border: "1px solid var(--border)", fontSize: "0.82rem" }}>
                <span className="mono dim">#{idx}</span>
                <b>{pr.label}</b>
                <span className="mono dim">{Number(pr.rx_freq_mhz).toFixed(4)} MHz · PL {pr.rx_ctcss_hz || "Off"}</span>
                {isAdmin && <button type="button" className="btn ghost sm" onClick={() => delPreset(idx)}>×</button>}
              </div>
            ))}
          </div>
          {msg && <div style={{ marginTop: 10 }}><Pill tone="ok" dot>{msg}</Pill></div>}
          {err && <div style={{ marginTop: 10 }}><Pill tone="bad" dot>{err}</Pill></div>}
        </Card>
      </div>
    </div>
  );
}

// ============================================================================
// 3. Secure AllStarLink & EchoLink Node Credentials + Favorites + USB Wi-Fi
// ============================================================================
function AllstarLinksPage({ isAdmin }) {
  const { cfg, setCfg, status } = useAllstarState(2000);
  const [form, setForm] = useAslS(null);
  const [aslPw, setAslPw] = useAslS("");
  const [elPw, setElPw] = useAslS("");
  const [favLabel, setFavLabel] = useAslS("");
  const [favNet, setFavNet] = useAslS("allstar");
  const [favNode, setFavNode] = useAslS("");
  const [wifi, setWifi] = useAslS(null);
  const [wifiSsid, setWifiSsid] = useAslS("");
  const [wifiPsk, setWifiPsk] = useAslS("");
  const [busy, setBusy] = useAslS(false);
  const [msg, setMsg] = useAslS("");
  const [err, setErr] = useAslS("");

  useAslE(() => {
    if (cfg && !form) setForm({ ...cfg });
  }, [cfg]);

  useAslE(() => {
    fetch(aslApiBase() + "/api/allstar/wifi", { cache: "no-store", credentials: "same-origin", headers: aslAuthHeaders(false) })
      .then((r) => (r.ok ? r.json() : null))
      .then((j) => { if (j && j.ok) setWifi(j); })
      .catch(() => {});
  }, []);

  if (!form) {
    return <div className="page"><Card title="AllStar &amp; EchoLink Credentials" className="span-12"><div className="dim">Loading node credentials...</div></Card></div>;
  }

  const saveCreds = async (extra = {}) => {
    setBusy(true); setMsg(""); setErr("");
    try {
      const payload = { ...form, ...extra };
      if (aslPw) payload.allstar_password = aslPw;
      if (elPw)  payload.echolink_password = elPw;
      const r = await fetch(aslApiBase() + "/api/allstar/config", {
        method: "POST", credentials: "same-origin",
        headers: aslAuthHeaders(true), body: JSON.stringify(payload)
      });
      const j = await r.json().catch(() => ({}));
      if (!r.ok || !j.ok) {
        setErr(j.error || `HTTP ${r.status}`);
      } else {
        setCfg(j); setForm({ ...j });
        setAslPw(""); setElPw("");
        setMsg("Credentials encrypted & saved securely to LibreSDR vault (0600, write-only).");
      }
    } catch (e) {
      setErr("Failed to save credentials.");
    } finally {
      setBusy(false);
    }
  };

  const addFav = () => {
    if (!favNode.trim()) return;
    const nf = {
      ...form,
      favorites: [...(form.favorites || []), { label: favLabel.trim() || `${favNet.toUpperCase()} ${favNode.trim()}`, network: favNet, node: favNode.trim(), mode: "transceive" }]
    };
    setForm(nf); setFavLabel(""); setFavNode("");
    saveCreds({ favorites: nf.favorites });
  };

  const delFav = (idx) => {
    const next = (form.favorites || []).filter((_, i) => i !== idx);
    setForm((p) => ({ ...p, favorites: next }));
    saveCreds({ favorites: next });
  };

  const saveWifi = async () => {
    setBusy(true); setMsg(""); setErr("");
    try {
      const r = await fetch(aslApiBase() + "/api/allstar/wifi", {
        method: "POST", credentials: "same-origin",
        headers: aslAuthHeaders(true), body: JSON.stringify({ ssid: wifiSsid, psk: wifiPsk })
      });
      const j = await r.json().catch(() => ({}));
      if (!r.ok || !j.ok) setErr(j.error || `HTTP ${r.status}`);
      else { setWifi(j); setWifiPsk(""); setMsg("Updated USB Wi-Fi configuration."); }
    } catch (e) { setErr("Wi-Fi update failed."); }
    finally { setBusy(false); }
  };

  return (
    <div className="page">
      <div className="grid">
        <Card
          title="AllStarLink Node Credentials (Encrypted Vault)"
          sub="Passwords are encrypted at rest with a device-bound key (0600) and are never returned to browsers"
          className="span-6"
          right={<Pill tone={status && status.allstar_registered ? "ok" : "muted"} dot>{status ? status.allstar_reg_status : "Standby"}</Pill>}
        >
          <div style={{ display: "grid", gap: 8, marginBottom: 12 }}>
            <label style={{ display: "inline-flex", alignItems: "center", gap: 8, cursor: "pointer" }}>
              <input type="checkbox" checked={!!form.allstar_enabled} onChange={(e) => setForm((p) => ({ ...p, allstar_enabled: e.target.checked }))} disabled={!isAdmin} />
              <b>Enable AllStarLink (IAX2) Registration &amp; Linking</b>
            </label>
            <label style={{ display: "inline-flex", alignItems: "center", gap: 8, cursor: "pointer", fontSize: "0.85rem" }}>
              <input type="checkbox" checked={form.allstar_allow_inbound !== false} onChange={(e) => setForm((p) => ({ ...p, allstar_allow_inbound: e.target.checked }))} disabled={!isAdmin} />
              <span>Allow Incoming Connections from Remote AllStar Nodes <span className="dim">(UDP {form.allstar_iax_port || 4569} forwarded on router)</span></span>
            </label>
          </div>
          <div className="form-grid">
            <Field label="AllStar Node Number">
              <input type="text" className="inp mono" placeholder="e.g. 55553" value={form.allstar_node || ""} onChange={(e) => setForm((p) => ({ ...p, allstar_node: e.target.value.replace(/[^0-9]/g, "") }))} disabled={!isAdmin} />
            </Field>
            <Field label="Station Callsign">
              <input type="text" className="inp mono" placeholder="e.g. N0CALL" value={form.allstar_callsign || ""} onChange={(e) => setForm((p) => ({ ...p, allstar_callsign: e.target.value.toUpperCase() }))} disabled={!isAdmin} />
            </Field>
            <Field label="AllStar Node Password (Write-Only)" hint={form.has_allstar_password ? "Stored securely in encrypted vault — leave blank to keep" : "Not yet configured"}>
              <input type="password" className="inp" autoComplete="new-password" placeholder={form.has_allstar_password ? "•••••••• (encrypted — enter new to replace)" : "Enter AllStar node password"} value={aslPw} onChange={(e) => setAslPw(e.target.value)} disabled={!isAdmin} />
            </Field>
            <Field label="IAX2 UDP Port &amp; Registration Server">
              <div style={{ display: "flex", gap: 8, width: "100%" }}>
                <input type="number" className="inp mono" style={{ width: 90, flexShrink: 0 }} value={form.allstar_iax_port || 4569} onChange={(e) => setForm((p) => ({ ...p, allstar_iax_port: Number(e.target.value) || 4569 }))} disabled={!isAdmin} />
                <input type="text" className="inp mono" style={{ flex: "1 1 0", minWidth: 0 }} value={form.allstar_reg_server || "register.allstarlink.org"} onChange={(e) => setForm((p) => ({ ...p, allstar_reg_server: e.target.value }))} disabled={!isAdmin} />
              </div>
            </Field>
          </div>
        </Card>

        <Card
          title="EchoLink Node Credentials (Encrypted Vault)"
          sub="Dial EchoLink nodes via Web UI or RF DTMF (*33 + 6-digit node #)"
          className="span-6"
          right={<Pill tone={status && status.echolink_registered ? "ok" : "muted"} dot>{status ? status.echolink_reg_status : "Standby"}</Pill>}
        >
          <div style={{ marginBottom: 12 }}>
            <label style={{ display: "inline-flex", alignItems: "center", gap: 8, cursor: "pointer" }}>
              <input type="checkbox" checked={!!form.echolink_enabled} onChange={(e) => setForm((p) => ({ ...p, echolink_enabled: e.target.checked }))} disabled={!isAdmin} />
              <b>Enable EchoLink Directory &amp; RTP Linking</b>
            </label>
          </div>
          <div className="form-grid">
            <Field label="EchoLink Callsign (-L / -R)">
              <input type="text" className="inp mono" placeholder="e.g. N0CALL-L" value={form.echolink_callsign || ""} onChange={(e) => setForm((p) => ({ ...p, echolink_callsign: e.target.value.toUpperCase() }))} disabled={!isAdmin} />
            </Field>
            <Field label="EchoLink Node #">
              <input type="text" className="inp mono" placeholder="e.g. 123456" value={form.echolink_node || ""} onChange={(e) => setForm((p) => ({ ...p, echolink_node: e.target.value.replace(/[^0-9]/g, "") }))} disabled={!isAdmin} />
            </Field>
            <Field label="EchoLink Password (Write-Only)" hint={form.has_echolink_password ? "Stored securely in encrypted vault — leave blank to keep" : "Not yet configured"}>
              <input type="password" className="inp" autoComplete="new-password" placeholder={form.has_echolink_password ? "•••••••• (encrypted — enter new to replace)" : "Enter EchoLink password"} value={elPw} onChange={(e) => setElPw(e.target.value)} disabled={!isAdmin} />
            </Field>
            <Field label="Directory Server &amp; Location">
              <input type="text" className="inp" value={form.echolink_location || ""} onChange={(e) => setForm((p) => ({ ...p, echolink_location: e.target.value }))} placeholder="City, State · LibreSDR Hotspot" disabled={!isAdmin} />
            </Field>
          </div>
        </Card>

        {isAdmin && (
          <Card title="Save &amp; Favorite Nodes" className="span-7">
            <div style={{ display: "flex", gap: 8, flexWrap: "wrap", marginBottom: 14 }}>
              <button type="button" className="btn primary" disabled={busy} onClick={() => saveCreds()}>
                {busy ? "Encrypting & Saving..." : "Save AllStar & EchoLink Credentials"}
              </button>
              {form.has_allstar_password && (
                <button type="button" className="btn ghost sm" disabled={busy} onClick={() => saveCreds({ clear_allstar_password: true })}>Clear AllStar PW</button>
              )}
              {form.has_echolink_password && (
                <button type="button" className="btn ghost sm" disabled={busy} onClick={() => saveCreds({ clear_echolink_password: true })}>Clear EchoLink PW</button>
              )}
            </div>
            <div className="asl-connect-row" style={{ marginBottom: 10 }}>
              <select className="inp" style={{ width: 110 }} value={favNet} onChange={(e) => setFavNet(e.target.value)}>
                <option value="allstar">AllStar</option>
                <option value="echolink">EchoLink</option>
              </select>
              <input type="text" className="inp mono" style={{ width: 120 }} placeholder="Node #" value={favNode} onChange={(e) => setFavNode(e.target.value.replace(/[^0-9]/g, ""))} />
              <input type="text" className="inp" style={{ flex: 1, minWidth: 140 }} placeholder="Favorite Name" value={favLabel} onChange={(e) => setFavLabel(e.target.value)} />
              <button type="button" className="btn ghost" onClick={addFav}>+ Add Favorite</button>
            </div>
            <div style={{ display: "flex", gap: 8, flexWrap: "wrap" }}>
              {(form.favorites || []).map((fv, idx) => (
                <div key={idx} style={{ display: "inline-flex", alignItems: "center", gap: 6, padding: "5px 10px", borderRadius: 8, border: "1px solid var(--border)", fontSize: "0.82rem" }}>
                  <Pill tone={fv.network === "echolink" ? "warn" : "ok"}>{fv.network === "echolink" ? "EL" : "ASL"}</Pill>
                  <b>{fv.label}</b> <span className="mono dim">({fv.node})</span>
                  <button type="button" className="btn ghost sm" onClick={() => delFav(idx)}>×</button>
                </div>
              ))}
            </div>
            {msg && <div style={{ marginTop: 10 }}><Pill tone="ok" dot>{msg}</Pill></div>}
            {err && <div style={{ marginTop: 10 }}><Pill tone="bad" dot>{err}</Pill></div>}
          </Card>
        )}

        {/* USB Wi-Fi Dongle Helper */}
        <Card title="USB Wi-Fi Dongle (Portable Hotspot)" sub="Optional wlan0 adapter via LibreSDR USB-OTG (RT5370 / RTL8192CU / RTL8188EU)" className="span-5">
          <div style={{ display: "flex", gap: 8, flexWrap: "wrap", marginBottom: 10 }}>
            <Pill tone={wifi && wifi.present ? (wifi.state === "COMPLETED" ? "ok" : "warn") : "muted"} dot>
              {wifi && wifi.present ? `wlan0: ${wifi.state}${wifi.ssid ? ` (${wifi.ssid})` : ""}${wifi.ip ? ` · ${wifi.ip}` : ""}` : "No USB Wi-Fi dongle detected (using Ethernet / USB)"}
            </Pill>
          </div>
          <div className="dim" style={{ fontSize: "0.78rem", marginBottom: 10 }}>
            LibreSDR has no built-in Wi-Fi chip, and AD9363A cannot simultaneously tune 2.4 GHz Wi-Fi and 2m/70cm FM — plug any stock-supported USB Wi-Fi nano dongle (RT5370 / RTL8192CU / RTL8188EU) into USB-OTG for untethered portable operation.
          </div>
          {isAdmin && wifi && wifi.present && (
            <div className="asl-connect-row" style={{ marginBottom: 0 }}>
              <input type="text" className="inp" style={{ flex: 1, minWidth: 120 }} placeholder="Wi-Fi SSID" value={wifiSsid} onChange={(e) => setWifiSsid(e.target.value)} />
              <input type="password" className="inp" style={{ flex: 1, minWidth: 120 }} placeholder="WPA2 Passphrase" value={wifiPsk} onChange={(e) => setWifiPsk(e.target.value)} />
              <button type="button" className="btn primary sm" disabled={busy || !wifiSsid} onClick={saveWifi}>Connect Wi-Fi</button>
            </div>
          )}
        </Card>
      </div>
    </div>
  );
}

// ============================================================================
// 4. Hardware DTMF Tone Actions & Custom Macro Editor
// ============================================================================
function AllstarDtmfPage({ isAdmin }) {
  const { cfg, setCfg } = useAllstarState(0);
  const [form, setForm] = useAslS(null);
  const [pinInput, setPinInput] = useAslS("");
  const [newCode, setNewCode] = useAslS("*55");
  const [newLabel, setNewLabel] = useAslS("");
  const [newAction, setNewAction] = useAslS("connect_allstar");
  const [newTarget, setNewTarget] = useAslS("");
  const [busy, setBusy] = useAslS(false);
  const [msg, setMsg] = useAslS("");
  const [err, setErr] = useAslS("");

  useAslE(() => {
    if (cfg && !form) setForm({ ...cfg });
  }, [cfg]);

  if (!form) {
    return <div className="page"><Card title="DTMF Commands &amp; Macros" className="span-12"><div className="dim">Loading DTMF configuration...</div></Card></div>;
  }

  const save = async (override = null) => {
    setBusy(true); setMsg(""); setErr("");
    try {
      const payload = { ...(override || form) };
      if (pinInput) payload.dtmf_pin = pinInput;
      const r = await fetch(aslApiBase() + "/api/allstar/config", {
        method: "POST", credentials: "same-origin",
        headers: aslAuthHeaders(true), body: JSON.stringify(payload)
      });
      const j = await r.json().catch(() => ({}));
      if (!r.ok || !j.ok) setErr(j.error || `HTTP ${r.status}`);
      else { setCfg(j); setForm({ ...j }); setPinInput(""); setMsg("Saved DTMF hardware decoder & macro actions."); }
    } catch (e) { setErr("Failed to save DTMF settings."); }
    finally { setBusy(false); }
  };

  const addMacro = () => {
    const code = newCode.trim().toUpperCase().replace(/[^0-9A-D*#]/g, "");
    if (!code) return;
    const next = [...(form.macros || []), {
      code, label: newLabel.trim() || `${code} ${newAction}`,
      action: newAction, target: newTarget.trim(), enabled: true
    }];
    const nf = { ...form, macros: next };
    setForm(nf); setNewLabel(""); setNewTarget("");
    save(nf);
  };

  const toggleMacro = (idx) => {
    const next = (form.macros || []).map((m, i) => i === idx ? { ...m, enabled: !m.enabled } : m);
    const nf = { ...form, macros: next };
    setForm(nf);
    save(nf);
  };

  const delMacro = (idx) => {
    const next = (form.macros || []).filter((_, i) => i !== idx);
    const nf = { ...form, macros: next };
    setForm(nf);
    save(nf);
  };

  return (
    <div className="page">
      <div className="grid">
        <Card title="Hardware DTMF Decoder &amp; Built-In SHARI / app_rpt Commands" sub="Decoded directly inside Zynq-7020 FPGA 8-tone Goertzel engine with audio muting gate" className="span-12">
          <div style={{ display: "grid", gridTemplateColumns: "repeat(auto-fit, minmax(220px, 1fr))", gap: 10, marginBottom: 14 }}>
            <label style={{ display: "inline-flex", alignItems: "center", gap: 8 }}>
              <input type="checkbox" checked={!!form.dtmf_en} onChange={(e) => setForm((p) => ({ ...p, dtmf_en: e.target.checked }))} disabled={!isAdmin} />
              <b>Enable FPGA Hardware DTMF Decoder</b>
            </label>
            <label style={{ display: "inline-flex", alignItems: "center", gap: 8 }}>
              <input type="checkbox" checked={!!form.dtmf_mute_audio} onChange={(e) => setForm((p) => ({ ...p, dtmf_mute_audio: e.target.checked }))} disabled={!isAdmin} />
              Mute DTMF Tones to AllStar Network
            </label>
            <label style={{ display: "inline-flex", alignItems: "center", gap: 8 }}>
              <input type="checkbox" checked={!!form.dtmf_allow_connect} onChange={(e) => setForm((p) => ({ ...p, dtmf_allow_connect: e.target.checked }))} disabled={!isAdmin} />
              Allow Connect (<span className="mono">*2 / *3 / *33xxxxxx</span>)
            </label>
            <label style={{ display: "inline-flex", alignItems: "center", gap: 8 }}>
              <input type="checkbox" checked={!!form.dtmf_allow_disconnect} onChange={(e) => setForm((p) => ({ ...p, dtmf_allow_disconnect: e.target.checked }))} disabled={!isAdmin} />
              Allow Disconnect (<span className="mono">*1 / *73</span>)
            </label>
            <label style={{ display: "inline-flex", alignItems: "center", gap: 8 }}>
              <input type="checkbox" checked={!!form.dtmf_allow_parrot} onChange={(e) => setForm((p) => ({ ...p, dtmf_allow_parrot: e.target.checked }))} disabled={!isAdmin} />
              Allow RF Audio Parrot (<span className="mono">*55</span>)
            </label>
            <label style={{ display: "inline-flex", alignItems: "center", gap: 8 }}>
              <input type="checkbox" checked={!!form.dtmf_allow_status} onChange={(e) => setForm((p) => ({ ...p, dtmf_allow_status: e.target.checked }))} disabled={!isAdmin} />
              Allow Status &amp; Time (<span className="mono">*70 / *81</span>)
            </label>
            <label style={{ display: "inline-flex", alignItems: "center", gap: 8 }}>
              <input type="checkbox" checked={!!form.dtmf_allow_cwid} onChange={(e) => setForm((p) => ({ ...p, dtmf_allow_cwid: e.target.checked }))} disabled={!isAdmin} />
              Allow Forced CW ID (<span className="mono">*80</span>)
            </label>
          </div>
          {isAdmin && (
            <div style={{ display: "flex", gap: 10, flexWrap: "wrap", alignItems: "flex-end", paddingTop: 10, borderTop: "1px solid var(--border)" }}>
              <Field label="Optional RF DTMF Security PIN Prefix (Write-Only)" hint={form.has_dtmf_pin ? "PIN active — all RF commands must start with PIN" : "None (open to local PL/RF users)"}>
                <input type="password" className="inp mono" style={{ width: 220 }} placeholder={form.has_dtmf_pin ? "•••• (configured)" : "e.g. 99"} value={pinInput} onChange={(e) => setPinInput(e.target.value.replace(/[^0-9A-D*#]/g, ""))} />
              </Field>
              <button type="button" className="btn primary" disabled={busy} onClick={() => save()}>Save DTMF Settings</button>
              {form.has_dtmf_pin && (
                <button type="button" className="btn ghost" disabled={busy} onClick={() => save({ ...form, clear_dtmf_pin: true })}>Remove PIN</button>
              )}
            </div>
          )}
        </Card>

        <Card title="Custom DTMF Tone Actions &amp; Macros" sub="Map any RF DTMF sequence (e.g. *51, *60, #9) to 1-touch node links, presets, or controls" className="span-12">
          {isAdmin && (
            <div className="asl-connect-row">
              <input type="text" className="inp mono" style={{ width: 95 }} placeholder="*51" value={newCode} onChange={(e) => setNewCode(e.target.value.toUpperCase().replace(/[^0-9A-D*#]/g, ""))} />
              <input type="text" className="inp" style={{ flex: 1, minWidth: 150 }} placeholder="Action Description" value={newLabel} onChange={(e) => setNewLabel(e.target.value)} />
              <select className="inp" style={{ minWidth: 220 }} value={newAction} onChange={(e) => setNewAction(e.target.value)}>
                {ALLSTAR_MACRO_ACTIONS.map((a) => <option key={a.id} value={a.id}>{a.label}</option>)}
              </select>
              <input type="text" className="inp mono" style={{ width: 130 }} placeholder="Target / Node #" value={newTarget} onChange={(e) => setNewTarget(e.target.value)} />
              <button type="button" className="btn primary" disabled={busy || !newCode.trim()} onClick={addMacro}>+ Add Macro</button>
            </div>
          )}

          <div className="asl-table-wrap">
            <table className="tbl" style={{ width: "100%", fontSize: "0.84rem" }}>
              <thead>
                <tr><th>DTMF Code</th><th>Description</th><th>Action</th><th>Target</th><th>Status</th><th></th></tr>
              </thead>
              <tbody>
                {(form.macros || []).map((m, idx) => (
                  <tr key={idx}>
                    <td className="mono"><b>{m.code}</b></td>
                    <td>{m.label}</td>
                    <td className="mono dim">{m.action}</td>
                    <td className="mono">{m.target || "—"}</td>
                    <td><Pill tone={m.enabled ? "ok" : "muted"} dot>{m.enabled ? "Enabled" : "Disabled"}</Pill></td>
                    <td style={{ textAlign: "right", whiteSpace: "nowrap" }}>
                      {isAdmin && (
                        <>
                          <button type="button" className="btn ghost sm" onClick={() => toggleMacro(idx)} style={{ marginRight: 6 }}>{m.enabled ? "Disable" : "Enable"}</button>
                          <button type="button" className="btn ghost sm" onClick={() => delMacro(idx)}>Delete</button>
                        </>
                      )}
                    </td>
                  </tr>
                ))}
              </tbody>
            </table>
          </div>
          {msg && <div style={{ marginTop: 10 }}><Pill tone="ok" dot>{msg}</Pill></div>}
          {err && <div style={{ marginTop: 10 }}><Pill tone="bad" dot>{err}</Pill></div>}
        </Card>
      </div>
    </div>
  );
}

Object.assign(window, { AllstarNodePage, AllstarRfPage, AllstarLinksPage, AllstarDtmfPage });
