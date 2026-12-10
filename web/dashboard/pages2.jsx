// Modified by Christos Nikolaou (SV1EIA) 2026.
// Christos Nikolaou can be reached by email at : sv1eia@gmail.com
// pages2.jsx — DATV Controller, Versions, Network (the Analysis page is tsanalyzer.jsx)
const { useState: useS2, useEffect: useE2, useRef: useR2 } = React;

// useState backed by localStorage: initial value comes from the last saved
// browser value (falling back to `initial` if never saved), and every
// subsequent change is persisted automatically — so re-opening the DATV
// Controller shows the last-used settings immediately, before any MQTT
// retained state has had a chance to arrive and override it. `parse` converts
// the stored string back (default: identity, i.e. plain strings).
function useLS2(key, initial, parse = (s) => s) {
  const [v, setV] = useS2(() => {
    const raw = localStorage.getItem(key);
    return raw != null ? parse(raw) : (typeof initial === 'function' ? initial() : initial);
  });
  useE2(() => { localStorage.setItem(key, String(v)); }, [key, v]);
  return [v, setV];
}

// ── QO-100 Wideband transponder bandplan ──────────────────────────────────────
// Downlink 10491.0–10500.5 MHz · Uplink = DL − 8089.5 MHz
const QO100_LO = 10491.0, QO100_HI = 10500.5, QO100_DL2UL = -8089.5;

const QO100_ROWS = [
  {
    key: 'wide', label: 'Wide', color: 'var(--c-blue)', h: 28, y: 20,
    slots: [
      { id: 'bcn', label: 'BCN', dl: 10491.5, bw: 1.5, sr: 1500000, fixed: true },
      { id: 'w1',  label: 'W1',  dl: 10493.25, bw: 1.5, sr: 1000000 },
      { id: 'w2',  label: 'W2',  dl: 10494.75, bw: 1.5, sr: 1000000 },
      { id: 'w3',  label: 'W3',  dl: 10496.25, bw: 1.5, sr: 1000000 },
    ],
  },
  {
    key: 'narrow', label: 'Narrow', color: 'var(--accent)', h: 18, y: 52,
    slots: Array.from({ length: 14 }, (_, i) => ({
      id: `n${i+1}`, label: `N${i+1}`, dl: 10492.75 + i * 0.5, bw: 0.5, sr: 333000,
    })),
  },
  {
    key: 'vn', label: 'VN', color: 'var(--ok)', h: 11, y: 74,
    slots: Array.from({ length: 27 }, (_, i) => ({
      id: `vn${i+1}`, label: '', dl: 10492.75 + i * 0.25, bw: 0.25, sr: 125000,
    })),
  },
];

// allowFixed: the beacon slot can be clicked too (a receiver can tune to it; the transmitter page cannot use it)
function QO100Plan({ currentUlHz, onSelect, signals = [], allowFixed = false }) {
  const ref = React.useRef(null);
  const [W, setW] = useS2(260);
  const [hov, setHov] = useS2(null);
  useE2(() => {
    if (!ref.current) return;
    const ro = new ResizeObserver(e => setW(e[0].contentRect.width));
    ro.observe(ref.current);
    return () => ro.disconnect();
  }, []);

  const f2x = f => (f - QO100_LO) / (QO100_HI - QO100_LO) * W;
  const bw2w = bw => Math.max(1, bw / (QO100_HI - QO100_LO) * W - 1);
  const allSlots = QO100_ROWS.flatMap(r => r.slots.map(s => ({ ...s, row: r })));
  const hovSlot = allSlots.find(s => s.id === hov);

  // Live signals (qo100wb.js, from the BATC spectrum feed): a slot lights up when a signal of its row's symbol
  // rate (wide >= 1 MS, narrow 250-500 kS, very narrow <= 125 kS) is centred inside it; the beacon lights BCN.
  const rowOfSr = sr => sr >= 1000 ? 'wide' : sr >= 250 ? 'narrow' : 'vn';
  const liveBySlot = {};
  for (const sig of signals)
    for (const row of QO100_ROWS)
      for (const s of row.slots)
        if (sig.beacon ? s.id === 'bcn' : (row.key === rowOfSr(sig.sr) && Math.abs(sig.freq - s.dl) <= s.bw / 2 + 0.01)) liveBySlot[s.id] = sig;

  // Current TX frequency marker (convert UL → DL)
  const curDl = currentUlHz ? currentUlHz / 1e6 - QO100_DL2UL : null;

  const SVG_H = 112;
  const AXIS_Y = 90;

  return (
    <div ref={ref} style={{ width: '100%', overflow: 'hidden' }}>
      <svg width={W} height={SVG_H} style={{ display: 'block' }}>

        {/* Frequency axis ticks */}
        {[10491,10492,10493,10494,10495,10496,10497,10498,10499,10500].map(f => (
          <g key={f}>
            <line x1={f2x(f)} y1={AXIS_Y} x2={f2x(f)} y2={AXIS_Y+5} stroke="var(--dim)" strokeOpacity={0.5} />
            <text x={f2x(f)} y={AXIS_Y+14} textAnchor="middle" fontSize={7} fill="var(--dim)" opacity={0.65}>
              {String(f).slice(-3)}
            </text>
          </g>
        ))}
        <text x={2} y={AXIS_Y+14} fontSize={7} fill="var(--dim)" opacity={0.45}>104</text>
        <line x1={0} y1={AXIS_Y} x2={W} y2={AXIS_Y} stroke="var(--dim)" strokeOpacity={0.2} />

        {/* UL label */}
        <text x={W/2} y={SVG_H-2} textAnchor="middle" fontSize={7} fill="var(--dim)" opacity={0.5}>
          UL: {curDl ? ((curDl + QO100_DL2UL)*1000).toFixed(0)+' kHz' : '2402–2410 MHz'}
        </text>

        {/* Rows */}
        {QO100_ROWS.map(row => (
          <g key={row.key}>
            <text x={2} y={row.y - 3} fontSize={6.5} fill={row.color} opacity={0.8} fontWeight="600">{row.label}</text>
            {row.slots.map(s => {
              const x = f2x(s.dl - s.bw / 2);
              const sw = bw2w(s.bw);
              const isHov = hov === s.id;
              const live = liveBySlot[s.id];
              const color = s.id === 'bcn' ? 'var(--c-coral)' : row.color;
              return (
                <g key={s.id}
                   style={{ cursor: s.fixed && !allowFixed ? 'default' : 'pointer' }}
                   onMouseEnter={() => setHov(s.id)}
                   onMouseLeave={() => setHov(null)}
                   onClick={() => (!s.fixed || allowFixed) && onSelect((s.dl + QO100_DL2UL) * 1e6, s.sr)}>
                  <rect x={x} y={row.y} width={sw} height={row.h}
                    fill={color} fillOpacity={live || isHov ? 1 : 0.55} rx={1}
                    stroke={live ? 'white' : 'none'} strokeWidth={live ? 1.5 : 0} />
                  {sw > 16 && (
                    <text x={x + sw/2} y={row.y + row.h/2 + 3.5}
                      textAnchor="middle" fontSize={8} fill="white" fontWeight="600"
                      style={{ pointerEvents: 'none' }}>
                      {s.label}
                    </text>
                  )}
                </g>
              );
            })}
          </g>
        ))}

        {/* Where each live signal really sits: its measured width, just above the axis */}
        {signals.map((sig, i) => (
          <rect key={i} x={f2x(sig.start)} y={AXIS_Y - 4} width={Math.max(2, f2x(sig.end) - f2x(sig.start))} height={3}
            fill="white" fillOpacity={sig.beacon ? 0.45 : 0.9} />
        ))}

        {/* Current frequency marker */}
        {curDl && curDl >= QO100_LO && curDl <= QO100_HI && (
          <line x1={f2x(curDl)} y1={16} x2={f2x(curDl)} y2={AXIS_Y}
            stroke="white" strokeWidth={1.5} strokeOpacity={0.7} strokeDasharray="3,2" />
        )}

        {/* Hover tooltip */}
        {hovSlot && (
          <g>
            <rect x={0} y={0} width={W} height={16} fill="var(--bg-card)" fillOpacity={0.92} />
            <text x={W/2} y={11} textAnchor="middle" fontSize={9} fill="var(--fg)">
              {hovSlot.label || hovSlot.id.toUpperCase()} · DL {hovSlot.dl.toFixed(2)} · UL {(hovSlot.dl+QO100_DL2UL).toFixed(2)} MHz · {(hovSlot.sr/1000).toFixed(0)} kS{liveBySlot[hovSlot.id] ? ` · live ${liveBySlot[hovSlot.id].sr} kS, ${liveBySlot[hovSlot.id].level.toFixed(0)} dB` : ''}
            </text>
          </g>
        )}
      </svg>
    </div>
  );
}

// UDP source address must be "x.x.x.x:port" (each octet 0-255, port 1-65535)
// before it's pushed to the device over MQTT — a malformed value would break
// the receiver's UDP socket bind.
function isValidUdpAddr(s) {
  const m = /^(\d{1,3})\.(\d{1,3})\.(\d{1,3})\.(\d{1,3}):(\d{1,5})$/.exec(s || '');
  if (!m) return false;
  if (m.slice(1, 5).some(o => Number(o) > 255)) return false;
  const port = Number(m[5]);
  return port >= 1 && port <= 65535;
}

function DATV({ d, callsign }) {
  const dv = d.datv || {};
  const call = callsign || 'F5OEO';
  const pub = (path, val) => d.publish('pluto/' + call + '/' + path, String(val));

  // TX on-air is intentionally NOT persisted/restored from the browser —
  // it must always reflect live device state (see the tx/mute sync effect
  // below), never a stale "was transmitting last time" value that could
  // otherwise look like an unintended auto-key-up while waiting for MQTT.
  const [onAir, setOnAir] = useS2(false);
  const [freqHz, setFreqHz] = useLS2('datv_tx_frequency', 437000000, parseFloat);
  const [gain, setGain] = useLS2('datv_tx_gain', -11, parseFloat);
  const [digitalGain, setDigitalGain] = useLS2('datv_digitalgain', 0, parseFloat);
  const [mode, setMode] = useLS2('datv_stream_mode', 'dvbs2-ts');
  const [modu, setModu] = useLS2('datv_constel', 'qpsk');
  const [sr, setSr] = useLS2('datv_symbolrate', 250000, (s) => parseInt(s));
  const [fec, setFec] = useLS2('datv_fec', '2/3');
  const [fecMode, setFecMode] = useLS2('datv_fecmode', 'fixed');
  const [pilots, setPilots] = useLS2('datv_pilots', '0');
  const [frame, setFrame] = useLS2('datv_frame', 'long');
  const [firFilter, setFirFilter] = useLS2('datv_firfilter', '0');
  const [tsSource, setTsSource] = useLS2('datv_tssource', '0');
  const [tsAddr, setTsAddr] = useLS2('datv_tsaddr', '239.0.0.1:5004');
  const [lnbLo, setLnbLo] = useLS2('datv_lnb_lo', 9750e6, parseFloat);
  // Sync from MQTT retained values on first arrival
  useE2(() => { if (dv['tx/frequency']             != null) setFreqHz(parseFloat(dv['tx/frequency'])); },           [dv['tx/frequency']]);
  useE2(() => { if (dv['tx/gain']                  != null) setGain(parseFloat(dv['tx/gain'])); },                  [dv['tx/gain']]);
  useE2(() => { if (dv['tx/dvbs2/digitalgain']     != null) setDigitalGain(parseFloat(dv['tx/dvbs2/digitalgain'])); }, [dv['tx/dvbs2/digitalgain']]);
  useE2(() => { if (dv['tx/mute']                  != null) setOnAir(dv['tx/mute'] === '0'); },                     [dv['tx/mute']]);
  useE2(() => { if (dv['tx/stream/mode']           != null) setMode(dv['tx/stream/mode']); },                       [dv['tx/stream/mode']]);
  useE2(() => { if (dv['tx/dvbs2/constel']         != null) setModu(dv['tx/dvbs2/constel']); },                     [dv['tx/dvbs2/constel']]);
  useE2(() => { if (dv['tx/dvbs2/sr']              != null) setSr(parseInt(dv['tx/dvbs2/sr'])); },                  [dv['tx/dvbs2/sr']]);
  // fecMode and fec are tracked independently so the FEC dropdown always
  // keeps showing the last selected rate even while in variable mode.
  useE2(() => { if (dv['tx/dvbs2/fecmode'] != null) setFecMode(dv['tx/dvbs2/fecmode']); }, [dv['tx/dvbs2/fecmode']]);
  useE2(() => { if (dv['tx/dvbs2/fec']     != null) setFec(dv['tx/dvbs2/fec']); },         [dv['tx/dvbs2/fec']]);
  useE2(() => { if (dv['tx/dvbs2/pilots']          != null) setPilots(dv['tx/dvbs2/pilots']); },                    [dv['tx/dvbs2/pilots']]);
  useE2(() => { if (dv['tx/dvbs2/frame']           != null) setFrame(dv['tx/dvbs2/frame']); },                      [dv['tx/dvbs2/frame']]);
  useE2(() => { if (dv['tx/dvbs2/firfilter']       != null) setFirFilter(dv['tx/dvbs2/firfilter']); },              [dv['tx/dvbs2/firfilter']]);
  useE2(() => { if (dv['tx/dvbs2/tssourcemode']    != null) setTsSource(dv['tx/dvbs2/tssourcemode']); },            [dv['tx/dvbs2/tssourcemode']]);
  useE2(() => { if (dv['tx/dvbs2/tssourceaddress'] != null) setTsAddr(dv['tx/dvbs2/tssourceaddress']); },           [dv['tx/dvbs2/tssourceaddress']]);

  const isDvbs2 = mode === 'dvbs2-ts' || mode === 'dvbs2-gse';
  const hasStream = isDvbs2 || mode === 'dvbs';
  const hasSr = hasStream;

  const fecNum = (s) => { if (s === 'auto') return 0.5; const [a, b] = s.split('/'); return parseFloat(a) / parseFloat(b); };
  const moduBits = { qpsk: 2, '8psk': 3, '16apsk': 4, '32apsk': 5 };
  // DVB-S2 MODCOD table (ETSI EN 302 307, Table 12) — valid FEC rates per constellation
  const fecByModu = {
    qpsk: ['1/4', '1/3', '2/5', '1/2', '3/5', '2/3', '3/4', '4/5', '5/6', '8/9', '9/10'],
    '8psk': ['3/5', '2/3', '3/4', '5/6', '8/9', '9/10'],
    '16apsk': ['2/3', '3/4', '4/5', '5/6', '8/9', '9/10'],
    '32apsk': ['3/4', '4/5', '5/6', '8/9', '9/10'],
  };
  const fecOpts = fecByModu[modu] || fecByModu.qpsk;
  // End-to-end (framing + encapsulation) efficiency at full buffer, from the
  // DVB-S2 implementation guideline (DVB BlueBook A171-1, Table 11): GSE
  // (direct IP, no MPE) is much more efficient than MPEG/MPE-over-TS, and
  // short frames carry slightly more relative overhead than normal frames.
  const encapFactor = mode === 'dvbs2-gse'
    ? (frame === 'short' ? 0.96 : 0.97)
    : (frame === 'short' ? 0.87 : 0.88);
  const netBitrateKbps = dv['tx/dvbs2/ts/bitrate']
    ? Math.round(parseFloat(dv['tx/dvbs2/ts/bitrate']) / 1000)
    : Math.round(sr * (moduBits[modu] || 2) * fecNum(fecMode === 'variable' ? 'auto' : fec) * encapFactor / 1000);
  const netBitrateReal = !!dv['tx/dvbs2/ts/bitrate'];
  const tsBitrateStr = hasStream ? netBitrateKbps + ' Kb/s' + (netBitrateReal ? '' : ' (est.)') : '—';
  const queue = dv['tx/dvbs2/queue'] ? parseInt(dv['tx/dvbs2/queue']) : 0;
  const queueWarn = queue > 100;
  // Stable estimate for the OBS push in variable (ACM) mode — always the
  // calculated figure (never the live tx/dvbs2/ts/bitrate telemetry, which
  // fluctuates continuously as ACM adapts), so it only moves with sr/frame.
  const estBitrateKbps = Math.round(sr * (moduBits[modu] || 2) * fecNum('auto') * encapFactor / 1000);

  // Push OBS auto-bitrate whenever net bitrate changes (mirrors DATVObs effect).
  // In variable FEC (ACM) mode this uses estBitrateKbps instead of the live
  // achieved bitrate — otherwise every ACM fluctuation would keep forcing the
  // encoder to reconfigure/restart. `pilots` is listed explicitly below so a
  // pilots toggle still notifies OBS even though it isn't (yet) a factor in
  // the estimate itself.
  useE2(() => {
    const obsIp   = localStorage.getItem('datv_obs_ip')   || '';
    const obsPass = localStorage.getItem('datv_obs_pass') || '';
    if (!obsIp || !hasStream) return;
    const bitrateToSend = fecMode === 'variable' ? estBitrateKbps : netBitrateKbps;
    const tsAddrVal = dv['tx/dvbs2/tssourceaddress'] || '';
    const msg = { bitrate: bitrateToSend, host: obsIp, mode: 'record', format: 'mpegts' };
    if (obsPass)    msg.password = obsPass;
    if (tsAddrVal)  msg.url = `udp://${tsAddrVal}?pkt_size=1316&bitrate=${bitrateToSend * 1000}`;
    d.publish('encoder/auto_bitrate', JSON.stringify(msg));
  }, [netBitrateKbps, estBitrateKbps, hasStream, fecMode, pilots]);

  // Re-publish all DVB-S2 parameters when leaving passthrough mode
  const prevModeRef = React.useRef(mode);
  useE2(() => {
    const prev = prevModeRef.current;
    prevModeRef.current = mode;
    if (prev !== 'pass' || mode === 'pass') return;
    // Transition pass → DVB: push all retained values back to device
    pub('tx/dvbs2/sr', sr);
    pub('tx/dvbs2/constel', modu);
    pub('tx/dvbs2/pilots', pilots);
    pub('tx/dvbs2/frame', frame);
    pub('tx/dvbs2/firfilter', firFilter);
    if (fecMode === 'variable') { pub('tx/dvbs2/fecmode', 'variable'); }
    else { pub('tx/dvbs2/fecmode', 'fixed'); pub('tx/dvbs2/fec', fec); }
    if (tsSource === '0') pub('tx/dvbs2/tssourceaddress', tsAddr);
    pub('tx/dvbs2/tssourcemode', tsSource);
    pub('tx/frequency', freqHz);
    pub('tx/gain', gain);
    if (modu === 'qpsk') pub('tx/dvbs2/digitalgain', digitalGain);
  }, [mode]);


  const modeLabels = { test: 'Test tone', pass: 'Passthrough', 'dvbs2-ts': 'DVB-S2/TS', 'dvbs2-gse': 'DVB-S2/GSE', dvbs: 'DVB-S' };
  const modeOpts = Object.entries(modeLabels).map(([v, l]) => ({ v, l }));

  return (
    <div className="page">
      <div className="datv-head">
        <div className="rf-panel tx" style={{ minWidth: 160 }}>
          <div className="rf-panel-head"><span className="rf-tag tx">TX</span>Transmit</div>
          <div className="bigstat-grid">
            <div className={`bigstat switchable${onAir ? ' active' : ''}`}
              style={{'--ac': 'var(--c-pink)'}}
              onClick={() => { const v = !onAir; setOnAir(v); pub('tx/mute', v ? '0' : '1'); }}>
              <div className="bigstat-label"><Icon name="power" size={13} />PTT</div>
              <div className="bigstat-val mono">{onAir ? 'ON AIR' : 'STANDBY'}</div>
            </div>
          </div>
        </div>
        <div className="datv-title">
          <span className="datv-sub mono">{call} · {modeLabels[mode] || mode}{isDvbs2 ? ' · ' + modu.toUpperCase() : ''}</span>
        </div>
      </div>

      <div className="grid-12">
        <Card title="Modulator" sub="PlutoSDR DVB-S / DVB-S2 transmitter" className="span-7">
          <div className="form-grid">
            <div style={{ gridColumn: '1 / -1' }}>
              <Field label="Frequency" hint="47 MHz – 6 GHz">
                <FreqTuner value={freqHz} digits={12} min={47e6} max={6e9} unit="Hz"
                  sub={(v) => (v / 1e6).toFixed(3) + ' MHz'}
                  onChange={(v) => { setFreqHz(v); pub('tx/frequency', v); }} />
              </Field>
            </div>
            <Field label="TX gain" hint="−80 to 0 dB · step 0.25">
              <Slider value={gain} min={-80} max={0} step={0.25}
                onChange={(v) => { setGain(v); pub('tx/gain', v); }} unit=" dB" fmt={(v) => v.toFixed(2)} />
            </Field>
            {isDvbs2 && (
              <div className={modu === 'qpsk' ? '' : 'ftuner-disabled'}>
                <Field label="Fine gain" hint="−6 to +3 dB · step 0.01 · QPSK only">
                  <Slider value={digitalGain} min={-6} max={3} step={0.01}
                    onChange={(v) => { setDigitalGain(v); pub('tx/dvbs2/digitalgain', v); }} unit=" dB" fmt={(v) => v.toFixed(2)} />
                </Field>
              </div>
            )}
            <Field label="Stream mode">
              <Select value={mode} onChange={(v) => {
                setMode(v); pub('tx/stream/mode', v);
                // Current FEC may not be valid in the new mode (DVB-S Viterbi
                // rates vs DVB-S2 MODCOD rates) — fall back to a safe default
                const dvbsRates = ['1/2', '2/3', '3/4', '5/6', '7/8'];
                if (v === 'dvbs' && !dvbsRates.includes(fec)) {
                  setFec('3/4'); setFecMode('fixed'); pub('tx/dvbs2/fecmode', 'fixed'); pub('tx/dvbs2/fec', '3/4');
                } else if (v !== 'dvbs' && fecMode !== 'variable' && !(fecByModu[modu] || fecByModu.qpsk).includes(fec)) {
                  setFecMode('variable'); pub('tx/dvbs2/fecmode', 'variable');
                }
              }} options={modeOpts} />
            </Field>
            {hasSr && (
              <Field label="Symbol rate" hint="25 – 4 000 kS/s">
                <div style={{ display: 'flex', gap: 6 }}>
                  <Select value={[125000,250000,333000,500000,1000000].includes(sr) ? sr : 'custom'}
                    onChange={(v) => { if (v === 'custom') return; const n = parseInt(v); setSr(n); pub('tx/dvbs2/sr', n); }}
                    options={[{v:125000,l:'125 kS'},{v:250000,l:'250 kS'},{v:333000,l:'333 kS'},{v:500000,l:'500 kS'},{v:1000000,l:'1 MS'},{v:'custom',l:'Custom'}]} />
                  <TextInput value={(sr/1000).toFixed(sr%1000===0?0:3)} onChange={(v) => { const n = Math.round(parseFloat(v)*1000); if (!isNaN(n) && n>0) { setSr(n); pub('tx/dvbs2/sr', n); } }} suffix="kS" />
                </div>
              </Field>
            )}
            {isDvbs2 && <>
              <Field label="Constellation">
                <Select value={modu} onChange={(v) => {
                  setModu(v); pub('tx/dvbs2/constel', v);
                  // Current FEC may not be valid for the new constellation (MODCOD table) — fall back to variable
                  if (fecMode !== 'variable' && !(fecByModu[v] || fecByModu.qpsk).includes(fec)) {
                    setFecMode('variable'); pub('tx/dvbs2/fecmode', 'variable');
                  }
                }} options={['qpsk', '8psk', '16apsk', '32apsk']} />
              </Field>
            </>}
            {(isDvbs2 || mode === 'dvbs') && (
              <div style={{ display: 'flex', gap: 18 }}>
                <Field label="FEC">
                  <Select value={fec} onChange={(v) => {
                    setFec(v); setFecMode('fixed');
                    pub('tx/dvbs2/fecmode', 'fixed'); pub('tx/dvbs2/fec', v);
                  }} options={mode === 'dvbs'
                    ? ['1/2', '2/3', '3/4', '5/6', '7/8']
                    : fecOpts} />
                </Field>
                {isDvbs2 && (
                  <Field label="Variable">
                    <Checkbox checked={fecMode === 'variable'} onChange={(v) => {
                      if (v) { setFecMode('variable'); pub('tx/dvbs2/fecmode', 'variable'); }
                      else { setFecMode('fixed'); pub('tx/dvbs2/fecmode', 'fixed'); pub('tx/dvbs2/fec', fec); }
                    }} label={fecMode === 'variable' ? 'On' : 'Off'} />
                  </Field>
                )}
              </div>
            )}
            {isDvbs2 && <>
              <div style={{ display: 'flex', gap: 18 }}>
                <Field label="Frame">
                  <Checkbox checked={frame === 'short'} onChange={(v) => { const nv = v ? 'short' : 'long'; setFrame(nv); pub('tx/dvbs2/frame', nv); }} label="Short frame" />
                </Field>
                <Field label="Pilots">
                  <Checkbox checked={pilots === '1'} onChange={(v) => { const nv = v ? '1' : '0'; setPilots(nv); pub('tx/dvbs2/pilots', nv); }} label={pilots === '1' ? 'On' : 'Off'} />
                </Field>
              </div>
              <Field label="FIR rolloff">
                <Select value={firFilter} onChange={(v) => { setFirFilter(v); pub('tx/dvbs2/firfilter', v); }} options={[{ v: '0', l: '0.20 (standard)' }, { v: '1', l: '0.15 (narrow)' }]} />
              </Field>
            </>}
          </div>
        </Card>

        <div className="span-5 tile-stack">
          {hasStream && (
            <Card title="TS source">
              <Field label="Input mode">
                <Select value={tsSource}
                  onChange={(v) => { setTsSource(v); pub('tx/dvbs2/tssourcemode', v); }}
                  options={[{ v: '0', l: 'UDP' }, { v: '1', l: 'File' }, { v: '2', l: 'Internal pattern' }]} />
              </Field>
              {tsSource === '0' && (
                <Field label="UDP address:port">
                  <TextInput value={tsAddr} invalid={!isValidUdpAddr(tsAddr)}
                    onChange={(v) => { setTsAddr(v); if (isValidUdpAddr(v)) pub('tx/dvbs2/tssourceaddress', v); }} />
                </Field>
              )}
              {dv['tx/dvbs2/ts/inputbitrate'] != null && (
                <div className="kv-grid mt">
                  <div className="kv"><span>Input bitrate</span><b className="mono">{Math.round(parseFloat(dv['tx/dvbs2/ts/inputbitrate']) / 1000)} Kb/s</b></div>
                </div>
              )}
            </Card>
          )}
          <Card title="QO-100 WB bandplan" sub="Click slot → set TX frequency, SR & RX IF">
            <Field label="LNB LO" hint="Local oscillator frequency (Hz)">
              <TextInput value={String(lnbLo)}
                onChange={(v) => { const n = parseFloat(v); if (!isNaN(n)) setLnbLo(n); }}
                suffix="Hz" />
            </Field>
            <QO100Plan
              currentUlHz={freqHz}
              onSelect={(ulHz, sr) => {
                const dlHz  = ulHz - QO100_DL2UL * 1e6;   // UL + 8089.5 MHz = DL
                const rxHz  = dlHz - lnbLo;               // DL − LNB LO
                setFreqHz(ulHz); setSr(sr);
                pub('tx/frequency', ulHz);
                pub('tx/dvbs2/sr', sr);
                pub('rx/frequency', rxHz);
              }} />
          </Card>
        </div>

        <Card title="Stream status" className="span-5">
          <div className="budget">
            <div className="budget-main"><span>TS bitrate</span><b className="mono">{tsBitrateStr}</b></div>
            <div className="budget-row" style={queueWarn ? { color: 'var(--c-coral)' } : {}}>
              <span>Buffer queue</span><b className="mono">{queue} BBframes{queueWarn ? ' ↑' : ''}</b>
            </div>
            {dv['tx/dvbs2/ts/fecvariable'] && (
              <div className="budget-row"><span>Current FEC</span><b className="mono">{dv['tx/dvbs2/ts/fecvariable']}</b></div>
            )}
            {dv['tx/dvbs2/ts/ccerror'] && (
              <div className="budget-row" style={{ color: 'var(--c-coral)' }}>
                <span>CC error PID</span><b className="mono">{dv['tx/dvbs2/ts/ccerror']}</b>
              </div>
            )}
            <div className="budget-row"><span>Firmware</span><b className="mono">{dv['system/version'] || '—'}</b></div>
          </div>
        </Card>

      </div>
    </div>
  );
}

// ---- DATV OBS sub-page -------------------------------------------------------
function DATVObs({ d, callsign }) {
  const dv   = d.datv || {};
  const call = callsign || 'F5OEO';

  const mode = dv['tx/stream/mode'] || '';
  const isDvbs2 = mode === 'dvbs2-ts' || mode === 'dvbs2-gse';
  const hasStream = isDvbs2 || mode === 'dvbs';
  const tsAddr  = dv['tx/dvbs2/tssourceaddress'] || '';

  const fecNum = (s) => { if (!s || s === 'auto') return 0.5; const [a, b] = s.split('/'); return parseFloat(a) / parseFloat(b); };
  const moduBits = { qpsk: 2, '8psk': 3, '16apsk': 4, '32apsk': 5 };
  const sr    = parseInt(dv['tx/dvbs2/sr']) || 250000;
  const modu  = dv['tx/dvbs2/constel'] || 'qpsk';
  const fec   = dv['tx/dvbs2/fecmode'] === 'variable' ? 'auto' : (dv['tx/dvbs2/fec'] || '2/3');
  const frame = dv['tx/dvbs2/frame'] || 'long';
  // See DATV()'s encapFactor above (DVB BlueBook A171-1, Table 11) — kept in
  // sync manually since this page has no shared module scope to import from.
  const encapFactor = mode === 'dvbs2-gse'
    ? (frame === 'short' ? 0.96 : 0.97)
    : (frame === 'short' ? 0.87 : 0.88);
  const netBitrateKbps = dv['tx/dvbs2/ts/bitrate']
    ? Math.round(parseFloat(dv['tx/dvbs2/ts/bitrate']) / 1000)
    : Math.round(sr * (moduBits[modu] || 2) * fecNum(fec) * encapFactor / 1000);
  const netBitrateReal = !!dv['tx/dvbs2/ts/bitrate'];
  // Stable estimate for the OBS push in variable (ACM) mode — see DATV()'s
  // matching estBitrateKbps above: only moves with sr/frame, never the live
  // fluctuating tx/dvbs2/ts/bitrate telemetry.
  const estBitrateKbps = Math.round(sr * (moduBits[modu] || 2) * fecNum('auto') * encapFactor / 1000);
  const fecModeVal = dv['tx/dvbs2/fecmode'] || 'fixed';
  const pilotsVal = dv['tx/dvbs2/pilots'];

  const [obsIp,   setObsIp]   = useS2(() => localStorage.getItem('datv_obs_ip')   || '');
  const [obsPass, setObsPass] = useS2(() => localStorage.getItem('datv_obs_pass') || '');

  // Status of last publish
  const [lastSent, setLastSent] = useS2(null);

  // In variable FEC (ACM) mode this uses estBitrateKbps instead of the live
  // achieved bitrate — see DATV()'s matching effect comment above. `pilotsVal`
  // is listed explicitly so a pilots toggle still notifies OBS even though it
  // isn't (yet) a factor in the estimate itself. Fixed mode keeps requiring
  // real ts/bitrate telemetry to have arrived before notifying, as before.
  useE2(() => {
    if (!obsIp || !hasStream) return;
    if (fecModeVal !== 'variable' && !dv['tx/dvbs2/ts/bitrate']) return;
    const bitrateToSend = fecModeVal === 'variable' ? estBitrateKbps : netBitrateKbps;
    const msg = { bitrate: bitrateToSend, host: obsIp, mode: 'record', format: 'mpegts' };
    if (obsPass) msg.password = obsPass;
    if (tsAddr)  msg.url = `udp://${tsAddr}?pkt_size=1316&bitrate=${bitrateToSend * 1000}`;
    d.publish('encoder/auto_bitrate', JSON.stringify(msg));
    setLastSent(new Date().toLocaleTimeString());
  }, [dv['tx/dvbs2/ts/bitrate'], hasStream, fecModeVal, estBitrateKbps, pilotsVal]);

  return (
    <div className="page">
      <div className="grid-12">
        <Card title="OBS encoder" sub={`Auto-configure OBS via MQTT · cmd/encoder/auto_bitrate · ${call}`} className="span-12">
          <div className="form-grid">
            <Field label="OBS IP" hint="Host running obs-websocket (port 4455)">
              <TextInput value={obsIp} onChange={(v) => { setObsIp(v); localStorage.setItem('datv_obs_ip', v); }} />
            </Field>
            <Field label="WS password" hint="OBS WebSocket password">
              <TextInput value={obsPass} onChange={(v) => { setObsPass(v); localStorage.setItem('datv_obs_pass', v); }} />
            </Field>
            <Field label="Net bitrate" hint={netBitrateReal ? 'From telemetry' : 'Estimated from SR / FEC / constellation'}>
              <span className="mono" style={{ lineHeight: '2' }}>{netBitrateKbps} kbps{netBitrateReal ? '' : ' (est.)'}</span>
            </Field>
            <Field label="Output URL" hint="Built from TS source address">
              <span className="mono" style={{ lineHeight: '2', fontSize: '0.82em', opacity: tsAddr ? 1 : 0.4 }}>
                {tsAddr ? `udp://${tsAddr}?pkt_size=1316&bitrate=${netBitrateKbps * 1000}` : '— no TS address set —'}
              </span>
            </Field>
          </div>
          {lastSent && (
            <div className="mqtt-status" style={{ marginTop: 8 }}>
              <Pill tone="ok" dot>Auto-sent</Pill>
              <span className="dim mono">{lastSent}</span>
            </div>
          )}
          {!hasStream && (
            <div className="mqtt-status" style={{ marginTop: 8 }}>
              <Pill tone="warn" dot>Not in a DVB-S / DVB-S2 stream mode</Pill>
            </div>
          )}
        </Card>
      </div>
    </div>
  );
}

// ---- Versions -------------------------------------------------------------
function Versions({ ver }) {
  const rows = [
    ["Tezuka", ver.tezuka, "Application firmware", "ok"],
    ["Linux kernel", ver.linux, "armv7l GNU/Linux · 2 cores", "ok"],
    ["U-Boot", ver.uboot, "Bootloader", "ok"],
    ["FPGA bitstream", ver.fpga, "AD9363 RF fabric", "ok"],
    ["Root FS", ver.rootfs, "Read-only squashfs", "ok"],
    ["libiio", ver.iio, "IIO library", "neutral"],
  ];

  const [checkState, setCheckState] = useS2('idle'); // idle | checking | ok | error
  const [latestTag, setLatestTag] = useS2(null);
  const [checkError, setCheckError] = useS2('');
  const [lastChecked, setLastChecked] = useS2(null);

  // ver.tezuka is "tezuka-$(git describe --tags)" (see post-build.sh /
  // S23udc) — strip the prefix so it lines up with GitHub's tag_name
  // (e.g. "v0.3.141592653"). A build made after the last tag will carry a
  // "-N-gHASH" suffix from git describe, so an exact-match check correctly
  // reports "update available" for that case too (rather than falsely
  // claiming up to date), it just can't tell "ahead of" from "behind".
  const currentTag = (ver.tezuka || '').replace(/^tezuka-/, '');
  const isUpToDate = latestTag != null && currentTag === latestTag;

  const checkForUpdates = async () => {
    setCheckState('checking');
    setCheckError('');
    try {
      const res = await fetch('https://api.github.com/repos/F5OEO/tezuka_fw/releases/latest');
      if (!res.ok) throw new Error(`GitHub API returned HTTP ${res.status}`);
      const data = await res.json();
      setLatestTag(data.tag_name || null);
      setLastChecked(new Date());
      setCheckState('ok');
    } catch (e) {
      setCheckError(e.message || 'Network error');
      setCheckState('error');
    }
  };

  return (
    <div className="page">
      <div className="grid-12">
        <Card title="Platform" className="span-5">
          <div className="platform">
            <div className="plat-badge"><Icon name="chip" size={26} /></div>
            <div>
              <h3>{ver.model}</h3>
              <span className="mono dim">{ver.serial}</span>
            </div>
          </div>
        </Card>

        <Card title="Firmware components" sub="Each part carries its own version" className="span-7" pad={false}>
          <table className="ver-table">
            <thead><tr><th>Component</th><th>Version</th><th>Notes</th><th></th></tr></thead>
            <tbody>
              {rows.map(([n, v, note, tone]) => (
                <tr key={n}>
                  <td className="vt-name">{n}</td>
                  <td className="mono vt-ver">{v}</td>
                  <td className="dim">{note}</td>
                  <td><Pill tone={tone} dot>{tone === "ok" ? "current" : "info"}</Pill></td>
                </tr>
              ))}
            </tbody>
          </table>
        </Card>

        <Card title="Update" sub="Check github.com/F5OEO/tezuka_fw for a newer release" className="span-12">
          <div className="update-row">
            <div className="up-status">
              {checkState === 'idle' && <Pill tone="neutral" dot>Not checked yet</Pill>}
              {checkState === 'checking' && <Pill tone="neutral" dot>Checking…</Pill>}
              {checkState === 'error' && <Pill tone="warn" dot>Check failed</Pill>}
              {checkState === 'ok' && <Pill tone={isUpToDate ? 'ok' : 'warn'} dot>{isUpToDate ? 'Up to date' : 'Update available'}</Pill>}
              <span className="dim">
                {checkState === 'error' && checkError}
                {checkState === 'ok' && !isUpToDate && `Latest ${latestTag} · running ${currentTag || '—'}`}
                {checkState === 'ok' && isUpToDate && `Running ${currentTag}`}
                {checkState === 'ok' && lastChecked && ` · checked ${lastChecked.toLocaleTimeString()}`}
              </span>
            </div>
            <div className="ab-btns">
              <button className="btn ghost" onClick={checkForUpdates} disabled={checkState === 'checking'}>
                <Icon name="refresh" size={15} />{checkState === 'checking' ? 'Checking…' : 'Check for updates'}
              </button>
              <a className="btn ghost" href="https://github.com/F5OEO/tezuka_fw/releases/latest" target="_blank" rel="noopener noreferrer">
                <Icon name="upload" size={15} />View releases
              </a>
            </div>
          </div>
        </Card>
      </div>
    </div>
  );
}

// ---- Network --------------------------------------------------------------
function Network({ d }) {
  const [tab, setTab] = useS2("usb");
  const net = d.net || {};
  const iface = tab === "usb" ? "usb0" : tab === "lan" ? "eth0" : null;
  const ip   = (iface && net[`${iface}/ip`])   || '—';
  const mask = (iface && net[`${iface}/mask`]) || '—';
  const mac  = (iface && net[`${iface}/mac`])  || '—';
  const gw   = net['gateway']  || '—';
  const dns  = net['dns']      || '—';
  const host = net['hostname'] || '—';

  // VPN (WireGuard) — vpnConf is a write-only local buffer: it is sent once
  // as base64 over cmd/vpn/config and cleared, and is never populated from
  // any state/ topic (the private key must never round-trip through MQTT).
  const [vpnOn, setVpnOn] = useS2(false);
  const [vpnConf, setVpnConf] = useS2('');
  useE2(() => { if (d.vpnEnabled != null) setVpnOn(d.vpnEnabled === 'on'); }, [d.vpnEnabled]);
  const vpnStatus = d.vpnStatus;

  return (
    <div className="page">
      <div className="grid-12">
        <Card title="Network interface" className="span-7">
          <div className="tabs">
            {[["lan", "LAN"], ["wifi", "Wi-Fi"], ["usb", "USB"]].map(([k, l]) => (
              <button key={k} className={tab === k ? "tab-on" : ""} onClick={() => setTab(k)}>{l}</button>
            ))}
          </div>
          <div className="form-grid mt">
            <Field label="IP address"><TextInput value={ip} onChange={() => {}} /></Field>
            <Field label="Subnet mask"><TextInput value={mask} onChange={() => {}} /></Field>
            <Field label="Gateway"><TextInput value={gw} onChange={() => {}} /></Field>
            <Field label="DNS"><TextInput value={dns} onChange={() => {}} /></Field>
            <Field label="MAC"><TextInput value={mac} onChange={() => {}} /></Field>
            <Field label="Hostname"><TextInput value={host} onChange={() => {}} /></Field>
          </div>
        </Card>

        <div className="span-5 tile-stack">
          <Card title="MQTT broker">
            <div className="form-grid">
              <Field label="Host"><TextInput value={ip !== '—' ? ip : '—'} onChange={() => {}} /></Field>
              <Field label="Port"><TextInput value="1883" onChange={() => {}} /></Field>
            </div>
            <Field label="Base topic"><TextInput value="state/#" onChange={() => {}} /></Field>
            <div className="mqtt-status"><Pill tone={d.mqtt ? "ok" : "warn"} dot>{d.mqtt ? "Connected" : "Offline"}</Pill><span className="dim mono">{d.mqttHost || '—'}</span></div>
          </Card>
        </div>

        <Card title="System &amp; throughput" sub="Load &amp; temperature (left) · data rate (right)" className="span-12"
          right={<div className="legend"><span><i style={{ background: "var(--accent)" }} />CPU %</span><span><i style={{ background: "var(--c-blue)" }} />Mem %</span><span><i style={{ background: "var(--ok)" }} />SoC °C</span><span><i style={{ background: "var(--c-coral)" }} />FPGA °C</span><span><i style={{ background: "var(--c-purple)" }} />RX B/s</span><span><i style={{ background: "var(--c-pink)" }} />TX B/s</span></div>}>
          <StreamChart maxY={100} rightMax={5000000} unit="" grid={5} height={260} fmt={(v) => v.toFixed(0)}
            series={[
              { data: d.cpuH, color: "var(--accent)", label: "CPU", unit: "%" },
              { data: d.memH, color: "var(--c-blue)", label: "Memory", unit: "%" },
              { data: d.tempH, color: "var(--ok)", label: "SoC temp", unit: "°C" },
              { data: d.fpgaH, color: "var(--c-coral)", label: "FPGA temp", unit: "°C" },
              { data: d.rxH, color: "var(--c-purple)", label: "RX rate", unit: " B/s", axis: "right" },
              { data: d.txH, color: "var(--c-pink)", label: "TX rate", unit: " B/s", axis: "right" },
            ]} />
        </Card>

        <Card title="VPN (WireGuard)" sub="Paste a wg-quick config to connect" className="span-12">
          <Field label="Enabled">
            <Toggle on={vpnOn} onChange={(on) => { setVpnOn(on); d.publish('vpn/enabled', on ? 'on' : 'off'); }} />
          </Field>
          <Field label="Config (wg-quick .conf)" hint="Sent once when you click Save & apply — never redisplayed afterward">
            <TextArea rows={10} value={vpnConf} onChange={setVpnConf}
              placeholder={"[Interface]\nPrivateKey = ...\nAddress = ...\n\n[Peer]\nPublicKey = ...\nEndpoint = ...\nAllowedIPs = ..."} />
            <button className="btn primary mt" disabled={!vpnConf.trim()}
              onClick={() => { d.publish('vpn/config', btoa(unescape(encodeURIComponent(vpnConf)))); setVpnConf(''); }}>
              Save &amp; apply
            </button>
          </Field>
          <Field label="Status">
            <Pill tone={vpnStatus?.up ? "ok" : "warn"} dot>{vpnStatus?.up ? "Connected" : "Disconnected"}</Pill>
            {vpnStatus && (
              <span className="dim mono">
                {' '}handshake {vpnStatus.latest_handshake ? new Date(vpnStatus.latest_handshake * 1000).toLocaleTimeString() : "never"}
                {' · rx '}{vpnStatus.rx_bytes ?? 0}{' · tx '}{vpnStatus.tx_bytes ?? 0}
                {vpnStatus.pubkey && <>{' · pubkey '}{vpnStatus.pubkey}</>}
              </span>
            )}
          </Field>
        </Card>
      </div>
    </div>
  );
}

// ---- Transverter ----------------------------------------------------------
function Transverter({ d }) {
  const active = d.loopback === 2;

  return (
    <div className="page">
      <div className="grid-12">
        <Card title="Transverter mode" sub="IIO loopback · routes ADC output directly to DAC" className="span-12">
          <Field label="Loopback" hint="Mode 2: ADC → DAC internal routing for frequency conversion">
            <Toggle on={active} onChange={(on) => d.publish('rx/loopback', on ? '2' : '0')} labels={["Off", "Active"]} />
          </Field>
        </Card>

        <Card title="RX path" sub="Down-converter · receive" className={`span-6 ${active ? "" : "ftuner-disabled"}`}>
          <Field label="RX frequency" hint="47 – 6000 MHz · scroll or click a digit to tune">
            {d.rxFreq != null && <FreqTuner value={Math.round(d.rxFreq / 1e3)} digits={7} min={47000} max={6000000} unit="MHz"
              sub={(v) => (v * 1e3).toFixed(0) + " Hz"} onChange={(v) => d.publish('rx/frequency', v * 1e3)} />}
          </Field>
          <Field label="RX bandwidth" hint="200 – 56 000 kHz">
            {d.rxBandwidth != null && <FreqTuner value={Math.round(d.rxBandwidth / 1e3)} digits={6} min={200} max={56000} unit="kHz"
              onChange={(v) => d.publish('rx/bandwidth', v * 1e3)} />}
          </Field>
          <Field label="RX input power" hint="0 to 73 dB">
            {d.rxGain != null && <Slider value={d.rxGain} min={0} max={73} step={1} unit=" dB"
              fmt={(v) => v.toFixed(0) + " dB"} onChange={(v) => d.publish('rx/gain', v)} />}
          </Field>
        </Card>

        <Card title="TX path" sub="Up-converter · transmit" className={`span-6 ${active ? "" : "ftuner-disabled"}`}>
          <Field label="TX frequency" hint="47 – 6000 MHz · scroll or click a digit to tune">
            {d.txFreq != null && <FreqTuner value={Math.round(d.txFreq / 1e3)} digits={7} min={47000} max={6000000} unit="MHz"
              sub={(v) => (v * 1e3).toFixed(0) + " Hz"} onChange={(v) => d.publish('tx/frequency', v * 1e3)} />}
          </Field>
          <Field label="TX bandwidth" hint="200 – 56 000 kHz">
            {d.txBandwidth != null && <FreqTuner value={Math.round(d.txBandwidth / 1e3)} digits={6} min={200} max={56000} unit="kHz"
              onChange={(v) => d.publish('tx/bandwidth', v * 1e3)} />}
          </Field>
          <Field label="TX output power" hint="−89.75 to 0 dB">
            {d.txGain != null && <Slider value={d.txGain} min={-89.75} max={0} step={0.25} unit=" dB"
              fmt={(v) => (v >= 0 ? "+" : "") + v.toFixed(2)} onChange={(v) => d.publish('tx/gain', v)} />}
          </Field>
        </Card>
      </div>
    </div>
  );
}

// ---- IQ Tape — IndexedDB helpers for persisting the folder handle ----------
// FileSystemDirectoryHandle is structured-cloneable → IDB, not localStorage.
const _idbOpen = () => new Promise((res, rej) => {
  const req = indexedDB.open('tezuka', 1);
  req.onupgradeneeded = e => e.target.result.createObjectStore('handles');
  req.onsuccess = e => res(e.target.result);
  req.onerror   = e => rej(e.target.error);
});
const idbPut = async (key, val) => {
  const db = await _idbOpen();
  return new Promise((res, rej) => {
    const tx = db.transaction('handles', 'readwrite');
    tx.objectStore('handles').put(val, key);
    tx.oncomplete = res; tx.onerror = e => rej(e.target.error);
  });
};
const idbGet = async (key) => {
  const db = await _idbOpen();
  return new Promise((res, rej) => {
    const tx = db.transaction('handles', 'readonly');
    const req = tx.objectStore('handles').get(key);
    req.onsuccess = e => res(e.target.result ?? null);
    req.onerror   = e => rej(e.target.error);
  });
};

// ---- IQ Tape --------------------------------------------------------------
const IQ_DEFAULT_FILES = [
  "capture_2026-06-05_143012.iq",
  "qo100_beacon_10489.iq",
  "fm_bcast_98M3.iq",
  "adsb_1090_test.iq",
];
const IQ_DEFAULT_META = {
  "capture_2026-06-05_143012.iq": "2.40 MS/s · CF32 · 184 MB · 19.2 s",
  "qo100_beacon_10489.iq":        "1.00 MS/s · CF32 · 76 MB · 19.0 s",
  "fm_bcast_98M3.iq":             "2.40 MS/s · CS16 · 92 MB · 9.6 s",
  "adsb_1090_test.iq":            "2.00 MS/s · CS8 · 40 MB · 10.0 s",
};

// Recording session singleton — survives component unmount / route changes
if (!window._iqRec) window._iqRec = {
  active: false, ws: null, writable: null, chunks: null,
  reconnTimer: null, bitrateTimer: null,
  bytesTotal: 0, bytesMark: 0, timeMark: 0,
  filename: null, format: 'cs16',
  folderHandle: null, folderFiles: null, selectedFile: IQ_DEFAULT_FILES[0],
  fileMap: {},   // non-secure context: filename → File object
  playActive: false, playWs: null, playBytes: 0, playTotal: 0, playLoop: false,
  playBytesMark: 0, playTimeMark: 0, playBitrateTimer: null,
  // Mutable callbacks — attached by whichever IQTape instance is mounted
  onBitrate: null, onConnected: null, onTotal: null,
  onPlayConnected: null, onPlayProgress: null, onPlayBitrate: null,
};

function IQTape({ d }) {
  const R = window._iqRec;
  const isSecure = window.isSecureContext;
  const fileInputRef = React.useRef(null);

  const [sr, setSr] = useS2(null);
  const [rxFreq, setRxFreq] = useS2(null);
  const [txFreq, setTxFreq] = useS2(null);
  useE2(() => { if (d.rxSampling != null) setSr(d.rxSampling); }, [d.rxSampling]);
  useE2(() => { if (d.rxFreq    != null) setRxFreq(d.rxFreq); }, [d.rxFreq]);
  useE2(() => { if (d.txFreq    != null) setTxFreq(d.txFreq); }, [d.txFreq]);

  const [folderHandle, setFolderHandle] = useS2(R.folderHandle);
  const [folderFiles, setFolderFiles]   = useS2(R.folderFiles);
  const [file, setFile]       = useS2(R.selectedFile);
  const [playing,      setPlaying]      = useS2(R.playActive);
  const [playConn,     setPlayConn]     = useS2(R.playWs != null && R.playWs.readyState === WebSocket.OPEN);
  const [playBytes,    setPlayBytes]    = useS2(R.playBytes);
  const [playTotal,    setPlayTotal]    = useS2(R.playTotal);
  const [loop,         setLoop]         = useS2(R.playLoop);
  const [playBitrate,  setPlayBitrate]  = useS2(0);
  // Recording UI state — initialised from singleton so returning to the page restores status
  const [rec,         setRec]         = useS2(R.active);
  const [format,      setFormat]      = useS2(R.format);
  const [recFilename, setRecFilename] = useS2(R.filename);
  const [bitrate,     setBitrate]     = useS2(0);
  const [totalBytes,  setTotalBytes]  = useS2(R.bytesTotal);
  const [wsConnected, setWsConnected] = useS2(R.ws != null && R.ws.readyState === WebSocket.OPEN);

  const [pendingHandle, setPendingHandle] = useS2(null); // saved handle awaiting permission gesture

  const [iqtapeOn, setIqtapeOn] = useS2(d.iqtape !== 'off');
  useE2(() => { if (d.iqtape != null) setIqtapeOn(d.iqtape === 'on'); }, [d.iqtape]);

  const folderHandleRef = React.useRef(folderHandle);
  useE2(() => { folderHandleRef.current = folderHandle; R.folderHandle = folderHandle; }, [folderHandle]);
  useE2(() => { R.folderFiles = folderFiles; }, [folderFiles]);
  useE2(() => { R.selectedFile = file; }, [file]);

  // Restore folder handle from IndexedDB on first mount (no in-memory handle yet)
  useE2(() => {
    if (!isSecure || R.folderHandle) return;
    idbGet('iqFolder').then(async handle => {
      if (!handle) return;
      const perm = await handle.queryPermission({ mode: 'readwrite' });
      if (perm === 'granted') {
        R.folderHandle = handle;
        setFolderHandle(handle);
        refreshFolder(handle);
      } else if (perm === 'prompt') {
        setPendingHandle(handle); // show Restore button — needs user gesture
      }
    }).catch(() => {});
  }, []);

  // Attach setState callbacks on mount, detach on unmount (recording/playback keeps running)
  useE2(() => {
    R.onBitrate      = setBitrate;
    R.onConnected    = setWsConnected;
    R.onTotal        = setTotalBytes;
    R.onPlayConnected = setPlayConn;
    R.onPlayProgress  = (sent, total) => { setPlayBytes(sent); setPlayTotal(total); };
    R.onPlayBitrate   = setPlayBitrate;
    if (R.active) {
      setRec(true);
      setRecFilename(R.filename);
      setTotalBytes(R.bytesTotal);
      setWsConnected(R.ws != null && R.ws.readyState === WebSocket.OPEN);
    }
    if (R.playActive) {
      setPlaying(true);
      setPlayBytes(R.playBytes);
      setPlayTotal(R.playTotal);
      setPlayConn(R.playWs != null && R.playWs.readyState === WebSocket.OPEN);
    }
    return () => {
      R.onBitrate = null; R.onConnected = null; R.onTotal = null;
      R.onPlayConnected = null; R.onPlayProgress = null; R.onPlayBitrate = null;
    };
  }, []);

  const mhz = (v) => (v / 1e6).toFixed(3) + " MHz";
  const fmtBitrate = (bps) => {
    if (bps >= 1e6) return (bps / 1e6).toFixed(2) + ' MB/s';
    if (bps >= 1e3) return (bps / 1e3).toFixed(1) + ' kB/s';
    return bps + ' B/s';
  };

  const makeFilename = () => {
    const now = new Date();
    const p = (n, l = 2) => String(n).padStart(l, '0');
    const date = `${now.getFullYear()}${p(now.getMonth() + 1)}${p(now.getDate())}`;
    const time = `${p(now.getHours())}${p(now.getMinutes())}${p(now.getSeconds())}`;
    const freq = rxFreq != null ? Math.round(rxFreq) : 0;
    const rate = sr    != null ? Math.round(sr)      : 0;
    return `${date}_${time}_${freq}_${rate}.${R.format}`;
  };

  const connectWs = () => {
    if (!R.active) return;
    const host  = window._tezukaDevHost || window.location.hostname;
    // iio_ws_proxy runs a plain listener on 8765 and (when TLS cert/key are
    // present on the device) a wss:// listener on 8766 — mirrors Mosquitto's
    // 9001/9002 ws/wss split. Browsers block ws:// from an https:// page as
    // mixed content, so this must switch port along with the scheme.
    const useSSL = window.location.protocol === 'https:';
    const proto  = useSSL ? 'wss:' : 'ws:';
    const wsPort = useSSL ? 8766 : 8765;
    const ws = new WebSocket(`${proto}//${host}:${wsPort}`, 'iio-rx');
    ws.binaryType = 'arraybuffer';
    R.ws = ws;
    ws.onopen  = () => { if (R.onConnected) R.onConnected(true); };
    ws.onerror = () => {};
    ws.onmessage = (evt) => {
      if (!(evt.data instanceof ArrayBuffer)) return;
      R.bytesTotal += evt.data.byteLength;
      if (R.writable) R.writable.write(evt.data).catch(() => {});
      else if (R.chunks) R.chunks.push(evt.data);
    };
    ws.onclose = () => {
      if (R.onConnected) R.onConnected(false);
      if (R.onBitrate)   R.onBitrate(0);
      if (R.active) R.reconnTimer = setTimeout(connectWs, 2000);
    };
  };

  const stopRec = () => {
    R.active = false;
    clearTimeout(R.reconnTimer);
    clearInterval(R.bitrateTimer);
    R.reconnTimer = null; R.bitrateTimer = null;
    const ws = R.ws;
    if (ws) { ws.onopen = ws.onclose = ws.onerror = ws.onmessage = null; try { ws.close(); } catch (_) {} R.ws = null; }
    const w = R.writable;
    if (w) {
      R.writable = null;
      w.close().then(() => refreshFolder(folderHandleRef.current)).catch(() => {});
    } else if (R.chunks) {
      const chunks = R.chunks; R.chunks = null;
      const blob = new Blob(chunks);
      const url = URL.createObjectURL(blob);
      const a = document.createElement('a');
      a.href = url; a.download = R.filename || 'capture.iq';
      a.click();
      setTimeout(() => URL.revokeObjectURL(url), 30000);
    }
    R.filename = null;
    setRec(false); setRecFilename(null); setBitrate(0); setTotalBytes(0); setWsConnected(false);
  };

  const toggleRec = async () => {
    if (!R.active) {
      const fn = makeFilename();
      R.filename = fn; R.format = format;
      if (folderHandleRef.current) {
        try {
          const fh = await folderHandleRef.current.getFileHandle(fn, { create: true });
          R.writable = await fh.createWritable();
        } catch (e) { console.error('Could not create file:', e); }
      } else if (!isSecure) {
        R.chunks = [];
      }
      R.bytesTotal = 0; R.bytesMark = 0; R.timeMark = performance.now();
      R.active = true;
      setRec(true); setRecFilename(fn);
      connectWs();
      R.bitrateTimer = setInterval(() => {
        const now = performance.now();
        const dt  = now - R.timeMark;
        const db  = R.bytesTotal - R.bytesMark;
        R.bytesMark = R.bytesTotal; R.timeMark = now;
        if (R.onBitrate) R.onBitrate(dt > 0 ? db / (dt / 1000) : 0);
        if (R.onTotal)   R.onTotal(R.bytesTotal);
      }, 500);
    } else {
      stopRec();
    }
  };

  const stopPlay = () => {
    R.playActive = false;
    clearInterval(R.playBitrateTimer); R.playBitrateTimer = null;
    const ws = R.playWs;
    if (ws) { ws.onopen = ws.onclose = ws.onerror = ws.onmessage = null; try { ws.close(); } catch (_) {} R.playWs = null; }
    R.playBytes = 0; R.playTotal = 0; R.playBytesMark = 0;
    setPlaying(false); setPlayConn(false); setPlayBytes(0); setPlayTotal(0); setPlayBitrate(0);
  };

  const startPlay = async () => {
    if ((!folderHandleRef.current && !R.fileMap?.[file]) || !file) return;
    R.playActive = true; R.playBytes = 0; R.playTotal = 0;
    setPlaying(true); setPlayConn(false); setPlayBytes(0); setPlayTotal(0); setPlayBitrate(0);

    // Get file metadata only — no bulk read, so startup is instant regardless of file size.
    let fileObj;
    try {
      if (folderHandleRef.current) {
        const fh = await folderHandleRef.current.getFileHandle(file);
        fileObj = await fh.getFile();
      } else {
        fileObj = R.fileMap[file];
        if (!fileObj) throw new Error('File not in loaded set');
      }
      R.playTotal = fileObj.size; setPlayTotal(fileObj.size);
    } catch (e) {
      console.error('Cannot open file for playback:', e);
      stopPlay(); return;
    }
    if (!R.playActive) return;

    const host  = window._tezukaDevHost || window.location.hostname;
    // iio_ws_proxy runs a plain listener on 8765 and (when TLS cert/key are
    // present on the device) a wss:// listener on 8766 — mirrors Mosquitto's
    // 9001/9002 ws/wss split. Browsers block ws:// from an https:// page as
    // mixed content, so this must switch port along with the scheme.
    const useSSL = window.location.protocol === 'https:';
    const proto  = useSSL ? 'wss:' : 'ws:';
    const wsPort = useSSL ? 8766 : 8765;
    const ws = new WebSocket(`${proto}//${host}:${wsPort}`, 'iio-tx');
    ws.binaryType = 'arraybuffer';
    R.playWs = ws;

    ws.onerror = () => {};
    ws.onopen = () => {
      if (R.onPlayConnected) R.onPlayConnected(true);
      R.playBytesMark = 0; R.playTimeMark = performance.now();
      R.playBitrateTimer = setInterval(() => {
        const now = performance.now();
        const dt  = now - R.playTimeMark;
        const db  = R.playBytes - R.playBytesMark;
        R.playBytesMark = R.playBytes; R.playTimeMark = now;
        if (R.onPlayBitrate) R.onPlayBitrate(dt > 0 ? db / (dt / 1000) : 0);
      }, 500);

      // Read the file in 1 MB disk chunks, send to WS in 64 KB frames.
      // Streaming avoids loading the entire file into RAM and eliminates the
      // startup delay that a blocking arrayBuffer() causes for large files.
      const DISK_CHUNK  = 1 << 20;   // 1 MB per disk read (one await per MB)
      const WS_FRAME    = 65536;     // 64 KB WS frames
      const MAX_AHEAD   = 1 << 20;   // ≤ 1 MB queued: matches server ring depth
      let fileOffset = 0;
      let diskBuf    = null;   // current 1 MB disk chunk (ArrayBuffer)
      let diskPos    = 0;      // byte offset within diskBuf

      const pump = async () => {
        while (R.playActive && ws.readyState === WebSocket.OPEN) {
          // Backpressure: wait until WS send buffer has room
          if (ws.bufferedAmount >= MAX_AHEAD) {
            await new Promise(r => setTimeout(r, 5));
            continue;
          }

          // Refill disk buffer when exhausted
          if (!diskBuf || diskPos >= diskBuf.byteLength) {
            if (fileOffset >= fileObj.size) {
              if (R.playLoop) {
                fileOffset = 0; diskBuf = null; diskPos = 0;
                R.playBytes = 0;
                if (R.onPlayProgress) R.onPlayProgress(0, fileObj.size);
                continue;
              } else {
                stopPlay(); return;
              }
            }
            const readLen = Math.min(DISK_CHUNK, fileObj.size - fileOffset);
            diskBuf  = await fileObj.slice(fileOffset, fileOffset + readLen).arrayBuffer();
            if (!R.playActive || ws.readyState !== WebSocket.OPEN) return;
            fileOffset += readLen;
            diskPos     = 0;
          }

          // Send one WS frame from the in-memory disk chunk (no extra copy)
          const sendLen = Math.min(WS_FRAME, diskBuf.byteLength - diskPos);
          ws.send(new Uint8Array(diskBuf, diskPos, sendLen));
          diskPos    += sendLen;
          R.playBytes = fileOffset - (diskBuf.byteLength - diskPos);
          if (R.onPlayProgress) R.onPlayProgress(R.playBytes, fileObj.size);
        }
      };
      pump().catch(console.error);
    };
    ws.onclose = () => {
      R.playWs = null;
      if (R.onPlayConnected) R.onPlayConnected(false);
      if (R.playActive) stopPlay();
    };
  };

  const togglePlay = () => { if (!R.playActive) startPlay(); else stopPlay(); };

  const files = folderFiles ?? IQ_DEFAULT_FILES;
  const meta  = folderFiles ? {} : IQ_DEFAULT_META;

  const refreshFolder = async (handle) => {
    if (!handle) return;
    const found = [];
    for await (const [name, entry] of handle.entries()) {
      if (entry.kind === 'file' && /\.(iq|bin|cf32|cs16|cs8|raw)$/i.test(name)) found.push(name);
    }
    found.sort();
    R.folderFiles = found.length ? found : [];
    setFolderFiles(R.folderFiles);
    if (found.length && !R.selectedFile) { R.selectedFile = found[0]; setFile(found[0]); }
  };

  const onFileInput = (e) => {
    const selected = Array.from(e.target.files).filter(f => /\.(iq|bin|cf32|cs16|cs8|raw)$/i.test(f.name));
    if (!selected.length) return;
    R.fileMap = Object.fromEntries(selected.map(f => [f.name, f]));
    const names = selected.map(f => f.name).sort();
    R.folderFiles = names; setFolderFiles(names);
    if (names.length) { R.selectedFile = names[0]; setFile(names[0]); }
    e.target.value = '';
  };

  const pickFolder = async () => {
    if (!isSecure || !window.showDirectoryPicker) {
      fileInputRef.current?.click();
      return;
    }
    try {
      const handle = await window.showDirectoryPicker({ mode: 'readwrite' });
      R.folderHandle = handle;
      setFolderHandle(handle);
      setPendingHandle(null);
      await refreshFolder(handle);
      if (R.folderFiles?.length) { R.selectedFile = R.folderFiles[0]; setFile(R.folderFiles[0]); }
      idbPut('iqFolder', handle).catch(() => {});
    } catch (_) { /* user cancelled */ }
  };

  const restoreFolder = async () => {
    if (!pendingHandle) return;
    const perm = await pendingHandle.requestPermission({ mode: 'readwrite' });
    if (perm === 'granted') {
      R.folderHandle = pendingHandle;
      setFolderHandle(pendingHandle);
      setPendingHandle(null);
      refreshFolder(pendingHandle);
    }
  };

  const clearFolder = () => {
    R.folderHandle = null; R.folderFiles = null; R.selectedFile = IQ_DEFAULT_FILES[0];
    R.fileMap = {};
    setFolderHandle(null); setFolderFiles(null); setFile(IQ_DEFAULT_FILES[0]);
    setPendingHandle(null);
    if (isSecure) idbPut('iqFolder', null).catch(() => {});
  };

  return (
    <>
    <input ref={fileInputRef} type="file" multiple accept=".iq,.bin,.cf32,.cs16,.cs8,.raw" style={{ display: 'none' }} onChange={onFileInput} />
    <div className="page">
      <div className="grid-12">
        <Card title="Local folder" sub="Default location for recordings and playback files" className="span-12">
          <Field label="IQ Tape" hint="Enable or disable the iio_ws_proxy streaming service on the device">
            <div style={{ display: 'flex', alignItems: 'center', gap: 10 }}>
              <button
                className={`btn ${iqtapeOn ? 'primary' : 'ghost'}`}
                onClick={() => {
                  const next = !iqtapeOn;
                  if (!next && (rec || R.playActive)) {
                    const what = rec && R.playActive ? 'Recording and playback' : rec ? 'Recording' : 'Playback';
                    if (!window.confirm(`${what} in progress. Confirm to stop?`)) return;
                    if (rec) stopRec();
                    if (R.playActive) stopPlay();
                  }
                  setIqtapeOn(next);
                  d.publish('system/iqtape', next ? 'on' : 'off');
                }}
              >
                <Icon name={iqtapeOn ? 'check' : 'close'} size={15} />
                {iqtapeOn ? 'On' : 'Off'}
              </button>
            </div>
          </Field>
          <Field label="Folder" hint={folderHandle ? "Files written here by default · click Choose to switch" : "Choose a folder to list its .iq files and save recordings there"}>
            <div style={{ display: 'flex', alignItems: 'center', gap: 10 }}>
              <span className="mono" style={{ flex: 1, opacity: (folderHandle || (!isSecure && folderFiles != null)) ? 1 : 0.4, overflow: 'hidden', textOverflow: 'ellipsis', whiteSpace: 'nowrap' }}>
                {folderHandle ? folderHandle.name : (!isSecure && folderFiles != null ? `${folderFiles.length} file(s) loaded` : pendingHandle ? pendingHandle.name : 'No files selected')}
              </span>
              {folderFiles != null && (
                <span className="pill pill-neutral">{folderFiles.length} file{folderFiles.length !== 1 ? 's' : ''}</span>
              )}
              {isSecure && !folderHandle && pendingHandle && (
                <button className="btn primary" onClick={restoreFolder}>
                  <Icon name="upload" size={15} />Restore…
                </button>
              )}
              <button className="btn ghost" onClick={pickFolder}>
                <Icon name="upload" size={15} />{isSecure ? 'Choose…' : 'Load files…'}
              </button>
              {(folderHandle || pendingHandle || (!isSecure && folderFiles != null)) && (
                <button className="btn ghost" onClick={clearFolder}>
                  <Icon name="close" size={15} />Clear
                </button>
              )}
            </div>
          </Field>
        </Card>

        <div className="span-12 grid-12" style={!iqtapeOn ? { opacity: 0.4, pointerEvents: 'none' } : undefined}>
        <Card title="Capture" sub="Record baseband I/Q to file" className="span-6">
          <Field label="Sample rate">
            {sr != null && <FreqTuner value={sr} digits={9} min={520833} max={61440000} unit="S/s" sub={(v) => (v / 1e6).toFixed(3) + " MS/s"} onChange={(v) => { setSr(v); d.publish('rx/sampling', v); d.publish('tx/sampling', v); }} />}
          </Field>
          <Field label="RX frequency" hint="47 MHz – 6 GHz">
            {rxFreq != null && <FreqTuner value={rxFreq} digits={12} min={47e6} max={6e9} unit="Hz" sub={mhz} onChange={(v) => { setRxFreq(v); d.publish('rx/frequency', v); }} />}
          </Field>
          <Field label="TX frequency" hint="47 MHz – 6 GHz">
            {txFreq != null && <FreqTuner value={txFreq} digits={12} min={47e6} max={6e9} unit="Hz" sub={mhz} onChange={(v) => { setTxFreq(v); d.publish('tx/frequency', v); }} />}
          </Field>
          <Field label="Format" hint="Sample type written to file">
            <Select value={format} onChange={setFormat} options={["cs8", "cs16"]} disabled={rec} />
          </Field>
          <Field label="Filename" hint={rec ? "Currently recording" : (!isSecure ? "File downloads automatically on stop" : "Generated at record start")}>
            <span className="mono" style={{ fontSize: '0.82em', wordBreak: 'break-all', opacity: rec ? 1 : 0.55 }}>
              {rec ? recFilename : makeFilename()}
            </span>
          </Field>
          {folderHandle && (
            <div className="iq-meta mono" style={{ marginBottom: 8 }}>
              <Icon name="save" size={13} /> Saves to: <b>{folderHandle.name}/</b>
            </div>
          )}
          <button className={`btn block iq-rec ${rec ? "on" : ""}`} onClick={toggleRec}>
            <span className="iq-dot" />{rec ? "Stop recording" : "Record"}
          </button>
          {rec && (
            <div className="iq-meta mono" style={{ marginTop: 8, display: 'flex', alignItems: 'center', gap: 8 }}>
              <span className="iq-dot" style={{ background: wsConnected ? 'var(--c-red)' : 'var(--c-yellow, #f5b301)', flexShrink: 0 }} />
              {wsConnected
                ? <><span>{fmtBitrate(bitrate)}</span><span style={{ opacity: 0.55 }}>·</span><span>{fmtBytes(totalBytes)}</span></>
                : <span>Connecting…</span>}
            </div>
          )}
        </Card>

        <Card title="Playback" sub="Replay a stored I/Q capture" className="span-6">
          <Field label="File selection" hint={folderHandle ? `Files in ${folderHandle.name}/` : "Demo files"}>
            {files.length > 0
              ? <Select value={file} onChange={setFile} options={files} />
              : <span style={{ opacity: 0.45 }}>No .iq files found in folder</span>}
          </Field>
          {meta[file] && <div className="iq-meta mono">{meta[file]}</div>}
          <div className="btn-col">
            <div style={{ display: 'flex', gap: 8 }}>
              <button className="btn primary" style={{ flex: 1 }} disabled={files.length === 0 || (!folderHandle && folderFiles == null)} onClick={togglePlay}>
                <Icon name={playing ? "check" : "play"} size={15} />
                {playing ? (playConn ? "Stop playback" : "Stop") : "Play file"}
              </button>
              <button className={`btn ${loop ? "primary" : "ghost"}`} title="Loop" onClick={() => { R.playLoop = !R.playLoop; setLoop(R.playLoop); }}>
                <Icon name="repeat" size={15} />
              </button>
            </div>
            <button className="btn ghost block" onClick={pickFolder}>
              <Icon name="upload" size={15} />{isSecure ? (folderHandle ? "Refresh folder…" : "Load capture…") : "Load files…"}
            </button>
          </div>
          {playing && (
            <>
              <div className="iq-meta mono" style={{ marginTop: 8, display: 'flex', alignItems: 'center', gap: 8 }}>
                <span className="iq-dot" style={{ background: playConn ? 'var(--accent)' : 'var(--c-yellow, #f5b301)', flexShrink: 0 }} />
                {playConn
                  ? <><span>{fmtBitrate(playBitrate)}</span><span style={{ opacity: 0.55 }}>·</span><span>{fmtBytes(playBytes)} / {fmtBytes(playTotal)}</span></>
                  : <span>{playTotal > 0 ? `Connecting… (${fmtBytes(playTotal)})` : 'Reading file…'}</span>}
              </div>
              {playTotal > 0 && (() => {
                const pct = Math.min(100, playBytes / playTotal * 100);
                return (
                  <div className="hgauge" style={{ marginTop: 6 }}>
                    <div className="hgauge-track">
                      <div className="hgauge-fill" style={{ width: pct.toFixed(1) + '%', background: 'var(--accent)' }} />
                    </div>
                    <span className="hgauge-val">{pct.toFixed(0)}%</span>
                  </div>
                );
              })()}
            </>
          )}
        </Card>
        </div>
      </div>
    </div>
    </>
  );
}

// ---- Signal generator singleton ------------------------------------------
if (!window._sigGen) window._sigGen = {
  active: false, ws: null, iqBuf: null, reconnTimer: null, onConnected: null,
};

const SG_N = 262144; // 256 K samples — matches iio_ws_proxy's default TX IIO buffer (DEF_BUF_SAMPLES), so one loop = one push

function _sgBuild(type, fs, amp, p) {
  const A = Math.round(amp / 100 * 32767);
  // Every type — including Sweep — uses exactly one SG_N block. The TX IIO
  // buffer is cyclic (see sendBuf): only the *first* iio_buffer_push() on a
  // cyclic buffer is guaranteed to start the DMA loop, so the buffer must
  // never span more than one on-target push (a multi-block sweep would only
  // ever transmit its first block, e.g. fStart up to the sweep's midpoint).
  // Sweep duration is therefore fixed at one block's worth of time (N / fs
  // seconds) and isn't independently configurable.
  const N = SG_N;
  const iq = new Int16Array(N * 2);
  // Snap a tone to the nearest frequency that completes a whole number of
  // cycles over the N-sample buffer, so the loop point has zero phase
  // discontinuity (bin resolution = fs/N, e.g. ~7.6 Hz at fs=2 MS/s).
  const cyc = (freqHz) => 2 * Math.PI * Math.round(freqHz * N / fs) / N;
  if (type === 'CW') {
    const w = cyc(p.fOffset);
    for (let n = 0; n < N; n++) {
      iq[n*2]   = Math.round(A * Math.cos(w * n));
      iq[n*2+1] = Math.round(A * Math.sin(w * n));
    }
  } else if (type === 'TwoTone') {
    const w1 = cyc(p.fOffset + p.spacing / 2);
    const w2 = cyc(p.fOffset - p.spacing / 2);
    const A2 = Math.round(A / 2);
    for (let n = 0; n < N; n++) {
      iq[n*2]   = Math.round(A2 * (Math.cos(w1*n) + Math.cos(w2*n)));
      iq[n*2+1] = Math.round(A2 * (Math.sin(w1*n) + Math.sin(w2*n)));
    }
  } else if (type === 'AM') {
    const w0 = cyc(p.fOffset);
    const wm = cyc(p.fMod);
    const m  = p.modDepth / 100;
    for (let n = 0; n < N; n++) {
      const env = (1 + m * Math.cos(wm * n)) / (1 + m);
      iq[n*2]   = Math.round(A * env * Math.cos(w0 * n));
      iq[n*2+1] = Math.round(A * env * Math.sin(w0 * n));
    }
  } else if (type === 'FM') {
    const w0  = cyc(p.fOffset);
    const wm  = cyc(p.fMod);
    const wd  = 2 * Math.PI * p.fDev / fs;
    let phi = 0;
    for (let n = 0; n < N; n++) {
      phi += w0 + wd * Math.cos(wm * n);
      iq[n*2]   = Math.round(A * Math.cos(phi));
      iq[n*2+1] = Math.round(A * Math.sin(phi));
    }
  } else if (type === 'SSB') {
    // Analytic signal of a single audio tone → pure USB or LSB
    const w = (p.sideband === 'LSB' ? -1 : 1) * cyc(p.fAudio);
    for (let n = 0; n < N; n++) {
      iq[n*2]   = Math.round(A * Math.cos(w * n));
      iq[n*2+1] = Math.round(A * Math.sin(w * n));
    }
  } else if (type === 'QPSK' || type === '8PSK' || type === 'PI4QPSK' || type === 'PI8_8PSK') {
    // Unfiltered (rectangular-pulse) M-PSK test signal: random symbols held
    // for a whole number of samples each, tiling the buffer exactly — the
    // loop-back is just another symbol transition, same as any other, so it
    // needs no special phase alignment. Carrier offset is still bin-snapped
    // so the sub-carrier rotation itself closes cleanly over N samples.
    // The offset variants (π/4-QPSK, π/8-8PSK) alternate every other symbol
    // between two M-PSK constellations half a symbol-spacing (π/M) apart, so
    // transitions never pass through the origin (0°/180°).
    const M        = (type === '8PSK' || type === 'PI8_8PSK') ? 8 : 4;
    const isOffset = type === 'PI4QPSK' || type === 'PI8_8PSK';
    const rotOff   = M === 8 ? Math.PI / 8 : Math.PI / 4; // standard constellation rotation
    const sps     = Math.max(1, Math.round(fs / p.symRate));
    const numSyms = Math.max(1, Math.round(N / sps));
    const w0      = cyc(p.fOffset);
    for (let s = 0; s < numSyms; s++) {
      const altOff   = (isOffset && (s & 1)) ? Math.PI / M : 0;
      const symPhase = rotOff + altOff + 2 * Math.PI * Math.floor(Math.random() * M) / M;
      const start = Math.round(s * N / numSyms);
      const end   = Math.round((s + 1) * N / numSyms);
      for (let n = start; n < end; n++) {
        const ph = symPhase + w0 * n;
        iq[n*2]   = Math.round(A * Math.cos(ph));
        iq[n*2+1] = Math.round(A * Math.sin(ph));
      }
    }
  } else if (type === 'Sweep') {
    // Linear frequency chirp — instantaneous frequency integrated into phase.
    // The frequency profile already returns to fStart at n=N (seamless in
    // frequency), but the *phase* it lands on generally isn't a multiple of
    // 2π — a small click at the loop point. Integrate once to find the raw
    // closing phase, then spread the correction evenly as a tiny frequency
    // bias so phi(N) lands exactly on a 2π multiple (seamless in phase too).
    const { fStart, fStop, sweepMode } = p;
    const df = fStop - fStart;
    const freqAt = (n) => {
      if (sweepMode === 'Triangle') {
        // Up then down: frequency returns to fStart at n=N → seamless loop point
        const t = n / N;
        return (t < 0.5) ? fStart + df * (t * 2) : fStop - df * ((t - 0.5) * 2);
      }
      // Sawtooth: ramp from fStart to fStop then jump back
      return fStart + df * (n / N);
    };
    let phiRaw = 0;
    for (let n = 0; n < N; n++) phiRaw += 2 * Math.PI * freqAt(n) / fs;
    const wCorr = (Math.round(phiRaw / (2 * Math.PI)) * 2 * Math.PI - phiRaw) / N;
    let phi = 0;
    for (let n = 0; n < N; n++) {
      phi += 2 * Math.PI * freqAt(n) / fs + wCorr;
      iq[n*2]   = Math.round(A * Math.cos(phi));
      iq[n*2+1] = Math.round(A * Math.sin(phi));
    }
  } else if (type === 'AWGN') {
    // Complex white Gaussian noise via Box-Muller transform.
    // Amplitude sets 3σ so < 0.3 % of samples clip.
    const sigma = A / 3;
    for (let n = 0; n < N; n++) {
      const u1 = Math.random() || 1e-10;
      const u2 = Math.random();
      const r  = sigma * Math.sqrt(-2 * Math.log(u1));
      iq[n*2]   = Math.max(-32767, Math.min(32767, Math.round(r * Math.cos(2 * Math.PI * u2))));
      iq[n*2+1] = Math.max(-32767, Math.min(32767, Math.round(r * Math.sin(2 * Math.PI * u2))));
    }
  }
  return new Uint8Array(iq.buffer);
}

// ---- Signal generator -----------------------------------------------------
function SigGen({ d, callsign }) {
  const G = window._sigGen;
  // Signal Generator and the DATV Controller share the same physical TX
  // mute gate (see #408/#428): DATV already publishes pluto/<call>/tx/mute,
  // but Signal Generator never did, so its RF output silently depended on
  // whatever mute state DATV last left behind. Mirror DATV's own call/pub
  // convention here instead of the generic cmd/<path> one data.jsx's d.publish
  // uses, since tx/mute is handled by the separate pluto-ori-ps DATV backend,
  // not api_controller.sh.
  const call = callsign || 'F5OEO';
  const pub = (path, val) => d.publish('pluto/' + call + '/' + path, String(val));

  const [txFreq,   setTxFreq]   = useS2(null);
  const [txGain,   setTxGain]   = useS2(null);
  const [on,       setOn]       = useS2(G.active);
  const [wsConn,   setWsConn]   = useS2(G.ws != null && G.ws.readyState === WebSocket.OPEN);
  const [preview,  setPreview]  = useS2(null);

  const [fs,       setFs]       = useS2(2000000);
  const [type,     setType]     = useS2('CW');
  const [amp,      setAmp]      = useS2(80);
  const [fOffset,  setFOffset]  = useS2(0);
  const [spacing,  setSpacing]  = useS2(1000);
  const [fMod,     setFMod]     = useS2(1000);
  const [modDepth, setModDepth] = useS2(80);
  const [fDev,     setFDev]     = useS2(75000);
  const [fAudio,   setFAudio]   = useS2(1000);
  const [sideband, setSideband] = useS2('USB');
  const [fStart,    setFStart]   = useS2(-500000);
  const [fStop,     setFStop]    = useS2(500000);
  const [sweepMode, setSweepMode] = useS2('Triangle');
  const [symRate,  setSymRate]  = useS2(100000);

  useE2(() => { if (d.txFreq     != null) setTxFreq(d.txFreq); },     [d.txFreq]);
  useE2(() => { if (d.txGain     != null) setTxGain(d.txGain); },     [d.txGain]);
  useE2(() => { if (d.txSampling != null) setFs(d.txSampling); },     [d.txSampling]);

  useE2(() => {
    G.onConnected = setWsConn;
    if (G.active) { setOn(true); if (G.iqBuf) setPreview(G.iqBuf); }
    return () => { G.onConnected = null; };
  }, []);

  const mhz    = (v) => (v / 1e6).toFixed(3) + ' MHz';
  const getP   = () => ({ fOffset, spacing, fMod, modDepth, fDev, fAudio, sideband, fStart, fStop, sweepMode, symRate });

  // The TX IIO buffer is created cyclic on the target (iio_ws_proxy -l): a
  // single push repeats in hardware indefinitely, so the buffer only needs
  // to be sent once per (re)connect or param change — not streamed forever.
  const sendBuf = async (ws, buf) => {
    const FRAME = 65536, MAX_AHEAD = 1 << 20;
    let offset = 0;
    while (offset < buf.length) {
      if (!G.active || ws.readyState !== WebSocket.OPEN) return;
      if (ws.bufferedAmount >= MAX_AHEAD) { await new Promise(r => setTimeout(r, 5)); continue; }
      const len = Math.min(FRAME, buf.length - offset);
      ws.send(buf.subarray(offset, offset + len));
      offset += len;
    }
  };

  const connectWs = () => {
    if (!G.active) return;
    const host  = window._tezukaDevHost || window.location.hostname;
    // iio_ws_proxy runs a plain listener on 8765 and (when TLS cert/key are
    // present on the device) a wss:// listener on 8766 — mirrors Mosquitto's
    // 9001/9002 ws/wss split. Browsers block ws:// from an https:// page as
    // mixed content, so this must switch port along with the scheme.
    const useSSL = window.location.protocol === 'https:';
    const proto  = useSSL ? 'wss:' : 'ws:';
    const wsPort = useSSL ? 8766 : 8765;
    const ws = new WebSocket(`${proto}//${host}:${wsPort}`, 'iio-tx');
    ws.binaryType = 'arraybuffer';
    G.ws = ws;
    ws.onopen  = () => { if (G.onConnected) G.onConnected(true); if (G.iqBuf) sendBuf(ws, G.iqBuf); };
    ws.onerror = () => {};
    ws.onclose = () => {
      G.ws = null;
      if (G.onConnected) G.onConnected(false);
      if (G.active) G.reconnTimer = setTimeout(connectWs, 2000);
    };
  };

  const start = () => {
    if (G.active) return;
    const buf = _sgBuild(type, fs, amp, getP());
    G.iqBuf = buf; G.active = true;
    setOn(true); setPreview(buf);
    connectWs();
    pub('tx/mute', '0');
  };

  const stop = async () => {
    clearTimeout(G.reconnTimer); G.reconnTimer = null;
    const ws = G.ws;
    // The TX IIO buffer is cyclic — closing the socket alone leaves whatever
    // was last pushed looping on the DAC forever. Push one silent (all-zero)
    // buffer first so the cyclic playback actually goes quiet.
    if (ws) await sendBuf(ws, new Uint8Array(SG_N * 4));
    G.active = false;
    if (ws) { ws.onopen = ws.onclose = ws.onerror = null; try { ws.close(); } catch (_) {} G.ws = null; }
    setOn(false); setWsConn(false);
    pub('tx/mute', '1');
  };

  // Rebuild the live buffer (and preview) whenever waveform params change,
  // including while streaming — otherwise the type dropdown silently keeps
  // pumping whatever waveform was active when start() was first clicked.
  useE2(() => {
    const buf = _sgBuild(type, fs, amp, getP());
    if (on) {
      G.iqBuf = buf;
      if (G.ws && G.ws.readyState === WebSocket.OPEN) sendBuf(G.ws, buf);
    }
    setPreview(buf);
  }, [type, fs, amp, fOffset, spacing, fMod, modDepth, fDev, fAudio, sideband, fStart, fStop, sweepMode, symRate]);

  const constRef = React.useRef(null);
  const waveRef  = React.useRef(null);

  useE2(() => {
    const c = constRef.current;
    if (!c || !preview) return;
    const W = c.offsetWidth || 180;
    c.width = W;
    const ctx = c.getContext('2d');
    ctx.fillStyle = '#0a0f11'; ctx.fillRect(0, 0, W, c.height);
    ctx.strokeStyle = '#1c2830'; ctx.lineWidth = 1; ctx.beginPath();
    ctx.moveTo(W/2, 0); ctx.lineTo(W/2, c.height);
    ctx.moveTo(0, c.height/2); ctx.lineTo(W, c.height/2);
    const r = Math.min(W, c.height) / 2 - 6;
    ctx.arc(W/2, c.height/2, r, 0, Math.PI * 2);
    ctx.stroke();
    const iq = new Int16Array(preview.buffer);
    const N = Math.min(2048, iq.length / 2);
    const sc = r / 32767;
    ctx.fillStyle = 'rgba(91,196,255,0.55)';
    for (let n = 0; n < N; n++) {
      const x = W/2 + iq[n*2]   * sc;
      const y = c.height/2 - iq[n*2+1] * sc;
      ctx.fillRect(x - 1, y - 1, 2, 2);
    }
  }, [preview]);

  useE2(() => {
    const c = waveRef.current;
    if (!c || !preview) return;
    const W = c.offsetWidth || 300;
    c.width = W;
    const ctx = c.getContext('2d');
    ctx.fillStyle = '#0a0f11'; ctx.fillRect(0, 0, W, c.height);
    ctx.strokeStyle = '#1c2830'; ctx.lineWidth = 1; ctx.beginPath();
    ctx.moveTo(0, c.height/2); ctx.lineTo(W, c.height/2); ctx.stroke();
    const iq   = new Int16Array(preview.buffer);
    const DISP = Math.min(512, iq.length / 2);
    const sc   = (c.height / 2 - 3) / 32767;
    const draw = (color, ch) => {
      ctx.strokeStyle = color; ctx.lineWidth = 1.5; ctx.beginPath();
      for (let i = 0; i < DISP; i++) {
        const x = (i / (DISP - 1)) * W;
        const y = c.height / 2 - iq[i*2 + ch] * sc;
        i === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y);
      }
      ctx.stroke();
    };
    draw('#5bc4ff', 0); // I
    draw('#ff9b4a', 1); // Q
  }, [preview]);

  const typeParams = () => {
    if (type === 'CW') return (
      <Field label="Frequency offset" hint="Baseband offset from TX carrier (0 = pure carrier)">
        <TextInput value={String(fOffset)} onChange={v => setFOffset(parseInt(v) || 0)} suffix="Hz" />
      </Field>
    );
    if (type === 'TwoTone') return (<>
      <Field label="Center offset" hint="Common offset of both tones">
        <TextInput value={String(fOffset)} onChange={v => setFOffset(parseInt(v) || 0)} suffix="Hz" />
      </Field>
      <Field label="Tone spacing" hint="Total Hz between the two tones (each at ±spacing/2)">
        <TextInput value={String(spacing)} onChange={v => setSpacing(Math.abs(parseInt(v)) || 1000)} suffix="Hz" />
      </Field>
    </>);
    if (type === 'AM') return (<>
      <Field label="Carrier offset">
        <TextInput value={String(fOffset)} onChange={v => setFOffset(parseInt(v) || 0)} suffix="Hz" />
      </Field>
      <Field label="Mod frequency">
        <TextInput value={String(fMod)} onChange={v => setFMod(Math.max(1, parseInt(v) || 1000))} suffix="Hz" />
      </Field>
      <Field label="Mod depth">
        <Slider value={modDepth} min={0} max={100} step={1} unit="%" fmt={v => v.toFixed(0)} onChange={setModDepth} />
      </Field>
    </>);
    if (type === 'FM') return (<>
      <Field label="Carrier offset">
        <TextInput value={String(fOffset)} onChange={v => setFOffset(parseInt(v) || 0)} suffix="Hz" />
      </Field>
      <Field label="Mod frequency">
        <TextInput value={String(fMod)} onChange={v => setFMod(Math.max(1, parseInt(v) || 1000))} suffix="Hz" />
      </Field>
      <Field label="Deviation">
        <TextInput value={String(fDev)} onChange={v => setFDev(Math.max(1, parseInt(v) || 75000))} suffix="Hz" />
      </Field>
    </>);
    if (type === 'SSB') return (<>
      <Field label="Audio frequency">
        <TextInput value={String(fAudio)} onChange={v => setFAudio(Math.max(1, parseInt(v) || 1000))} suffix="Hz" />
      </Field>
      <Field label="Sideband">
        <Select value={sideband} onChange={setSideband} options={['USB', 'LSB']} />
      </Field>
    </>);
    if (type === 'QPSK' || type === '8PSK' || type === 'PI4QPSK' || type === 'PI8_8PSK') return (<>
      <Field label="Carrier offset" hint="Baseband offset from TX carrier">
        <TextInput value={String(fOffset)} onChange={v => setFOffset(parseInt(v) || 0)} suffix="Hz" />
      </Field>
      <Field label="Symbol rate" hint="Unfiltered rectangular pulses">
        <TextInput value={String(symRate)} onChange={v => setSymRate(Math.max(1, parseInt(v) || 100000))} suffix="Bd" />
      </Field>
    </>);
    if (type === 'Sweep') {
      const periodMs = (SG_N / fs * 1000).toFixed(1);
      const bw = Math.abs(fStop - fStart);
      return (<>
        <Field label="Start freq" hint="Sweep start (baseband offset from TX carrier)">
          <TextInput value={String(fStart)} onChange={v => setFStart(parseInt(v) || -500000)} suffix="Hz" />
        </Field>
        <Field label="Stop freq" hint="Sweep stop (baseband offset from TX carrier)">
          <TextInput value={String(fStop)} onChange={v => setFStop(parseInt(v) || 500000)} suffix="Hz" />
        </Field>
        <Field label="Sweep period" hint="Fixed at one IIO buffer's worth of samples — a single cyclic push must cover the whole period">
          <span className="mono" style={{ lineHeight: '2' }}>{SG_N.toLocaleString()} samples · {periodMs} ms</span>
        </Field>
        <Field label="Shape">
          <Select value={sweepMode} onChange={setSweepMode} options={[
            { v: 'Triangle', l: 'Triangle (up/down, seamless loop)' },
            { v: 'Sawtooth', l: 'Sawtooth (ramp then reset)' },
          ]} />
        </Field>
        <div className="iq-meta mono" style={{ marginTop: 4 }}>
          {(fStart / 1e3).toFixed(1)} kHz → {(fStop / 1e3).toFixed(1)} kHz · span {(bw / 1e3).toFixed(1)} kHz
        </div>
      </>);
    }
    return null;
  };

  const siggenOn = d.siggen === 'on';

  return (
    <div className="page">
      <div className="datv-head">
        <div className="datv-title">
          <h1>Signal generator</h1>
          <span className="datv-sub mono">
            {type} · {(fs / 1e6).toFixed(3)} MS/s · {amp}% FS
            {type === 'Sweep' && ` · ${(fStart/1e3).toFixed(1)}→${(fStop/1e3).toFixed(1)} kHz · ${sweepMode}`}
            {on && ` · ${wsConn ? 'streaming' : 'connecting…'}`}
          </span>
        </div>
        <div style={{ display: 'flex', alignItems: 'center', gap: 12 }}>
          <button
            className={`btn ${siggenOn ? 'primary' : 'ghost'}`}
            onClick={() => {
              const next = !siggenOn;
              if (!next && on) {
                if (!window.confirm('Signal generator is running. Stop streaming and disable service?')) return;
                stop();
              }
              d.publish('system/siggen', next ? 'on' : 'off');
            }}
          >
            <Icon name={siggenOn ? 'check' : 'close'} size={15} />
            {siggenOn ? 'Service on' : 'Service off'}
          </button>
          <div className={`onair-box ${on ? 'live' : ''}`}>
            <div className="onair-lamp"><span /></div>
            <div className="onair-text">
              <span>{on ? 'TX ON' : 'TX OFF'}</span>
              <small className="mono">OUTPUT</small>
            </div>
            <Toggle on={on} onChange={v => v ? start() : stop()} labels={['OFF', 'ON']} />
          </div>
        </div>
      </div>

      <div className="grid-12" style={!siggenOn ? { opacity: 0.4, pointerEvents: 'none' } : undefined}>
        <Card title="RF output" sub="Carrier frequency &amp; level" className="span-6">
          <Field label="TX frequency" hint="47 MHz – 6 GHz">
            {txFreq != null && <FreqTuner value={txFreq} digits={12} min={47e6} max={6e9} unit="Hz" sub={mhz}
              onChange={v => { setTxFreq(v); d.publish('tx/frequency', v); }} />}
          </Field>
          <Field label="TX gain" hint="−89.75 to 0 dB">
            {txGain != null && <Slider value={txGain} min={-89.75} max={0} step={0.25}
              onChange={v => { setTxGain(v); d.publish('tx/gain', v); }} unit=" dB" fmt={v => v.toFixed(2)} />}
          </Field>
          <Field label="Sample rate" hint="Must match device TX sampling rate">
            <FreqTuner value={fs} digits={9} min={520833} max={61440000} unit="S/s"
              sub={v => (v / 1e6).toFixed(3) + ' MS/s'}
              onChange={v => { setFs(v); d.publish('tx/sampling', v); d.publish('rx/sampling', v); }} />
          </Field>
        </Card>

        <Card title="Waveform" sub="Signal type &amp; modulation parameters" className="span-6">
          <Field label="Type">
            <Select value={type} onChange={setType}
              options={[
                { v: 'CW',      l: 'CW — Carrier wave' },
                { v: 'TwoTone', l: 'Two tone' },
                { v: 'AM',      l: 'AM — Amplitude modulation' },
                { v: 'FM',      l: 'FM — Frequency modulation' },
                { v: 'SSB',     l: 'SSB — Single sideband' },
                { v: 'QPSK',    l: 'QPSK — Quadrature phase shift keying' },
                { v: 'PI4QPSK', l: 'π/4-QPSK — Offset QPSK' },
                { v: '8PSK',    l: '8PSK — 8-ary phase shift keying' },
                { v: 'PI8_8PSK', l: 'π/8-8PSK — Offset 8PSK' },
                { v: 'Sweep',   l: 'Sweep — Linear frequency chirp' },
                { v: 'AWGN',    l: 'AWGN — Gaussian white noise' },
              ]} />
          </Field>
          <Field label="Amplitude" hint="Peak level relative to full scale">
            <Slider value={amp} min={1} max={100} step={1} unit="%" fmt={v => v.toFixed(0)} onChange={setAmp} />
          </Field>
          {typeParams()}
        </Card>

        <Card title="IQ constellation" sub={<>I/Q plot · 2048 pts &nbsp;<span style={{color:'#5bc4ff'}}>■</span> I · <span style={{color:'#ff9b4a'}}>■</span> Q</>} className="span-4">
          <canvas ref={constRef} height={160}
            style={{ width: '100%', borderRadius: 6, display: 'block', background: '#0a0f11' }} />
        </Card>

        <Card title="Time domain" sub="First 512 samples" className="span-8">
          <canvas ref={waveRef} height={80}
            style={{ width: '100%', borderRadius: 4, display: 'block', background: '#0a0f11' }} />
          <div style={{ display: 'flex', gap: 16, marginTop: 6, fontSize: '0.78em', opacity: 0.6 }}>
            <span><span style={{ color: '#5bc4ff' }}>■</span> I (in-phase)</span>
            <span><span style={{ color: '#ff9b4a' }}>■</span> Q (quadrature)</span>
            <span className="mono" style={{ marginLeft: 'auto' }}>{SG_N.toLocaleString()} samples · {(SG_N * 4 / 1024).toFixed(0)} KB per loop</span>
          </div>
        </Card>
      </div>
    </div>
  );
}

// ---- Calibration ----------------------------------------------------------
const GAIN_CURVE = (() => {
  const pts = [];
  const f0 = 47, f1 = 6000, N = 56;
  for (let i = 0; i <= N; i++) {
    const f = f0 + ((f1 - f0) / N) * i;
    const norm = (f - f0) / (f1 - f0);
    const g = 13.5 - 4.2 * norm - 3.6 * norm * norm + 1.3 * Math.sin(norm * 8.5) + 0.7 * Math.sin(norm * 21) + (Math.random() - 0.5) * 0.35;
    pts.push({ x: f, y: g });
  }
  return pts;
})();

const DAC_CURVE = (() => {
  const pts = [];
  const N = 40;
  for (let i = 0; i <= N; i++) {
    const a = (100 / N) * i;          // amplitude, % of full scale
    const norm = a / 100;
    // near-linear gain that compresses as amplitude approaches full scale
    const g = 9.6 - 3.4 * Math.pow(norm, 3.2) - 0.6 * norm + 0.25 * Math.sin(norm * 16) + (Math.random() - 0.5) * 0.18;
    pts.push({ x: a, y: g });
  }
  return pts;
})();

const TCXO_HZ = 40000000;
const ppmToFreqCorr = (ppm) => Math.round(TCXO_HZ + ppm * TCXO_HZ / 1e6);
const freqCorrToPpm = (hz) => (hz - TCXO_HZ) / (TCXO_HZ / 1e6);

function Calibrate({ d, navigate }) {
  const [freqCalOn, setFreqCalOn] = useS2(true);
  const [ppm, setPpm] = useS2(0);
  const [ppmStr, setPpmStr] = useS2('0.00');
  const [curve, setCurve] = useS2(GAIN_CURVE);
  const [gainDirty, setGainDirty] = useS2(false);
  const [dac, setDac] = useS2(DAC_CURVE);
  useE2(() => {
    if (d.gainTableConfig && d.gainTableConfig.length) {
      setCurve(d.gainTableConfig.map(({ freq, gain }) => ({ x: freq, y: gain })));
      setGainDirty(false);
    }
  }, [d.gainTableConfig]);
  useE2(() => {
    if (d.ppbCorrection != null) {
      const v = parseFloat((d.ppbCorrection / 1000).toFixed(2));
      setPpm(v); setPpmStr(String(v));
    } else if (d.systemXoCorrection != null) {
      const v = parseFloat(freqCorrToPpm(d.systemXoCorrection).toFixed(2));
      setPpm(v); setPpmStr(String(v));
    } else if (d.freqCorrection != null) {
      const v = parseFloat(freqCorrToPpm(d.freqCorrection).toFixed(2));
      setPpm(v); setPpmStr(String(v));
    }
  }, [d.ppbCorrection, d.systemXoCorrection, d.freqCorrection]);

  const applyPpm = (v) => {
    const clamped = Math.max(-200, Math.min(200, v));
    setPpm(clamped); setPpmStr(String(clamped));
    d.publish('main/freq_correction', ppmToFreqCorr(clamped));
  };
  const commitPpmStr = (s) => {
    const v = parseFloat(s);
    if (!isNaN(v)) applyPpm(v);
    else setPpmStr(String(ppm));
  };
  const fmtMHz = (v) => (v >= 1000 ? (v / 1000).toFixed(2) + "G" : Math.round(v) + "M");
  const setPoint = (i, y) => { setCurve((c) => c.map((p, j) => (j === i ? { ...p, y } : p))); setGainDirty(true); };
  const setDacPoint = (i, y) => setDac((c) => c.map((p, j) => (j === i ? { ...p, y } : p)));
  const applyGain = () => {
    d.publish('main/gain_table_config', curve.map(p => `${Math.round(p.x)}:${Math.round(p.y)}`).join(','));
    setGainDirty(false);
  };
  return (
    <div className="page">
      <div className="datv-head">
        <div className="datv-title">
          <h1>Calibrate</h1>
          <span className="datv-sub mono">Frequency &amp; gain calibration · TCXO {ppm >= 0 ? "+" : ""}{ppm.toFixed(2)} ppm</span>
        </div>
        <button className="btn ghost" onClick={() => navigate('kalibrate')}>
          <Icon name="search" size={16} />
          Kalibrate from RF
        </button>
      </div>

      <div className="grid-12">
        <Card title="Frequency calibration" sub="Reference oscillator trim" className="span-12"
          right={<Toggle on={freqCalOn} onChange={setFreqCalOn} labels={["OFF", "ON"]} />}>
          <Field label="Oscillator PPM" hint="−200 to +200 ppm · TCXO offset against reference">
            <div style={{ display: 'flex', gap: 10, alignItems: 'center' }}>
              <div style={{ flex: 1 }}>
                <Slider value={ppm} min={-200} max={200} step={0.1}
                  onChange={(v) => { setPpm(v); setPpmStr(v.toFixed(1)); d.publish('main/freq_correction', ppmToFreqCorr(v)); }}
                  unit=" ppm" fmt={(v) => (v >= 0 ? "+" : "") + v.toFixed(1)} />
              </div>
              <TextInput value={ppmStr} suffix="ppm" style={{ width: 90 }}
                onChange={setPpmStr}
                onKeyDown={(e) => { if (e.key === 'Enter') commitPpmStr(ppmStr); }}
                onBlur={() => commitPpmStr(ppmStr)} />
              <button className="btn primary" onClick={() => d.publish('system/setenv/xo_correction', String(ppmToFreqCorr(ppm)))}>
                Save
              </button>
            </div>
          </Field>
          <div className={`cal-status ${freqCalOn ? "on" : ""}`} style={{ opacity: 0.35, pointerEvents: 'none' }}>
            <span className="cal-dot" />
            <span className="mono">{freqCalOn ? "Auto-discipline active · locked to 10 MHz ref" : "Manual trim · calibration paused"}</span>
          </div>
        </Card>

        <Card title="Gain vs frequency" sub={d.gainTableConfig ? "Live from IIO gain_table_config" : "Drag any point up or down to set its gain"} className="span-12"
          right={gainDirty && <button className="btn primary" onClick={applyGain}><Icon name="check" size={14} /> Apply</button>}>
          {(() => {
            const ys = curve.map(p => p.y);
            const yMin = ys.length ? Math.floor(Math.min(...ys) / 5) * 5 : 0;
            const yMax = ys.length ? Math.ceil(Math.max(...ys) / 5) * 5 : 20;
            return <XYChart points={curve} height={300} xUnit="MHz" editable onPointChange={setPoint}
              yMin={yMin} yMax={yMax} fmtX={fmtMHz} fmtY={(v) => v.toFixed(0)} yUnit=" dB" />;
          })()}
        </Card>

        <Card title="DAC gain vs amplitude" sub="Drag any point up or down to set its gain" className="span-12">
          <XYChart points={dac} height={300} xUnit="FS" editable onPointChange={setDacPoint}
            yMin={0} yMax={14} fmtX={(v) => Math.round(v) + "%"} fmtY={(v) => v.toFixed(0)} yUnit=" dB" />
        </Card>
      </div>
    </div>
  );
}

// ---- Diagnostic -----------------------------------------------------------
const clockStr = () => new Date().toTimeString().slice(0, 8);

function Diagnostic({ d }) {
  const [logs, setLogs] = useS2([]);
  const [waiting, setWaiting] = useS2(false);
  const [debugWaiting, setDebugWaiting] = useS2(false);
  const winRef = React.useRef(null);
  const seenRef = React.useRef(0);

  useE2(() => { const el = winRef.current; if (el) el.scrollTop = el.scrollHeight; }, [logs]);

  useE2(() => {
    const sysLog = d.systemLog || [];
    if (sysLog.length > seenRef.current) {
      const newLines = sysLog.slice(seenRef.current).map(msg => ({ t: clockStr(), msg }));
      setLogs(l => [...l, ...newLines]);
      seenRef.current = sysLog.length;
      setWaiting(false);
    }
  }, [(d.systemLog || []).length]);

  const debugCount = Object.keys(d.debugIio || {}).length;
  useE2(() => {
    if (debugCount > 0) setDebugWaiting(false);
  }, [debugCount]);

  const requestLog = () => {
    setWaiting(true);
    d.publish('system/logrequest', '1');
  };

  const clearLogs = () => {
    setLogs([]);
    seenRef.current = (d.systemLog || []).length;
  };

  const requestDebugIio = () => {
    d.clearDebugIio();
    setDebugWaiting(true);
    d.publish('system/getdebugiio', '1');
  };

  const debugEntries = Object.entries(d.debugIio || {}).sort(([a], [b]) => a.localeCompare(b));
  const showDebug = debugWaiting || debugEntries.length > 0;

  return (
    <div className="page">
      <div className="datv-head">
        <div className="datv-title">
          <h1>Diagnostic</h1>
          <span className="datv-sub mono">System log · dmesg from device</span>
        </div>
        <div style={{ display: 'flex', gap: '0.5em' }}>
          <button className="btn ghost" onClick={requestDebugIio} disabled={debugWaiting}>
            <span className={debugWaiting ? "spin" : ""} style={{ display: "inline-flex" }}><Icon name={debugWaiting ? "refresh" : "chip"} size={16} /></span>
            {debugWaiting ? "Loading…" : "Show iio debug"}
          </button>
          <button className="btn primary" onClick={requestLog} disabled={waiting}>
            <span className={waiting ? "spin" : ""} style={{ display: "inline-flex" }}><Icon name={waiting ? "refresh" : "pulse"} size={16} /></span>
            {waiting ? "Waiting…" : "Provide log"}
          </button>
        </div>
      </div>

      <div className="grid-12">
        {showDebug && (
          <Card title="IIO debug" sub="/sys/kernel/debug/iio" className="span-12" pad={false}
            right={<button className="btn ghost btn-sm" onClick={() => { d.clearDebugIio(); setDebugWaiting(false); }}>Clear</button>}>
            <div className="logwin">
              {debugWaiting && debugEntries.length === 0
                ? <div className="logline log-empty mono">— fetching iio debug values… —</div>
                : debugEntries.map(([k, v]) => (
                    <div key={k} className="logline">
                      <span className="log-time mono">{k}</span>
                      <span className="log-msg mono">{v}</span>
                    </div>
                  ))
              }
            </div>
          </Card>
        )}
        <Card title="System log" sub="dmesg output" className="span-12" pad={false}
          right={<button className="btn ghost btn-sm" onClick={clearLogs}>Clear</button>}>
          <div className="logwin" ref={winRef}>
            {logs.length === 0 && <div className="logline log-empty mono">— press "Provide log" to fetch dmesg —</div>}
            {logs.map((l, i) => (
              <div key={i} className="logline">
                <span className="log-time mono">{l.t}</span>
                <span className="log-msg mono">{l.msg}</span>
              </div>
            ))}
          </div>
        </Card>
      </div>
    </div>
  );
}

// ---- Reboot ---------------------------------------------------------------
function Reboot({ d, ver }) {
  const [mode, setMode] = useS2("Normal");
  const [pending, setPending] = useS2(null);   // null | "reboot" | "shutdown"
  const [phase, setPhase] = useS2("idle");      // idle | busy | waiting | done
  const [action, setAction] = useS2("reboot");
  const [secs, setSecs] = useS2(0);

  // Countdown tick
  useE2(() => {
    if (phase !== "busy") return;
    if (secs <= 0) {
      setPhase(action === "shutdown" ? "done" : "waiting");
      return;
    }
    const id = setTimeout(() => setSecs((s) => s - 1), 1000);
    return () => clearTimeout(id);
  }, [phase, secs, action]);

  // Wait for MQTT to reconnect after reboot
  useE2(() => {
    if (phase === "waiting" && d.mqtt) setPhase("done");
  }, [phase, d.mqtt]);

  const start = (kind) => {
    setPending(null); setAction(kind); setPhase("busy"); setSecs(kind === "shutdown" ? 6 : 30);
    d.publish('system/reboot', kind === "shutdown" ? "poweroff" : "reboot");
  };

  return (
    <div className="page">
      <div className="datv-head">
        <div className="datv-title">
          <h1>Reboot</h1>
          <span className="datv-sub mono">Uptime {fmtUptime(d.uptime)} · {mode} mode</span>
        </div>
      </div>

      <div className="grid-12">
        {phase === "idle" ? (
          <Card title="Restart device" sub="Active sessions will be disconnected" className="span-7">
            <Field label="Reboot mode" hint="Normal performs a clean restart of all services">
              <Select value={mode} onChange={setMode} options={["Normal", "Safe mode", "Bootloader"]} />
            </Field>
            <div className="warn-note">
              <Icon name="bell" size={16} />
              <p>Rebooting interrupts any active TX, recording, or stream. The unit is unreachable for roughly 20 seconds.</p>
            </div>
            {pending ? (
              <div className="confirm-bar">
                <span className="mono">{`Reboot now in ${mode} mode?`}</span>
                <div className="ab-btns">
                  <button className="btn ghost" onClick={() => setPending(null)}>Cancel</button>
                  <button className="btn primary" onClick={() => start(pending)}>Confirm</button>
                </div>
              </div>
            ) : (
              <div className="ab-btns">
                <button className="btn primary" onClick={() => setPending("reboot")}><Icon name="refresh" size={16} />Reboot now</button>
              </div>
            )}
          </Card>
        ) : (
          <Card className="span-7">
            <div className="reboot-status">
              {phase === "busy" ? (
                <>
                  <span className="spin reboot-spin"><Icon name="refresh" size={30} /></span>
                  <h2>{action === "shutdown" ? "Shutting down…" : "Rebooting…"}</h2>
                  <p className="mono">{action === "shutdown" ? "Powering off subsystems" : `Reconnecting in ${secs}s`}</p>
                </>
              ) : phase === "waiting" ? (
                <>
                  <span className="spin reboot-spin"><Icon name="refresh" size={30} /></span>
                  <h2>Waiting for MQTT…</h2>
                  <p className="mono">Device booted · connecting to broker</p>
                </>
              ) : (
                <>
                  <span className="reboot-check"><Icon name="check" size={28} /></span>
                  <h2>{action === "shutdown" ? "Device powered off" : "Back online"}</h2>
                  <p className="mono">{action === "shutdown" ? "All subsystems halted" : "All services restarted · MQTT reconnected"}</p>
                  <button className="btn primary" onClick={() => setPhase("idle")}>{action === "shutdown" ? "Power on" : "Done"}</button>
                </>
              )}
            </div>
          </Card>
        )}

        <Card title="System" sub="Current image" className="span-5" pad={false}>
          <table className="ver-table compact">
            <tbody>
              <tr><td className="dim">Model</td><td className="vt-name">{ver.model}</td></tr>
              <tr><td className="dim">Firmware</td><td className="vt-ver">{ver.tezuka}</td></tr>
              <tr><td className="dim">Linux</td><td className="mono">{ver.linux}</td></tr>
              <tr><td className="dim">Uptime</td><td className="mono">{fmtUptime(d.uptime)}</td></tr>
              <tr><td className="dim">Serial</td><td className="mono">{ver.serial}</td></tr>
            </tbody>
          </table>
        </Card>
      </div>
    </div>
  );
}

// ---- Operator / First-Boot Station Setup ----------------------------------
function Operator({ d, operator, firstRun = false, apiBase = null, auth = null, hideTxPage = false, startupApp = "dvbt_webcam", onStartupAppChange, onAuthChanged, onSaved }) {
  const [name, setName] = useS2(operator.name);
  const [callsign, setCallsign] = useS2(operator.callsign);
  const [locator, setLocator] = useS2(operator.locator);
  const [saved, setSaved] = useS2(false);
  const [saving, setSaving] = useS2(false);
  const [errMsg, setErrMsg] = useS2("");
  const [secUser, setSecUser] = useS2((auth && auth.username) || "admin");
  const [secCurPw, setSecCurPw] = useS2("");
  const [secNewPw, setSecNewPw] = useS2("");
  const [secConfPw, setSecConfPw] = useS2("");
  const [secBusy, setSecBusy] = useS2(false);
  const [secMsg, setSecMsg] = useS2("");
  const [secErr, setSecErr] = useS2("");
  const [usersList, setUsersList] = useS2([]);
  const [allowReg, setAllowReg] = useS2(auth ? auth.allowRegister !== false : true);
  const [allowRemoteGain, setAllowRemoteGain] = useS2(false);
  const [rtmpKey, setRtmpKey] = useS2("");
  const [rtmpKeyWeak, setRtmpKeyWeak] = useS2(false);
  const [rtmpKeyReason, setRtmpKeyReason] = useS2("");
  const [rtmpKeyGen, setRtmpKeyGen] = useS2(false);
  const [rtmpCopied, setRtmpCopied] = useS2(false);
  const [weakKeyPopup, setWeakKeyPopup] = useS2(null);
  const [deadmanSec, setDeadmanSec] = useS2(15);
  const [maxTxSec, setMaxTxSec] = useS2(180);
  const [customDm, setCustomDm] = useS2("15");
  const [customTot, setCustomTot] = useS2("180");
  const [safetyBusy, setSafetyBusy] = useS2(false);
  const [rtmpBusy, setRtmpBusy] = useS2(false);
  const [approveRoles, setApproveRoles] = useS2({});
  const [reqCall, setReqCall] = useS2("");
  const [reqCallBusy, setReqCallBusy] = useS2(false);
  const [reqCallMsg, setReqCallMsg] = useS2("");
  const [reqCallErr, setReqCallErr] = useS2("");
  const [netLock, setNetLock] = useS2({ loaded: false, active: false, manual: false, sched_enabled: false, day: -1, start_min: 1140, end_min: 1260, tz_offset_min: -480 });
  const [nlBusy, setNlBusy] = useS2(false);
  const [nlMsg, setNlMsg] = useS2("");
  const [logEntries, setLogEntries] = useS2([]);
  const [logFilter, setLogFilter] = useS2("");
  const [logBusy, setLogBusy] = useS2(false);
  const [ntpCfg, setNtpCfg] = useS2({ loaded: false, enabled: true, server: "pool.ntp.org", synced: false, last_sync: 0, device_time: 0, status: "", dns_servers: "", has_gateway: true, gateway: "" });
  const [ntpBusy, setNtpBusy] = useS2(false);
  const [ntpMsg, setNtpMsg] = useS2("");
  const [ntpErr, setNtpErr] = useS2("");
  const [sdrMode, setSdrMode] = useS2({ loaded: false, armed: true, disarmed: false, external_sdr_ready: false, rx_installed: true, rx_running: true, tx_armed: true, tx_on_air: false, tx_inhibit: false, rx_ctrl: -1, tx_ctrl: -1, hw_rx_fs_hz: -1, hw_tx_fs_hz: -1, hw_rx_fir: -1, hw_tx_fir: -1, hw_clock_ok: true, summary: "" });
  const [sdrBusy, setSdrBusy] = useS2(false);
  const [sdrMsg, setSdrMsg] = useS2("");
  const [sdrErr, setSdrErr] = useS2("");
  const [sdrPresets, setSdrPresets] = useS2({ rx: [], tx: [] });
  const [rxFreqIn, setRxFreqIn] = useS2("");
  const [rxBwIn, setRxBwIn] = useS2("6");
  const [rxFecIn, setRxFecIn] = useS2("1/2");
  const [rxGiIn, setRxGiIn] = useS2("0");
  const [rxLblIn, setRxLblIn] = useS2("");
  const [txFreqIn, setTxFreqIn] = useS2("");
  const [txBwIn, setTxBwIn] = useS2("2");
  const [txModIn, setTxModIn] = useS2("QPSK");
  const [txFecIn, setTxFecIn] = useS2("2/3");
  const [txGiIn, setTxGiIn] = useS2("0");
  const [txLblIn, setTxLblIn] = useS2("");
  const [presetMsg, setPresetMsg] = useS2("");
  const [presetErr, setPresetErr] = useS2("");
  const [presetBusy, setPresetBusy] = useS2(false);
  const [browserPresets, setBrowserPresets] = useS2({ rx: [], tx: [] });
  const hasApi = typeof apiBase === "string";
  React.useEffect(() => {
    try {
      const lrx = JSON.parse(localStorage.getItem("dvbt_rx_presets_v2") || "[]");
      const ltx = JSON.parse(localStorage.getItem("dvbt_tx_presets_v2") || "[]");
      setBrowserPresets({
        rx: Array.isArray(lrx) ? lrx.filter((p) => p && Number(p.freq_mhz) >= 70 && Number(p.freq_mhz) <= 6000) : [],
        tx: Array.isArray(ltx) ? ltx.filter((p) => p && Number(p.freq_mhz) >= 70 && Number(p.freq_mhz) <= 6000) : [],
      });
    } catch (e) {}
    if (!hasApi) return;
    let tok = "";
    try { tok = localStorage.getItem("dvbt_auth_token") || ""; } catch (e) {}
    fetch(apiBase + "/api/presets", { cache: "no-store", credentials: "same-origin", headers: tok ? { Authorization: "Bearer " + tok } : {} })
      .then((r) => (r.ok ? r.json() : null))
      .then((j) => {
        if (j && j.ok) setSdrPresets({ rx: Array.isArray(j.rx) ? j.rx : [], tx: Array.isArray(j.tx) ? j.tx : [] });
      })
      .catch(() => {});
  }, [hasApi, apiBase]);

  const persistPresets = async (nextRx, nextTx, note) => {
    setPresetErr(""); setPresetMsg(""); setPresetBusy(true);
    const payload = {};
    if (nextRx !== null) {
      payload.rx = nextRx;
      try { localStorage.setItem("dvbt_rx_presets_v2", JSON.stringify(nextRx)); } catch (e) {}
    }
    if (nextTx !== null) {
      payload.tx = nextTx;
      try { localStorage.setItem("dvbt_tx_presets_v2", JSON.stringify(nextTx)); } catch (e) {}
    }
    setSdrPresets((prev) => ({
      rx: nextRx !== null ? nextRx : prev.rx,
      tx: nextTx !== null ? nextTx : prev.tx,
    }));
    try {
      if (hasApi) {
        const r = await fetch(apiBase + "/api/presets", {
          method: "POST",
          credentials: "same-origin",
          headers: authHdrs(),
          body: JSON.stringify(payload),
        });
        const j = await r.json().catch(() => ({}));
        if (!r.ok || !j.ok) {
          setPresetErr(j.error || `Failed to save presets to SDR (HTTP ${r.status})`);
          return;
        }
        const savedRx = Array.isArray(j.rx) ? j.rx : (nextRx !== null ? nextRx : sdrPresets.rx);
        const savedTx = Array.isArray(j.tx) ? j.tx : (nextTx !== null ? nextTx : sdrPresets.tx);
        setSdrPresets({ rx: savedRx, tx: savedTx });
        try {
          localStorage.setItem("dvbt_rx_presets_v2", JSON.stringify(savedRx));
          localStorage.setItem("dvbt_tx_presets_v2", JSON.stringify(savedTx));
        } catch (e) {}
        setBrowserPresets({ rx: savedRx, tx: savedTx });
      }
      if (note) setPresetMsg(note);
    } catch (e) {
      setPresetErr("Saved locally in browser, but could not reach SDR /api/presets.");
    } finally {
      setPresetBusy(false);
    }
  };

  const addRxPreset = () => {
    const f = parseFloat(rxFreqIn);
    if (!isFinite(f) || f < 70 || f > 6000) {
      setPresetErr("Enter a valid RX frequency (70–6000 MHz).");
      return;
    }
    if (sdrPresets.rx.length >= 24) {
      setPresetErr("Maximum 24 RX presets reached.");
      return;
    }
    const label = (rxLblIn || "").trim().slice(0, 47) || `${f.toFixed(2)} MHz`;
    const next = [...sdrPresets.rx, {
      label,
      freq_mhz: Number(f.toFixed(3)),
      bw_mhz: parseFloat(rxBwIn) || 6,
      fec_rate: rxFecIn === "2/3" ? "2/3" : "1/2",
      gi_sel: parseInt(rxGiIn, 10) || 0,
    }];
    setRxFreqIn(""); setRxLblIn("");
    persistPresets(next, null, `Saved RX preset "${label}" (${f.toFixed(3)} MHz) to SDR and browser.`);
  };

  const addTxPreset = () => {
    const f = parseFloat(txFreqIn);
    if (!isFinite(f) || f < 70 || f > 6000) {
      setPresetErr("Enter a valid TX frequency (70–6000 MHz).");
      return;
    }
    if (sdrPresets.tx.length >= 24) {
      setPresetErr("Maximum 24 TX presets reached.");
      return;
    }
    const label = (txLblIn || "").trim().slice(0, 47) || `${f.toFixed(2)} MHz`;
    const next = [...sdrPresets.tx, {
      label,
      freq_mhz: Number(f.toFixed(3)),
      bw_mhz: parseFloat(txBwIn) || 2,
      modulation: txModIn || "QPSK",
      fec_rate: txFecIn || "2/3",
      gi_sel: parseInt(txGiIn, 10) || 0,
    }];
    setTxFreqIn(""); setTxLblIn("");
    persistPresets(null, next, `Saved TX preset "${label}" (${f.toFixed(3)} MHz) to SDR and browser.`);
  };

  const delRxPreset = (idx) => {
    const next = sdrPresets.rx.filter((_, i) => i !== idx);
    persistPresets(next, null, "Removed RX preset from SDR and browser.");
  };

  const delTxPreset = (idx) => {
    const next = sdrPresets.tx.filter((_, i) => i !== idx);
    persistPresets(null, next, "Removed TX preset from SDR and browser.");
  };

  const importBrowserPresets = () => {
    const nextRx = sdrPresets.rx.length ? sdrPresets.rx : browserPresets.rx;
    const nextTx = sdrPresets.tx.length ? sdrPresets.tx : browserPresets.tx;
    persistPresets(nextRx, nextTx, `Imported ${nextRx.length} RX and ${nextTx.length} TX preset(s) from browser to this SDR.`);
  };
  const isAdmin = !auth || !auth.enabled || auth.role === "admin";
  const canAdminSdr = isAdmin && (!auth || auth.enabled || !auth.viaCf);
  const curRole = (auth && auth.enabled) ? (auth.role || "viewer") : "admin";
  const canTx = curRole === "admin" || curRole === "operator" || curRole === "operator_maia";
  const canMaia = curRole === "admin" || curRole === "maia" || curRole === "operator_maia";
  const dirty = firstRun
    ? callsign.trim().length > 0
    : (name !== operator.name || callsign !== operator.callsign || locator !== operator.locator);

  const authHdrs = () => {
    let tok = "";
    try { tok = localStorage.getItem("dvbt_auth_token") || ""; } catch (e) {}
    return tok ? { "Content-Type": "application/json", Authorization: "Bearer " + tok } : { "Content-Type": "application/json" };
  };

  const loadUsers = async () => {
    if (!hasApi || !auth || !auth.enabled || !isAdmin) return;
    try {
      const r = await fetch(apiBase + "/api/auth/users", { cache: "no-store", credentials: "same-origin", headers: authHdrs() });
      if (!r.ok) return;
      const j = await r.json();
      if (j.ok) {
        setUsersList(j.users || []);
        setAllowReg(j.allow_register !== false);
      }
    } catch (e) {}
  };
  const loadNetLock = async () => {
    if (!hasApi || !isAdmin) return;
    try {
      const r = await fetch(apiBase + "/api/admin/net_lock", { cache: "no-store", credentials: "same-origin", headers: authHdrs() });
      if (!r.ok) return;
      const j = await r.json();
      if (j.ok) {
        setNetLock({
          loaded: true,
          active: !!j.active,
          manual: !!j.manual,
          sched_enabled: !!j.sched_enabled,
          day: Number(j.day ?? -1),
          start_min: Number(j.start_min ?? 1140),
          end_min: Number(j.end_min ?? 1260),
          tz_offset_min: Number(j.tz_offset_min ?? -480),
        });
      }
    } catch (e) {}
  };
  const loadAccessLog = async () => {
    if (!hasApi || !isAdmin) return;
    setLogBusy(true);
    try {
      const r = await fetch(apiBase + "/api/admin/access_log", { cache: "no-store", credentials: "same-origin", headers: authHdrs() });
      if (!r.ok) return;
      const j = await r.json();
      if (j.ok) setLogEntries(j.entries || []);
    } catch (e) {} finally {
      setLogBusy(false);
    }
  };
  const loadNtp = async () => {
    if (!hasApi || !isAdmin) return;
    try {
      const r = await fetch(apiBase + "/api/admin/ntp", { cache: "no-store", credentials: "same-origin", headers: authHdrs() });
      if (!r.ok) return;
      const j = await r.json();
      if (j.ok) {
        setNtpCfg({
          loaded: true,
          enabled: j.enabled !== false,
          server: j.server || "pool.ntp.org",
          synced: !!j.synced,
          last_sync: Number(j.last_sync || 0),
          device_time: Number(j.device_time || 0),
          status: j.status || "",
          dns_servers: j.dns_servers || "",
          has_gateway: j.has_gateway !== false,
          gateway: j.gateway || "",
        });
      }
    } catch (e) {}
  };
  const loadTxRfPolicy = async () => {
    if (!hasApi || !isAdmin) return;
    try {
      const r = await fetch(apiBase + "/api/admin/tx_rf", { cache: "no-store", credentials: "same-origin", headers: authHdrs() });
      if (!r.ok) return;
      const j = await r.json();
      if (j.ok) {
        setAllowRemoteGain(!!j.allow_remote_gain);
        if (j.rtmp_key) setRtmpKey(String(j.rtmp_key));
        setRtmpKeyWeak(!!j.rtmp_key_weak);
        setRtmpKeyReason(j.rtmp_key_reason || "");
        setRtmpKeyGen(!!j.rtmp_key_generated);
        if (j.deadman_sec != null) { setDeadmanSec(Number(j.deadman_sec)); setCustomDm(String(j.deadman_sec)); }
        if (j.max_tx_sec != null) { setMaxTxSec(Number(j.max_tx_sec)); setCustomTot(String(j.max_tx_sec)); }
      }
    } catch (e) {}
  };
  const loadSdrMode = async () => {
    if (!hasApi || !canAdminSdr) return;
    try {
      const r = await fetch(apiBase + "/api/admin/sdr_mode", { cache: "no-store", credentials: "same-origin", headers: authHdrs() });
      if (!r.ok) return;
      const j = await r.json();
      if (j.ok) {
        setSdrMode({
          loaded: true,
          armed: !!j.armed,
          disarmed: !!j.disarmed,
          external_sdr_ready: !!j.external_sdr_ready,
          rx_installed: j.rx_installed !== false,
          rx_running: !!j.rx_running,
          tx_armed: !!j.tx_armed,
          tx_on_air: !!j.tx_on_air,
          tx_inhibit: !!j.tx_inhibit,
          rx_ctrl: Number(j.rx_ctrl ?? -1),
          tx_ctrl: Number(j.tx_ctrl ?? -1),
          hw_rx_fs_hz: Number(j.hw_rx_fs_hz ?? -1),
          hw_tx_fs_hz: Number(j.hw_tx_fs_hz ?? -1),
          hw_rx_fir: Number(j.hw_rx_fir ?? -1),
          hw_tx_fir: Number(j.hw_tx_fir ?? -1),
          hw_clock_ok: j.hw_clock_ok !== false,
          rf_mode_live: j.rf_mode_live || "",
          rf_mode_uboot: j.rf_mode_uboot || "",
          rf_mode_reboot_pending: !!j.rf_mode_reboot_pending,
          summary: j.summary || "",
        });
      }
    } catch (e) {}
  };
  const toggleSdrMode = async (wantArmed) => {
    if (!hasApi || !canAdminSdr) return;
    if (!wantArmed && sdrMode.tx_on_air) {
      if (!window.confirm("TX is currently ON AIR. Disarming will immediately unkey TX, stop the DVB-T RX daemon, and set FPGA RX/TX cores to raw IQ bypass (0x43C30000=0, 0x43C40000=0) for external SDR apps. Continue?")) return;
    }
    setSdrBusy(true); setSdrMsg(""); setSdrErr("");
    try {
      const r = await fetch(apiBase + "/api/admin/sdr_mode", {
        method: "POST",
        credentials: "same-origin",
        headers: authHdrs(),
        body: JSON.stringify({ armed: !!wantArmed }),
      });
      const j = await r.json().catch(() => ({}));
      if (!r.ok || !j.ok) {
        setSdrErr(j.error || `HTTP ${r.status}`);
      } else {
        setSdrMode({
          loaded: true,
          armed: !!j.armed,
          disarmed: !!j.disarmed,
          external_sdr_ready: !!j.external_sdr_ready,
          rx_installed: j.rx_installed !== false,
          rx_running: !!j.rx_running,
          tx_armed: !!j.tx_armed,
          tx_on_air: !!j.tx_on_air,
          tx_inhibit: !!j.tx_inhibit,
          rx_ctrl: Number(j.rx_ctrl ?? -1),
          tx_ctrl: Number(j.tx_ctrl ?? -1),
          hw_rx_fs_hz: Number(j.hw_rx_fs_hz ?? -1),
          hw_tx_fs_hz: Number(j.hw_tx_fs_hz ?? -1),
          hw_rx_fir: Number(j.hw_rx_fir ?? -1),
          hw_tx_fir: Number(j.hw_tx_fir ?? -1),
          hw_clock_ok: j.hw_clock_ok !== false,
          rf_mode_live: j.rf_mode_live || "",
          rf_mode_uboot: j.rf_mode_uboot || "",
          rf_mode_reboot_pending: !!j.rf_mode_reboot_pending,
          summary: j.summary || "",
        });
        setSdrMsg(wantArmed
          ? "DVB-T RX & TX services re-armed and restored (6.857143 MSPS full-duplex)."
          : "DVB-T RX & TX disarmed and FPGA cores set to raw IQ bypass (0x43C30000=0, 0x43C40000=0). Ready for OnAir / external SDR software.");
        loadAccessLog();
      }
    } catch (e) {
      setSdrErr("Could not reach SDR admin service on :8089 / :8489.");
    } finally {
      setSdrBusy(false);
    }
  };
  const setRfChannelMode = async (mode, rebootNow) => {
    if (!hasApi || !canAdminSdr) return;
    if (rebootNow && !window.confirm(`Switch U-Boot RF mode to ${mode.toUpperCase()} and reboot the LibreSDR now?`)) return;
    setSdrBusy(true); setSdrMsg(""); setSdrErr("");
    try {
      const payload = mode ? { rf_mode: mode, reboot: !!rebootNow } : { reboot: true };
      const r = await fetch(apiBase + "/api/admin/sdr_mode", {
        method: "POST",
        credentials: "same-origin",
        headers: authHdrs(),
        body: JSON.stringify(payload),
      });
      const j = await r.json().catch(() => ({}));
      if (!r.ok || !j.ok) {
        setSdrErr(j.error || `HTTP ${r.status}`);
      } else {
        if (j.rebooting || rebootNow) {
          setSdrMsg("LibreSDR is rebooting... wait ~30 seconds and refresh.");
        } else {
          setSdrMode(prev => ({
            ...prev,
            rf_mode_live: j.rf_mode_live || prev.rf_mode_live,
            rf_mode_uboot: j.rf_mode_uboot || mode,
            rf_mode_reboot_pending: !!j.rf_mode_reboot_pending,
          }));
          setSdrMsg(`U-Boot mode set to ${mode.toUpperCase()}. Reboot the SDR for the new RF channel mode to take effect.`);
        }
        loadAccessLog();
      }
    } catch (e) {
      setSdrErr("Could not reach SDR admin service on :8089 / :8489.");
    } finally {
      setSdrBusy(false);
    }
  };
  useE2(() => { loadUsers(); loadNetLock(); loadAccessLog(); loadNtp(); loadTxRfPolicy(); loadSdrMode(); }, [auth && auth.enabled, auth && auth.role, auth && auth.viaCf]);

  const lastSyncedRef = useR2({ name: operator.name, callsign: operator.callsign, locator: operator.locator });
  useE2(() => {
    const untouched = name === lastSyncedRef.current.name && callsign === lastSyncedRef.current.callsign && locator === lastSyncedRef.current.locator;
    if (untouched) { setName(operator.name); setCallsign(operator.callsign); setLocator(operator.locator); }
    lastSyncedRef.current = { name: operator.name, callsign: operator.callsign, locator: operator.locator };
  }, [operator.name, operator.callsign, operator.locator]);

  const persistProfile = async (payload) => {
    if (!firstRun && !isAdmin) { setErrMsg("Admin role required to modify station profile."); return; }
    setSaving(true);
    setErrMsg("");
    try {
      if (hasApi) {
        const res = await fetch(apiBase + "/api/operator", {
          method: "POST",
          credentials: "same-origin",
          headers: authHdrs(),
          body: JSON.stringify(payload),
        });
        if (!res.ok) throw new Error("HTTP " + res.status);
      }
      if (d && d.mqtt) {
        if (payload.name !== operator.name) d.publish('operator/name', payload.name);
        if (payload.callsign && payload.callsign !== operator.callsign) d.publish('operator/callsign', payload.callsign);
        if (payload.locator !== operator.locator) d.publish('operator/locator', payload.locator);
      }
      const next = {
        name: payload.name,
        callsign: payload.skip && !payload.callsign ? "SWL" : payload.callsign,
        locator: payload.locator,
      };
      setCallsign(next.callsign);
      setSaved(true);
      setTimeout(() => setSaved(false), 1800);
      if (onSaved) onSaved(next);
    } catch (e) {
      setErrMsg("Could not reach DVB-T daemon on port 8089/8489 — check that the SDR finished booting.");
    } finally {
      setSaving(false);
    }
  };

  const save = () => {
    const call = callsign.trim().toUpperCase().replace(/\//g, '');
    if (firstRun && !call) {
      setErrMsg("Please enter your callsign, or choose Skip (Receive Only / SWL).");
      return;
    }
    persistProfile({ name: name.trim(), callsign: call, locator: locator.trim(), skip: false });
  };

  const skipSwl = () => {
    persistProfile({ name: name.trim(), callsign: "", locator: locator.trim(), skip: true });
  };

  const reset = () => { setName(operator.name); setCallsign(operator.callsign); setLocator(operator.locator); setErrMsg(""); };

  const saveSecurity = async (enableMode) => {
    setSecErr(""); setSecMsg("");
    if (enableMode) {
      if (secUser.trim().length < 3) { setSecErr("Username must be at least 3 characters."); return; }
      if (secNewPw.length < 8 || !/[A-Z]/.test(secNewPw) || !/[a-z]/.test(secNewPw) || !/[0-9]/.test(secNewPw)) {
        setSecErr("Password must be 8+ characters with uppercase, lowercase, and a number.");
        return;
      }
      if (secNewPw !== secConfPw) { setSecErr("Passwords do not match."); return; }
    }
    setSecBusy(true);
    try {
      const res = await fetch(apiBase + "/api/auth/config", {
        method: "POST",
        credentials: "same-origin",
        headers: authHdrs(),
        body: JSON.stringify({
          enabled: enableMode,
          username: secUser.trim(),
          password: secNewPw,
          current_password: secCurPw,
        }),
      });
      const j = await res.json().catch(() => ({}));
      if (!res.ok || !j.ok) {
        setSecErr(j.error || ("HTTP " + res.status));
      } else {
        setSecCurPw(""); setSecNewPw(""); setSecConfPw("");
        setSecMsg(j.enabled ? `Password protection enabled (user: ${j.username}).` : "Password protection disabled (open LAN mode).");
        if (onAuthChanged) onAuthChanged({ enabled: !!j.enabled, username: j.username || "", token: j.token || "" });
        setTimeout(loadUsers, 200);
      }
    } catch (e) {
      setSecErr("Could not reach SDR auth service on :8089 / :8489.");
    } finally {
      setSecBusy(false);
    }
  };

  const toggleRemoteGain = async (nextVal) => {
    setSecErr(""); setSecMsg("");
    try {
      const r = await fetch(apiBase + "/api/admin/tx_rf", {
        method: "POST",
        credentials: "same-origin",
        headers: authHdrs(),
        body: JSON.stringify({ allow_remote_gain: nextVal }),
      });
      const j = await r.json().catch(() => ({}));
      if (r.ok && j.ok) {
        setAllowRemoteGain(!!j.allow_remote_gain);
        setSecMsg(j.allow_remote_gain ? "Remote operators may adjust TX gain." : "Remote operators cannot adjust TX gain.");
      } else {
        setSecErr(j.error || "Failed to update TX gain setting");
      }
    } catch (e) { setSecErr("Request failed"); }
  };

  const saveSafetyTimers = async (nextTot, nextDm) => {
    setSecErr(""); setSecMsg("");
    const totVal = parseInt(nextTot, 10);
    const dmVal = parseInt(nextDm, 10);
    if (isNaN(totVal) || (totVal !== 0 && (totVal < 10 || totVal > 3600))) {
      setSecErr("Max TX timeout must be 0 (off) or 10–3600 seconds.");
      return;
    }
    if (isNaN(dmVal) || (dmVal !== 0 && (dmVal < 5 || dmVal > 180))) {
      setSecErr("Session deadman timeout must be 0 (LAN off) or 5–180 seconds.");
      return;
    }
    setSafetyBusy(true);
    try {
      const r = await fetch(apiBase + "/api/admin/tx_rf", {
        method: "POST",
        credentials: "same-origin",
        headers: authHdrs(),
        body: JSON.stringify({ max_tx_sec: totVal, deadman_sec: dmVal }),
      });
      const j = await r.json().catch(() => ({}));
      if (r.ok && j.ok) {
        setMaxTxSec(Number(j.max_tx_sec));
        setDeadmanSec(Number(j.deadman_sec));
        setCustomTot(String(j.max_tx_sec));
        setCustomDm(String(j.deadman_sec));
        setSecMsg(`TX safety timers saved (Max TX: ${j.max_tx_sec ? j.max_tx_sec + "s" : "Off"} · Session deadman: ${j.deadman_sec ? j.deadman_sec + "s" : "Off on LAN / 15s remote"}).`);
        loadAccessLog();
      } else {
        setSecErr(j.error || "Failed to update TX safety timers");
      }
    } catch (e) { setSecErr("Request failed"); } finally { setSafetyBusy(false); }
  };

  const copyRtmpKey = () => {
    if (!rtmpKey) return;
    if (navigator.clipboard && navigator.clipboard.writeText) {
      navigator.clipboard.writeText(rtmpKey).catch(() => {});
    }
    setRtmpCopied(true);
    setTimeout(() => setRtmpCopied(false), 1800);
  };

  const generateRtmpKey = async () => {
    setSecErr(""); setSecMsg("");
    setRtmpBusy(true);
    try {
      const r = await fetch(apiBase + "/api/admin/tx_rf", {
        method: "POST",
        credentials: "same-origin",
        headers: authHdrs(),
        body: JSON.stringify({ rtmp_key_generate: true }),
      });
      const j = await r.json().catch(() => ({}));
      if (r.ok && j.ok && j.rtmp_key) {
        setRtmpKey(String(j.rtmp_key));
        setRtmpKeyWeak(!!j.rtmp_key_weak);
        setRtmpKeyReason(j.rtmp_key_reason || "");
        setRtmpKeyGen(true);
        setWeakKeyPopup(null);
        try { sessionStorage.removeItem("dvbt_weak_key_dismissed"); } catch (e) {}
        setSecMsg(`Generated new random OBS RTMP stream key (${j.rtmp_key}). Update OBS Studio with the new key.`);
        loadAccessLog();
      } else {
        setSecErr(j.error || "Failed to generate OBS stream key");
      }
    } catch (e) { setSecErr("Request failed"); } finally { setRtmpBusy(false); }
  };

  const saveRtmpKey = async (forceWeak = false) => {
    setSecErr(""); setSecMsg("");
    const cleaned = (rtmpKey || "").replace(/[^A-Za-z0-9_-]/g, "").slice(0, 32);
    if (!cleaned) { setSecErr("OBS stream key must use letters, digits, _ or -."); return; }
    setRtmpBusy(true);
    try {
      const payload = forceWeak ? { rtmp_key: cleaned, force_weak: true } : { rtmp_key: cleaned };
      const r = await fetch(apiBase + "/api/admin/tx_rf", {
        method: "POST",
        credentials: "same-origin",
        headers: authHdrs(),
        body: JSON.stringify(payload),
      });
      const j = await r.json().catch(() => ({}));
      if (!r.ok && j.weak_key) {
        setWeakKeyPopup({
          candidate: cleaned,
          code: j.rtmp_key_code || "weak",
          reason: j.rtmp_key_reason || j.error || "Streaming key is too weak and vulnerable to brute-force attacks.",
        });
        loadAccessLog();
      } else if (r.ok && j.ok) {
        setRtmpKey(j.rtmp_key || cleaned);
        setRtmpKeyWeak(!!j.rtmp_key_weak);
        setRtmpKeyReason(j.rtmp_key_reason || "");
        setRtmpKeyGen(!!j.rtmp_key_generated);
        setWeakKeyPopup(null);
        if (!j.rtmp_key_weak) {
          try { sessionStorage.removeItem("dvbt_weak_key_dismissed"); } catch (e) {}
        }
        setSecMsg(j.rtmp_key_weak
          ? `Saved weak OBS RTMP stream key (override active — replace with a random key when possible).`
          : `OBS RTMP stream key updated (rtmp://${window.location.hostname}:1935/live · Key: ${j.rtmp_key || cleaned}).`);
        loadAccessLog();
      } else {
        setSecErr(j.error || "Failed to update OBS stream key");
      }
    } catch (e) { setSecErr("Request failed"); } finally { setRtmpBusy(false); }
  };

  const toggleRegister = async (nextVal) => {
    setSecErr(""); setSecMsg("");
    try {
      const r = await fetch(apiBase + "/api/auth/register_toggle", {
        method: "POST",
        credentials: "same-origin",
        headers: authHdrs(),
        body: JSON.stringify({ allow_register: nextVal }),
      });
      const j = await r.json().catch(() => ({}));
      if (r.ok && j.ok) {
        setAllowReg(!!j.allow_register);
        setSecMsg(j.allow_register ? "Public account registration enabled (requires admin approval)." : "Public account registration closed.");
        if (onAuthChanged) onAuthChanged({});
      } else {
        setSecErr(j.error || "Failed to update registration setting");
      }
    } catch (e) { setSecErr("Request failed"); }
  };

  const reviewUser = async (username, action, role) => {
    setSecErr(""); setSecMsg("");
    try {
      const r = await fetch(apiBase + "/api/auth/users/review", {
        method: "POST",
        credentials: "same-origin",
        headers: authHdrs(),
        body: JSON.stringify({ username, action, role: role || "viewer" }),
      });
      const j = await r.json().catch(() => ({}));
      if (!r.ok || !j.ok) {
        setSecErr(j.error || "Action failed");
      } else {
        setSecMsg(`Updated account "${username}" (${action}${role ? ": " + role : ""}).`);
        await loadUsers();
        if (onAuthChanged) onAuthChanged({});
      }
    } catch (e) { setSecErr("Request failed"); }
  };

  const submitCallsignChange = async (e) => {
    e.preventDefault();
    setReqCallErr(""); setReqCallMsg("");
    const cs = reqCall.trim().toUpperCase();
    if (cs.length < 3) { setReqCallErr("Enter a valid amateur radio callsign (e.g. W7ABC)."); return; }
    setReqCallBusy(true);
    try {
      const r = await fetch(apiBase + "/api/auth/callsign_request", {
        method: "POST",
        credentials: "same-origin",
        headers: authHdrs(),
        body: JSON.stringify({ callsign: cs }),
      });
      const j = await r.json().catch(() => ({}));
      if (!r.ok || !j.ok) {
        setReqCallErr(j.error || "Failed to submit callsign change request");
      } else {
        setReqCallMsg(j.message || "Callsign change request submitted for admin review.");
        setReqCall("");
        if (onAuthChanged) onAuthChanged({});
      }
    } catch (ex) {
      setReqCallErr("Request failed");
    } finally {
      setReqCallBusy(false);
    }
  };

  const saveNetLock = async (patch) => {
    setNlBusy(true); setNlMsg("");
    const next = { ...netLock, ...patch };
    try {
      const r = await fetch(apiBase + "/api/admin/net_lock", {
        method: "POST",
        credentials: "same-origin",
        headers: authHdrs(),
        body: JSON.stringify({
          manual: !!next.manual,
          sched_enabled: !!next.sched_enabled,
          day: Number(next.day),
          start_min: Number(next.start_min),
          end_min: Number(next.end_min),
          tz_offset_min: Number(next.tz_offset_min),
        }),
      });
      const j = await r.json().catch(() => ({}));
      if (r.ok && j.ok) {
        setNetLock({
          loaded: true,
          active: !!j.active,
          manual: !!j.manual,
          sched_enabled: !!j.sched_enabled,
          day: Number(j.day),
          start_min: Number(j.start_min),
          end_min: Number(j.end_min),
          tz_offset_min: Number(j.tz_offset_min),
        });
        setNlMsg(j.active ? "Net-time RX lock is active." : "Net-time RX lock settings saved.");
        loadAccessLog();
      } else {
        setNlMsg(j.error || "Failed to save net lock");
      }
    } catch (e) { setNlMsg("Request failed"); } finally { setNlBusy(false); }
  };

  const saveNtp = async (syncNow = true) => {
    setNtpBusy(true); setNtpMsg(""); setNtpErr("");
    try {
      const r = await fetch(apiBase + "/api/admin/ntp", {
        method: "POST",
        credentials: "same-origin",
        headers: authHdrs(),
        body: JSON.stringify({
          enabled: !!ntpCfg.enabled,
          server: (ntpCfg.server || "pool.ntp.org").trim(),
          sync_now: !!syncNow,
        }),
      });
      const j = await r.json().catch(() => ({}));
      if (!r.ok || !j.ok) {
        setNtpErr(j.error || "Failed to update NTP settings");
      } else {
        setNtpCfg({
          loaded: true,
          enabled: j.enabled !== false,
          server: j.server || "pool.ntp.org",
          synced: !!j.synced,
          last_sync: Number(j.last_sync || 0),
          device_time: Number(j.device_time || 0),
          status: j.status || "",
          dns_servers: j.dns_servers || "",
          has_gateway: j.has_gateway !== false,
          gateway: j.gateway || "",
        });
        setNtpMsg(j.status || "NTP settings saved.");
        loadAccessLog();
      }
    } catch (e) { setNtpErr("Request failed"); } finally { setNtpBusy(false); }
  };

  const syncFromBrowserClock = async () => {
    setNtpBusy(true); setNtpMsg(""); setNtpErr("");
    try {
      const r = await fetch(apiBase + "/api/admin/ntp", {
        method: "POST",
        credentials: "same-origin",
        headers: authHdrs(),
        body: JSON.stringify({ set_epoch: Math.floor(Date.now() / 1000) }),
      });
      const j = await r.json().catch(() => ({}));
      if (!r.ok || !j.ok) {
        setNtpErr(j.error || "Failed to set device time");
      } else {
        setNtpCfg({
          loaded: true,
          enabled: j.enabled !== false,
          server: j.server || "pool.ntp.org",
          synced: !!j.synced,
          last_sync: Number(j.last_sync || 0),
          device_time: Number(j.device_time || 0),
          status: j.status || "",
          dns_servers: j.dns_servers || "",
          has_gateway: j.has_gateway !== false,
          gateway: j.gateway || "",
        });
        setNtpMsg(j.status || "Device clock synced from browser.");
        loadAccessLog();
      }
    } catch (e) { setNtpErr("Request failed"); } finally { setNtpBusy(false); }
  };

  const clearAccessLog = async () => {
    if (!hasApi || !isAdmin) return;
    setLogBusy(true);
    try {
      await fetch(apiBase + "/api/admin/access_log/clear", {
        method: "POST",
        credentials: "same-origin",
        headers: authHdrs(),
        body: "{}",
      });
      await loadAccessLog();
    } catch (e) {} finally { setLogBusy(false); }
  };

  const fmtMin = (m) => `${String(Math.floor(m / 60) % 24).padStart(2, "0")}:${String(m % 60).padStart(2, "0")}`;
  const parseHHMM = (s, fb) => {
    const m = /^(\d{1,2}):(\d{2})$/.exec(s || "");
    if (!m) return fb;
    return Math.min(23, Number(m[1])) * 60 + Math.min(59, Number(m[2]));
  };
  const startupOptions = [];
  if (canTx) startupOptions.push({ v: "dvbt_webcam", l: "DVB-T Webcam" });
  startupOptions.push({ v: "dvbt_rx", l: "DVB-T Receiver" });
  if (canTx && !hideTxPage) startupOptions.push({ v: "dvbt_tx", l: "DVB-T Transmitter" });
  if (canMaia) startupOptions.push({ v: "maiasdr", l: "Maia SDR" });
  startupOptions.push({ v: "docs", l: "Documentation" });

  const confirmGrantRole = (u, action, nextRole) => {
    if (nextRole === "admin") {
      if (!window.confirm(`Grant protected Admin role to "${u.username}" (${u.callsign || "no callsign"})? Admin accounts have full control and cannot be deleted or demoted from the web UI.`)) return;
    }
    reviewUser(u.username, action, nextRole);
  };

  const confirmDeleteAccount = (u, action = "delete") => {
    const label = action === "reject" ? "Reject and remove pending request" : "Delete account";
    const info = [u.callsign, u.note].filter(Boolean).join(" · ");
    if (!window.confirm(`${label} "${u.username}"${info ? ` (${info})` : ""}? This action cannot be undone.`)) return;
    reviewUser(u.username, action);
  };

  const previewCall = (callsign.trim().toUpperCase() || operator.callsign || "SWL-Anonymous");

  return (
    <div className="page">
      <div className="datv-head">
        <div className="datv-title">
          <h1>{firstRun ? "Initial Station Setup" : "Operator"}</h1>
          <span className="datv-sub mono">
            {firstRun
              ? "Enter your station identity to get started"
              : "Station identity and account settings"}
          </span>
        </div>
      </div>

      <div className="grid-12">
        {(firstRun || isAdmin) && (
        <Card
          title={firstRun ? "Station Setup" : "Operator profile"}
          sub={firstRun ? "Saved on the device and applied to DVB-T TX" : "Edit station details"}
          className="span-7"
        >
          <div className="form-grid">
            <Field label="Callsign" hint="Used for DVB-T repeater SDT callsign overlay &amp; station ID · no &quot;/&quot;">
              <TextInput value={callsign} onChange={(v) => setCallsign(v.toUpperCase().replace(/\//g, ''))} placeholder="e.g. W7ABC" />
            </Field>
            <Field label="Operator name" hint="Optional · shown in the sidebar">
              <TextInput value={name} onChange={setName} mono={false} placeholder="e.g. First Name" />
            </Field>
            <div style={{ gridColumn: "1 / -1" }}>
              <Field label="Grid locator" hint="Optional · Maidenhead grid square, e.g. CN87">
                <TextInput value={locator} onChange={setLocator} placeholder="e.g. CN87" />
              </Field>
            </div>
          </div>
          <div className="ab-btns" style={{ marginTop: 20, flexWrap: "wrap" }}>
            <button className="btn primary" disabled={!dirty || saving} onClick={save}>
              {saving ? "Saving..." : saved ? "Saved" : (firstRun ? "Save & Launch Dashboard" : "Save changes")}
            </button>
            {firstRun ? (
              <button className="btn ghost" disabled={saving} onClick={skipSwl}>Skip (Receive Only / SWL)</button>
            ) : (
              <button className="btn ghost" disabled={!dirty || saving} onClick={reset}>Reset</button>
            )}
          </div>
          {errMsg && (
            <div style={{ marginTop: 12 }}>
              <Pill tone="warn" dot>{errMsg}</Pill>
            </div>
          )}
        </Card>
        )}

        <Card title="Station Identity &amp; Saved Presets" sub="Synced with SDR" className={(firstRun || isAdmin) ? "span-5" : "span-12"}>
          <div className="op-card" style={{ marginBottom: 16 }}>
            <div className="op-avatar"><Icon name="user" size={28} /></div>
            <div className="op-id">
              <b>{name.trim() || operator.name || "DVB-T Station"}</b>
              <span className="mono">{previewCall}</span>
              <span className="mono dim">Locator {locator.trim() || operator.locator || "—"}</span>
            </div>
          </div>
          <table className="kv-tbl" style={{ width: "100%", fontSize: "0.82rem" }}>
            <tbody>
              <tr>
                <td className="dim">RX Presets</td>
                <td className="mono">
                  {sdrPresets.rx.length
                    ? sdrPresets.rx.slice(0, 3).map((p) => `${Number(p.freq_mhz).toFixed(3)} MHz (${p.bw_mhz}M)`).join(" · ")
                    : "None saved yet — add pills in Receiver"}
                </td>
              </tr>
              <tr>
                <td className="dim">TX Presets</td>
                <td className="mono">
                  {sdrPresets.tx.length
                    ? sdrPresets.tx.slice(0, 3).map((p) => `${Number(p.freq_mhz).toFixed(3)} MHz (${p.bw_mhz}M)`).join(" · ")
                    : "None saved yet — add pills in Transmitter / Webcam"}
                </td>
              </tr>
              <tr><td className="dim">RF Safety</td><td className="mono">TX boots muted (−89 dB, LO off)</td></tr>
              {isAdmin && rtmpKey && (
                <tr>
                  <td className="dim">OBS RTMP Key</td>
                  <td className="mono" style={{ display: "flex", alignItems: "center", gap: 6, flexWrap: "wrap" }}>
                    <code style={{ wordBreak: "break-all" }}>{rtmpKey}</code>
                    <button type="button" className="btn ghost" style={{ padding: "2px 8px", fontSize: "0.72rem" }} onClick={copyRtmpKey}>
                      {rtmpCopied ? "Copied!" : "Copy"}
                    </button>
                    <Pill tone={rtmpKeyWeak ? "bad" : "ok"}>{rtmpKeyWeak ? "Weak" : (rtmpKeyGen ? "Auto-Generated" : "Strong")}</Pill>
                  </td>
                </tr>
              )}
            </tbody>
          </table>
        </Card>

        {(firstRun || canTx) && (
          <Card
            title={firstRun ? "Initial Frequency Presets (Optional)" : "Saved Frequency Preset Pills"}
            sub="Saved to this SDR (/boot/dvbt/presets.json) and mirrored to your browser & desktop dvbt-cam"
            className="span-12"
          >
            {sdrPresets.rx.length === 0 && sdrPresets.tx.length === 0 && (browserPresets.rx.length > 0 || browserPresets.tx.length > 0) && (
              <div style={{ display: "flex", alignItems: "center", justifyContent: "space-between", gap: 10, flexWrap: "wrap", padding: "10px 12px", marginBottom: 14, borderRadius: 8, background: "rgba(245,179,1,0.10)", border: "1px solid rgba(245,179,1,0.35)" }}>
                <span className="mono" style={{ fontSize: "0.8rem" }}>
                  Found {browserPresets.rx.length} RX and {browserPresets.tx.length} TX preset(s) cached in this browser from a previous session.
                </span>
                <button type="button" className="btn primary" disabled={presetBusy} onClick={importBrowserPresets}>
                  Import Browser Presets to This SDR
                </button>
              </div>
            )}

            <div className="form-grid" style={{ gap: 18 }}>
              <div>
                <div style={{ fontWeight: 600, fontSize: "0.84rem", marginBottom: 8 }}>RX Preset Pills</div>
                <div style={{ display: "flex", gap: 6, flexWrap: "wrap", marginBottom: 10, minHeight: 28 }}>
                  {sdrPresets.rx.length === 0 ? (
                    <span className="mono dim" style={{ fontSize: "0.78rem" }}>No RX presets yet</span>
                  ) : sdrPresets.rx.map((p, idx) => (
                    <span key={`rx-${idx}-${p.freq_mhz}`} style={{ display: "inline-flex", alignItems: "center", gap: 6, padding: "4px 10px", borderRadius: 999, background: "var(--inset)", border: "1px solid var(--border)", fontSize: "0.78rem" }}>
                      <span className="mono" title={`${Number(p.freq_mhz).toFixed(3)} MHz · ${p.bw_mhz}M · FEC ${p.fec_rate}`}>
                        {p.label} ({Number(p.freq_mhz).toFixed(2)}M · {p.bw_mhz}M)
                      </span>
                      <button type="button" onClick={() => delRxPreset(idx)} disabled={presetBusy} style={{ background: "none", border: "none", color: "var(--dim)", cursor: "pointer", padding: "0 2px", fontWeight: 700 }} title="Delete RX preset">×</button>
                    </span>
                  ))}
                </div>
                <div style={{ display: "flex", gap: 6, flexWrap: "wrap", alignItems: "center" }}>
                  <input className="inp mono" type="number" step="0.001" min="70" max="6000" placeholder="MHz (70–6000)" value={rxFreqIn} onChange={(e) => setRxFreqIn(e.target.value)} style={{ width: 132 }} />
                  <select className="inp" value={rxBwIn} onChange={(e) => setRxBwIn(e.target.value)} style={{ width: 88 }}>
                    <option value="2">2 MHz</option>
                    <option value="4">4 MHz</option>
                    <option value="6">6 MHz</option>
                    <option value="7">7 MHz</option>
                    <option value="8">8 MHz</option>
                  </select>
                  <select className="inp" value={rxFecIn} onChange={(e) => setRxFecIn(e.target.value)} style={{ width: 82 }}>
                    <option value="1/2">FEC 1/2</option>
                    <option value="2/3">FEC 2/3</option>
                  </select>
                  <select className="inp" value={rxGiIn} onChange={(e) => setRxGiIn(e.target.value)} style={{ width: 88 }}>
                    <option value="0">GI 1/32</option>
                    <option value="1">GI 1/16</option>
                    <option value="2">GI 1/8</option>
                    <option value="3">GI 1/4</option>
                  </select>
                  <input className="inp" type="text" maxLength={47} placeholder="Optional name" value={rxLblIn} onChange={(e) => setRxLblIn(e.target.value)} style={{ flex: 1, minWidth: 120 }} />
                  <button type="button" className="btn" disabled={presetBusy} onClick={addRxPreset}>+ Add RX</button>
                </div>
              </div>

              <div>
                <div style={{ fontWeight: 600, fontSize: "0.84rem", marginBottom: 8 }}>TX / Webcam Preset Pills</div>
                <div style={{ display: "flex", gap: 6, flexWrap: "wrap", marginBottom: 10, minHeight: 28 }}>
                  {sdrPresets.tx.length === 0 ? (
                    <span className="mono dim" style={{ fontSize: "0.78rem" }}>No TX presets yet</span>
                  ) : sdrPresets.tx.map((p, idx) => (
                    <span key={`tx-${idx}-${p.freq_mhz}`} style={{ display: "inline-flex", alignItems: "center", gap: 6, padding: "4px 10px", borderRadius: 999, background: "var(--inset)", border: "1px solid var(--border)", fontSize: "0.78rem" }}>
                      <span className="mono" title={`${Number(p.freq_mhz).toFixed(3)} MHz · ${p.bw_mhz}M · ${p.modulation || "QPSK"} · FEC ${p.fec_rate}`}>
                        {p.label} ({Number(p.freq_mhz).toFixed(2)}M · {p.bw_mhz}M)
                      </span>
                      <button type="button" onClick={() => delTxPreset(idx)} disabled={presetBusy} style={{ background: "none", border: "none", color: "var(--dim)", cursor: "pointer", padding: "0 2px", fontWeight: 700 }} title="Delete TX preset">×</button>
                    </span>
                  ))}
                </div>
                <div style={{ display: "flex", gap: 6, flexWrap: "wrap", alignItems: "center" }}>
                  <input className="inp mono" type="number" step="0.001" min="70" max="6000" placeholder="MHz (70–6000)" value={txFreqIn} onChange={(e) => setTxFreqIn(e.target.value)} style={{ width: 132 }} />
                  <select className="inp" value={txBwIn} onChange={(e) => setTxBwIn(e.target.value)} style={{ width: 88 }}>
                    <option value="1">1 MHz</option>
                    <option value="1.7">1.7 MHz</option>
                    <option value="2">2 MHz</option>
                    <option value="3">3 MHz</option>
                    <option value="4">4 MHz</option>
                    <option value="5">5 MHz</option>
                    <option value="6">6 MHz</option>
                    <option value="7">7 MHz</option>
                    <option value="8">8 MHz</option>
                  </select>
                  <select className="inp" value={txModIn} onChange={(e) => setTxModIn(e.target.value)} style={{ width: 88 }}>
                    <option value="QPSK">QPSK</option>
                    <option value="16QAM">16-QAM</option>
                    <option value="64QAM">64-QAM</option>
                  </select>
                  <select className="inp" value={txFecIn} onChange={(e) => setTxFecIn(e.target.value)} style={{ width: 82 }}>
                    <option value="1/2">FEC 1/2</option>
                    <option value="2/3">FEC 2/3</option>
                    <option value="3/4">FEC 3/4</option>
                    <option value="5/6">FEC 5/6</option>
                    <option value="7/8">FEC 7/8</option>
                  </select>
                  <select className="inp" value={txGiIn} onChange={(e) => setTxGiIn(e.target.value)} style={{ width: 88 }}>
                    <option value="0">GI 1/32</option>
                    <option value="1">GI 1/16</option>
                    <option value="2">GI 1/8</option>
                    <option value="3">GI 1/4</option>
                  </select>
                  <input className="inp" type="text" maxLength={47} placeholder="Optional name" value={txLblIn} onChange={(e) => setTxLblIn(e.target.value)} style={{ flex: 1, minWidth: 120 }} />
                  <button type="button" className="btn" disabled={presetBusy} onClick={addTxPreset}>+ Add TX</button>
                </div>
              </div>
            </div>

            {presetMsg && <div style={{ marginTop: 10 }}><Pill tone="ok" dot>{presetMsg}</Pill></div>}
            {presetErr && <div style={{ marginTop: 10 }}><Pill tone="warn" dot>{presetErr}</Pill></div>}
          </Card>
        )}

        {!firstRun && onStartupAppChange && (
          <Card title="Startup App" sub="Page opened automatically when visiting the main URL" className="span-12">
            <div style={{ display: "flex", alignItems: "flex-end", gap: 12, flexWrap: "wrap" }}>
              <Field label="Default page on load" hint="Saved in this browser">
                <select
                  className="inp"
                  style={{ width: "auto", minWidth: 220 }}
                  value={startupOptions.some(o => o.v === startupApp) ? startupApp : (canTx ? "dvbt_webcam" : "dvbt_rx")}
                  onChange={(e) => onStartupAppChange(e.target.value)}
                >
                  {startupOptions.map(o => <option key={o.v} value={o.v}>{o.l}</option>)}
                </select>
              </Field>
            </div>
          </Card>
        )}

        {!firstRun && hasApi && !isAdmin && (
          <Card title="My Account &amp; Verified Callsign" sub="Your callsign is locked to your verified account identity" className="span-12">
            <div style={{ display: "flex", alignItems: "center", gap: 10, flexWrap: "wrap", marginBottom: 14 }}>
              <Pill tone="ok" dot>Signed in as {auth && auth.username} ({auth && auth.role})</Pill>
              <Pill tone="ok" dot>Verified Callsign: {(auth && auth.callsign) || "—"} (Locked)</Pill>
              {auth && auth.pendingCallsign && (
                <Pill tone="warn" dot>Pending Admin Review: {auth.callsign || "—"} &rarr; {auth.pendingCallsign}</Pill>
              )}
            </div>
            <form onSubmit={submitCallsignChange} style={{ display: "flex", gap: 10, alignItems: "flex-end", flexWrap: "wrap" }}>
              <Field label="Request Callsign Change" hint="Stays locked at your current callsign until an administrator approves">
                <input
                  type="text"
                  className="inp"
                  value={reqCall}
                  onChange={(e) => setReqCall(e.target.value.toUpperCase())}
                  placeholder="e.g. W7XYZ"
                  maxLength={12}
                />
              </Field>
              <button type="submit" className="btn primary" disabled={reqCallBusy} style={{ marginBottom: 2 }}>
                {reqCallBusy ? "Submitting..." : "Request Callsign Review"}
              </button>
            </form>
            {reqCallMsg && <div style={{ marginTop: 10 }}><Pill tone="ok" dot>{reqCallMsg}</Pill></div>}
            {reqCallErr && <div style={{ marginTop: 10 }}><Pill tone="warn" dot>{reqCallErr}</Pill></div>}
          </Card>
        )}

        {!firstRun && hasApi && isAdmin && (
          <Card
            title="Access Control &amp; Account Review"
            sub="Manage login credentials, registration requests, callsign reviews, and user roles"
            className="span-12"
          >
            <div style={{ display: "flex", alignItems: "center", gap: 10, marginBottom: 14, flexWrap: "wrap" }}>
              <Pill tone={auth && auth.enabled ? "ok" : "warn"} dot>
                {auth && auth.enabled ? `Password Protected (user: ${auth.username || "admin"} · ${auth.role || "admin"})` : "Open (LAN Only — Remote / Cloudflare Access Locked)"}
              </Pill>
            </div>
            <div className="form-grid">
              <Field label="Admin Username" hint="3–24 chars (letters, digits, _, -, .)">
                <TextInput value={secUser} onChange={setSecUser} placeholder="admin" />
              </Field>
              {auth && auth.enabled && (
                <Field label="Current Password" hint="Required to change password or disable protection">
                  <input type="password" className="inp" value={secCurPw} onChange={(e) => setSecCurPw(e.target.value)} placeholder="Current password" autoComplete="current-password" />
                </Field>
              )}
              <Field label="New Password" hint="8+ chars with uppercase, lowercase, and a number">
                <input type="password" className="inp" value={secNewPw} onChange={(e) => setSecNewPw(e.target.value)} placeholder="New password" autoComplete="new-password" />
              </Field>
              <Field label="Confirm Password">
                <input type="password" className="inp" value={secConfPw} onChange={(e) => setSecConfPw(e.target.value)} placeholder="Repeat new password" autoComplete="new-password" />
              </Field>
            </div>
            <div className="ab-btns" style={{ marginTop: 16, flexWrap: "wrap", alignItems: "center" }}>
              <button className="btn primary" disabled={secBusy} onClick={() => saveSecurity(true)}>
                {secBusy ? "Saving..." : (auth && auth.enabled ? "Update Admin Password" : "Enable Password Protection")}
              </button>
              {auth && auth.enabled && !auth.viaCf && (
                <button className="btn ghost" disabled={secBusy} onClick={() => saveSecurity(false)}>
                  Disable Password Protection
                </button>
              )}
              {auth && auth.enabled && (
                <label style={{ display: "inline-flex", alignItems: "center", gap: 8, marginLeft: 8, fontSize: "0.84rem", cursor: "pointer" }}>
                  <input type="checkbox" checked={allowReg} onChange={(e) => toggleRegister(e.target.checked)} />
                  Allow Public Account Registration (Requires Admin Review)
                </label>
              )}
              <label style={{ display: "inline-flex", alignItems: "center", gap: 8, marginLeft: 8, fontSize: "0.84rem", cursor: "pointer" }}>
                <input type="checkbox" checked={allowRemoteGain} onChange={(e) => toggleRemoteGain(e.target.checked)} />
                Allow Remote Operators to Adjust TX Gain
              </label>
            </div>
            <div style={{ display: "flex", gap: 10, alignItems: "flex-end", marginTop: 14, flexWrap: "wrap" }}>
              <div style={{ flex: "1 1 240px", maxWidth: 340 }}>
                <div className="field-label" style={{ marginBottom: 4, display: "flex", alignItems: "center", gap: 8 }}>
                  <span>OBS Local RTMP Stream Key</span>
                  {rtmpKey && (
                    <Pill tone={rtmpKeyWeak ? "bad" : "ok"} dot>
                      {rtmpKeyWeak ? "Weak — Brute-Force Risk" : "Strong"}
                    </Pill>
                  )}
                </div>
                <input
                  className="input mono"
                  value={rtmpKey}
                  onChange={(e) => setRtmpKey(e.target.value.replace(/[^A-Za-z0-9_-]/g, "").slice(0, 32))}
                  placeholder="20-char random stream key"
                />
              </div>
              <button type="button" className="btn ghost" disabled={rtmpBusy} onClick={() => saveRtmpKey(false)}>
                {rtmpBusy ? "Saving..." : "Save OBS Key"}
              </button>
              <button type="button" className="btn primary" disabled={rtmpBusy} onClick={generateRtmpKey} title="Generate a cryptographically random 20-character key on the SDR">
                Generate Random Key
              </button>
              <button type="button" className="btn ghost" disabled={!rtmpKey} onClick={copyRtmpKey}>
                {rtmpCopied ? "Copied!" : "Copy"}
              </button>
              <span className="mono dim" style={{ fontSize: "0.78rem", paddingBottom: 8 }}>
                rtmp://{window.location.hostname}:1935/live · Key: {rtmpKey || "—"}
              </span>
            </div>
            {rtmpKeyWeak && rtmpKeyReason && (
              <div style={{ marginTop: 10, padding: "8px 12px", borderRadius: 8, background: "rgba(255,90,90,0.10)", border: "1px solid rgba(255,90,90,0.35)", fontSize: "0.8rem", lineHeight: 1.45 }}>
                <b style={{ color: "var(--bad)" }}>Weak stream key warning:</b> {rtmpKeyReason}
              </div>
            )}
            <div style={{ display: "flex", gap: 12, alignItems: "flex-end", marginTop: 14, flexWrap: "wrap", paddingTop: 14, borderTop: "1px solid var(--border)" }}>
              <div style={{ flex: "1 1 200px", maxWidth: 260 }}>
                <div className="field-label" style={{ marginBottom: 4 }}>Max TX Time-Out Timer (TOT)</div>
                <select
                  className="inp"
                  value={[0, 60, 120, 180, 300, 600].includes(maxTxSec) ? String(maxTxSec) : "custom"}
                  onChange={(e) => {
                    if (e.target.value === "custom") { setMaxTxSec(-1); return; }
                    saveSafetyTimers(e.target.value, deadmanSec < 0 ? customDm : deadmanSec);
                  }}
                >
                  <option value="180">3 minutes (180 s · Recommended)</option>
                  <option value="300">5 minutes (300 s)</option>
                  <option value="60">1 minute (60 s)</option>
                  <option value="120">2 minutes (120 s)</option>
                  <option value="600">10 minutes (600 s)</option>
                  <option value="0">Off (Unlimited)</option>
                  <option value="custom">Custom (seconds)...</option>
                </select>
                {![0, 60, 120, 180, 300, 600].includes(maxTxSec) && (
                  <div style={{ display: "flex", gap: 6, marginTop: 6 }}>
                    <input className="inp mono" type="number" min="10" max="3600" value={customTot} onChange={(e) => setCustomTot(e.target.value)} placeholder="10–3600 s" />
                    <button type="button" className="btn ghost" disabled={safetyBusy} onClick={() => saveSafetyTimers(customTot, deadmanSec < 0 ? customDm : deadmanSec)}>Set</button>
                  </div>
                )}
              </div>
              <div style={{ flex: "1 1 200px", maxWidth: 260 }}>
                <div className="field-label" style={{ marginBottom: 4 }}>Browser / Session Drop Deadman</div>
                <select
                  className="inp"
                  value={[0, 10, 15, 30, 60, 180].includes(deadmanSec) ? String(deadmanSec) : "custom"}
                  onChange={(e) => {
                    if (e.target.value === "custom") { setDeadmanSec(-1); return; }
                    saveSafetyTimers(maxTxSec < 0 ? customTot : maxTxSec, e.target.value);
                  }}
                >
                  <option value="15">15 seconds (Default)</option>
                  <option value="10">10 seconds</option>
                  <option value="30">30 seconds</option>
                  <option value="60">60 seconds</option>
                  <option value="180">3 minutes (180 s)</option>
                  <option value="0">Off on LAN (15 s remote min)</option>
                  <option value="custom">Custom (5–180 s)...</option>
                </select>
                {![0, 10, 15, 30, 60, 180].includes(deadmanSec) && (
                  <div style={{ display: "flex", gap: 6, marginTop: 6 }}>
                    <input className="inp mono" type="number" min="5" max="180" value={customDm} onChange={(e) => setCustomDm(e.target.value)} placeholder="5–180 s" />
                    <button type="button" className="btn ghost" disabled={safetyBusy} onClick={() => saveSafetyTimers(maxTxSec < 0 ? customTot : maxTxSec, customDm)}>Set</button>
                  </div>
                )}
              </div>
              <span className="mono dim" style={{ fontSize: "0.76rem", paddingBottom: 8, flex: "1 1 220px" }}>
                Drops &amp; disarms TX automatically if the control browser/app disconnects past the deadman timer or exceeds the max TX timer.
              </span>
            </div>
            {secMsg && <div style={{ marginTop: 12 }}><Pill tone="ok" dot>{secMsg}</Pill></div>}
            {secErr && <div style={{ marginTop: 12 }}><Pill tone="warn" dot>{secErr}</Pill></div>}

            {auth && auth.enabled && (
              <div style={{ marginTop: 22, paddingTop: 18, borderTop: "1px solid var(--border)" }}>
                <div style={{ display: "flex", justifyContent: "space-between", alignItems: "center", marginBottom: 10 }}>
                  <b style={{ fontSize: "0.88rem" }}>Pending Access Requests ({usersList.filter(u => u.status === "pending").length})</b>
                  <button type="button" className="btn ghost sm" onClick={loadUsers}>Refresh</button>
                </div>
                {usersList.filter(u => u.status === "pending").length === 0 ? (
                  <div className="mono dim" style={{ fontSize: "0.8rem", marginBottom: 16 }}>No pending registration requests.</div>
                ) : (
                  <table className="kv-tbl" style={{ width: "100%", fontSize: "0.82rem", marginBottom: 18 }}>
                    <thead>
                      <tr><th align="left">User</th><th align="left">Callsign</th><th align="left">Name</th><th align="left">Grant Role</th><th align="right">Review</th></tr>
                    </thead>
                    <tbody>
                      {usersList.filter(u => u.status === "pending").map((u) => {
                        const selRole = approveRoles[u.username] || "viewer";
                        return (
                          <tr key={u.username}>
                            <td className="mono"><b>{u.username}</b></td>
                            <td className="mono">{u.callsign || "—"}</td>
                            <td>{u.note || "—"}</td>
                            <td>
                              <select className="inp" style={{ padding: "4px 8px", width: "auto" }} value={selRole} onChange={(e) => setApproveRoles(prev => ({ ...prev, [u.username]: e.target.value }))}>
                                <option value="viewer">Viewer (RX Only)</option>
                                <option value="maia">Maia SDR Viewer (RX + Maia)</option>
                                <option value="operator">Operator (RX + TX + Webcam)</option>
                                <option value="operator_maia">Operator + Maia (RX + TX + Maia)</option>
                                <option value="admin">Admin (Full)</option>
                              </select>
                            </td>
                            <td align="right" style={{ whiteSpace: "nowrap" }}>
                              <button type="button" className="btn primary sm" style={{ marginRight: 6 }} onClick={() => confirmGrantRole(u, "approve", selRole)}>Approve</button>
                              <button type="button" className="btn ghost sm" onClick={() => confirmDeleteAccount(u, "reject")}>Reject</button>
                            </td>
                          </tr>
                        );
                      })}
                    </tbody>
                  </table>
                )}

                {usersList.filter(u => u.pending_callsign).length > 0 && (
                  <div style={{ marginBottom: 18 }}>
                    <b style={{ fontSize: "0.88rem", display: "block", marginBottom: 8 }}>
                      Pending Callsign Change Requests ({usersList.filter(u => u.pending_callsign).length})
                    </b>
                    <table className="kv-tbl" style={{ width: "100%", fontSize: "0.82rem" }}>
                      <thead>
                        <tr><th align="left">User</th><th align="left">Name</th><th align="left">Current</th><th align="left">Requested</th><th align="right">Review</th></tr>
                      </thead>
                      <tbody>
                        {usersList.filter(u => u.pending_callsign).map((u) => (
                          <tr key={u.username + "_cs"}>
                            <td className="mono"><b>{u.username}</b></td>
                            <td>{u.note || "—"}</td>
                            <td className="mono">{u.callsign || "—"}</td>
                            <td className="mono"><b>{u.pending_callsign}</b></td>
                            <td align="right" style={{ whiteSpace: "nowrap" }}>
                              <button type="button" className="btn primary sm" style={{ marginRight: 6 }} onClick={() => reviewUser(u.username, "approve_callsign")}>Approve</button>
                              <button type="button" className="btn ghost sm" onClick={() => reviewUser(u.username, "reject_callsign")}>Reject</button>
                            </td>
                          </tr>
                        ))}
                      </tbody>
                    </table>
                  </div>
                )}

                <b style={{ fontSize: "0.88rem", display: "block", marginBottom: 10 }}>Accounts ({usersList.filter(u => u.status !== "pending").length})</b>
                <table className="kv-tbl" style={{ width: "100%", fontSize: "0.82rem" }}>
                  <thead>
                    <tr><th align="left">User</th><th align="left">Callsign</th><th align="left">Name</th><th align="left">Status</th><th align="left">Role</th><th align="right">Actions</th></tr>
                  </thead>
                  <tbody>
                    {usersList.filter(u => u.status !== "pending").map((u) => (
                      <tr key={u.username}>
                        <td className="mono"><b>{u.username}</b></td>
                        <td className="mono">{u.callsign || "—"}</td>
                        <td>{u.note || "—"}</td>
                        <td><Pill tone={u.status === "active" ? "ok" : "warn"} dot>{u.status}</Pill></td>
                        <td>
                          {u.role === "admin" ? (
                            <Pill tone="ok" dot>Admin (Protected)</Pill>
                          ) : (
                            <select className="inp" style={{ padding: "4px 8px", width: "auto" }} value={u.role} onChange={(e) => confirmGrantRole(u, "role", e.target.value)}>
                              <option value="viewer">Viewer (RX Only)</option>
                              <option value="maia">Maia SDR Viewer (RX + Maia)</option>
                              <option value="operator">Operator (RX + TX + Webcam)</option>
                              <option value="operator_maia">Operator + Maia (RX + TX + Maia)</option>
                              <option value="admin">Admin (Full)</option>
                            </select>
                          )}
                        </td>
                        <td align="right" style={{ whiteSpace: "nowrap" }}>
                          {u.role === "admin" ? (
                            <span className="mono dim" style={{ fontSize: "0.76rem" }}>Protected Admin</span>
                          ) : (
                            <>
                              {u.status === "active" ? (
                                <button type="button" className="btn ghost sm" style={{ marginRight: 6 }} onClick={() => reviewUser(u.username, "disable")}>Disable</button>
                              ) : (
                                <button type="button" className="btn primary sm" style={{ marginRight: 6 }} onClick={() => reviewUser(u.username, "enable")}>Enable</button>
                              )}
                              <button type="button" className="btn ghost sm" onClick={() => confirmDeleteAccount(u, "delete")}>Delete</button>
                            </>
                          )}
                        </td>
                      </tr>
                    ))}
                  </tbody>
                </table>
              </div>
            )}
          </Card>
        )}

        {!firstRun && hasApi && canAdminSdr && (
          <Card
            title="SDR Hardware Mode (DVB-T / External SDR)"
            sub="Disarm DVB-T RX &amp; TX daemons and force FPGA cores to raw I/Q bypass (0x43C30000 = 0, 0x43C40000 = 0) so external SDR software such as OnAir can connect, or re-arm to restore normal DVB-T operation"
            className="span-12"
          >
            <div style={{ display: "flex", alignItems: "center", gap: 12, flexWrap: "wrap", marginBottom: 14 }}>
              <Pill
                tone={sdrMode.disarmed ? "warn" : (sdrMode.armed && sdrMode.hw_clock_ok ? "ok" : "bad")}
                dot
              >
                {!sdrMode.loaded
                  ? "Checking SDR services..."
                  : sdrMode.external_sdr_ready
                    ? "Disarmed — External SDR Ready (Bypass)"
                    : sdrMode.disarmed
                      ? "Disarmed — External SDR Mode"
                      : (sdrMode.armed && !sdrMode.hw_clock_ok)
                        ? "Clock / FIR Drift Detected — Click Re-Arm"
                        : sdrMode.armed
                          ? "DVB-T Armed (RX + TX Active)"
                          : "RX Daemon Stopped — Re-Arm to Restore"}
              </Pill>
              {sdrMode.loaded && (
                <>
                  {(!sdrMode.disarmed && sdrMode.armed && sdrMode.hw_clock_ok) ? (
                    <button
                      type="button"
                      className="btn ghost"
                      style={{ borderColor: "var(--warn)", color: "var(--warn)" }}
                      disabled={sdrBusy}
                      onClick={() => toggleSdrMode(false)}
                    >
                      {sdrBusy ? "Disarming..." : "Disarm DVB-T (Release SDR for External Apps)"}
                    </button>
                  ) : (
                    <>
                      <button
                        type="button"
                        className="btn primary"
                        disabled={sdrBusy}
                        onClick={() => toggleSdrMode(true)}
                      >
                        {sdrBusy ? "Restarting DVB-T..." : "Arm / Restart DVB-T Services"}
                      </button>
                      {!sdrMode.disarmed && (
                        <button
                          type="button"
                          className="btn ghost"
                          style={{ borderColor: "var(--warn)", color: "var(--warn)" }}
                          disabled={sdrBusy}
                          onClick={() => toggleSdrMode(false)}
                        >
                          {sdrBusy ? "Disarming..." : "Disarm All (Force Bypass)"}
                        </button>
                      )}
                    </>
                  )}
                  <button type="button" className="btn ghost sm" disabled={sdrBusy} onClick={loadSdrMode}>
                    Refresh
                  </button>
                </>
              )}
            </div>
            {sdrMode.loaded && (
              <div className="mono dim" style={{ display: "flex", gap: 16, flexWrap: "wrap", fontSize: "0.78rem" }}>
                <span>RX Daemon: <b style={{ color: sdrMode.rx_running ? "var(--ok)" : "var(--warn)" }}>{sdrMode.rx_running ? "Running" : "Stopped"}</b></span>
                <span>TX Modulator: <b style={{ color: sdrMode.disarmed ? "var(--warn)" : (sdrMode.tx_on_air ? "var(--bad)" : "var(--ok)") }}>{sdrMode.disarmed ? "Disarmed" : (sdrMode.tx_on_air ? "On Air" : (sdrMode.tx_inhibit ? "Inhibited" : "Standby (Armed)"))}</b></span>
                {sdrMode.rx_ctrl >= 0 && (
                  <span>FPGA RX (0x43C30000): <b>0x{sdrMode.rx_ctrl.toString(16).toUpperCase()} ({sdrMode.rx_ctrl === 0 ? "Bypass" : "DVB-T"})</b></span>
                )}
                {sdrMode.tx_ctrl >= 0 && (
                  <span>FPGA TX (0x43C40000): <b>0x{sdrMode.tx_ctrl.toString(16).toUpperCase()} ({sdrMode.tx_ctrl === 0 ? "Bypass" : "DVB-T"})</b></span>
                )}
                {!sdrMode.disarmed && sdrMode.hw_tx_fs_hz > 0 && (
                  <span>AD9363A Clock: <b style={{ color: sdrMode.hw_clock_ok ? "var(--ok)" : "var(--bad)" }}>RX {(sdrMode.hw_rx_fs_hz / 1e6).toFixed(3)} / TX {(sdrMode.hw_tx_fs_hz / 1e6).toFixed(3)} MSPS · FIR {sdrMode.hw_rx_fir > 0 || sdrMode.hw_tx_fir > 0 ? "ON" : "Off"}</b></span>
                )}
              </div>
            )}
            {sdrMode.loaded && (sdrMode.rf_mode_live || sdrMode.rf_mode_uboot) && (
              <div style={{ display: "flex", alignItems: "center", gap: 10, flexWrap: "wrap", marginTop: 12, paddingTop: 12, borderTop: "1px solid var(--border)" }}>
                <span className="dim" style={{ fontSize: "0.82rem" }}>AD9363A RF Channels:</span>
                <Pill tone={sdrMode.rf_mode_live === "2r2t" ? "ok" : "warn"} dot>
                  Live: {(sdrMode.rf_mode_live || "?").toUpperCase()}
                </Pill>
                {sdrMode.rf_mode_reboot_pending && (
                  <Pill tone="warn">U-Boot: {(sdrMode.rf_mode_uboot || "").toUpperCase()} (reboot pending)</Pill>
                )}
                {(sdrMode.rf_mode_uboot || sdrMode.rf_mode_live) !== "2r2t" ? (
                  <button type="button" className="btn ghost sm" disabled={sdrBusy} onClick={() => setRfChannelMode("2r2t", true)}>
                    Enable 2R2T (RX2/TX2) &amp; Reboot
                  </button>
                ) : (
                  <button type="button" className="btn ghost sm" disabled={sdrBusy} onClick={() => setRfChannelMode("1r1t", true)}>
                    Switch to 1R1T &amp; Reboot
                  </button>
                )}
                {sdrMode.rf_mode_reboot_pending && (
                  <button type="button" className="btn primary sm" disabled={sdrBusy} onClick={() => setRfChannelMode("", true)}>
                    Reboot Now
                  </button>
                )}
              </div>
            )}
            {sdrMsg && <div style={{ marginTop: 10 }}><Pill tone="ok" dot>{sdrMsg}</Pill></div>}
            {sdrErr && <div style={{ marginTop: 10 }}><Pill tone="bad" dot>{sdrErr}</Pill></div>}
          </Card>
        )}

        {!firstRun && hasApi && isAdmin && (
          <Card title="Net Time RX Frequency Lock" sub="Restrict RX frequency changes to administrators during net times" className="span-12">
            <div style={{ display: "flex", alignItems: "center", gap: 12, flexWrap: "wrap", marginBottom: 14 }}>
              <Pill tone={netLock.active ? "warn" : "ok"} dot>
                {netLock.active ? "Net Lock Active (Non-Admin RX Tuning Blocked)" : "Net Lock Inactive"}
              </Pill>
              <button
                type="button"
                className={`btn ${netLock.manual ? "primary" : "ghost"}`}
                disabled={nlBusy}
                onClick={() => saveNetLock({ manual: !netLock.manual })}
              >
                {netLock.manual ? "Disable Manual Net Lock" : "Enable Manual Net Lock Now"}
              </button>
            </div>
            <div style={{ display: "flex", gap: 12, flexWrap: "wrap", alignItems: "flex-end" }}>
              <label style={{ display: "inline-flex", alignItems: "center", gap: 8, fontSize: "0.84rem", cursor: "pointer", marginBottom: 8 }}>
                <input
                  type="checkbox"
                  checked={netLock.sched_enabled}
                  onChange={(e) => setNetLock(prev => ({ ...prev, sched_enabled: e.target.checked }))}
                />
                Enable Scheduled Net Window
              </label>
              <Field label="Day">
                <select className="inp" style={{ width: "auto" }} value={netLock.day} onChange={(e) => setNetLock(prev => ({ ...prev, day: Number(e.target.value) }))}>
                  <option value={-1}>Every Day</option>
                  <option value={0}>Sunday</option>
                  <option value={1}>Monday</option>
                  <option value={2}>Tuesday</option>
                  <option value={3}>Wednesday</option>
                  <option value={4}>Thursday</option>
                  <option value={5}>Friday</option>
                  <option value={6}>Saturday</option>
                </select>
              </Field>
              <Field label="Start (HH:MM)">
                <input type="time" className="inp" style={{ width: "auto" }} value={fmtMin(netLock.start_min)} onChange={(e) => setNetLock(prev => ({ ...prev, start_min: parseHHMM(e.target.value, prev.start_min) }))} />
              </Field>
              <Field label="End (HH:MM)">
                <input type="time" className="inp" style={{ width: "auto" }} value={fmtMin(netLock.end_min)} onChange={(e) => setNetLock(prev => ({ ...prev, end_min: parseHHMM(e.target.value, prev.end_min) }))} />
              </Field>
              <Field label="UTC Offset (min)" hint="PST = -480, PDT = -420">
                <input type="number" className="inp" style={{ width: 96 }} min={-720} max={840} step={30} value={netLock.tz_offset_min} onChange={(e) => setNetLock(prev => ({ ...prev, tz_offset_min: Number(e.target.value) || 0 }))} />
              </Field>
              <button type="button" className="btn primary" disabled={nlBusy} onClick={() => saveNetLock({})} style={{ marginBottom: 2 }}>
                Save Schedule
              </button>
            </div>
            {nlMsg && <div style={{ marginTop: 10 }}><Pill tone="ok" dot>{nlMsg}</Pill></div>}
          </Card>
        )}

        {!firstRun && hasApi && isAdmin && (
          <Card title="Time &amp; NTP Server" sub="Automatic network time synchronization for access logs and net schedules" className="span-12">
            <div style={{ display: "flex", alignItems: "center", gap: 12, flexWrap: "wrap", marginBottom: 14 }}>
              <Pill tone={ntpCfg.synced ? "ok" : "warn"} dot>
                {ntpCfg.synced ? "Clock Synced" : "Clock Unsynced"}
              </Pill>
              <span className="mono dim" style={{ fontSize: "0.8rem" }}>
                Device time: {ntpCfg.device_time > 1700000000 ? new Date(ntpCfg.device_time * 1000).toLocaleString() : "Not synced yet"}
                {ntpCfg.status ? ` · ${ntpCfg.status}` : ""}
              </span>
            </div>
            <div className="mono dim" style={{ fontSize: "0.76rem", marginBottom: 12 }}>
              DNS: {ntpCfg.dns_servers || "none in /etc/resolv.conf (falls back to 1.1.1.1, 8.8.8.8 & direct NTP IPs)"} · Gateway: {ntpCfg.has_gateway ? (ntpCfg.gateway || "configured") : "none detected"}
            </div>
            <div style={{ display: "flex", gap: 12, flexWrap: "wrap", alignItems: "flex-end" }}>
              <Field label="NTP Time Server" hint="Default: pool.ntp.org (hostname or IPv4; auto-falls back to direct anycast IPs if DNS fails)">
                <input
                  type="text"
                  className="inp"
                  style={{ minWidth: 240 }}
                  value={ntpCfg.server}
                  onChange={(e) => setNtpCfg(prev => ({ ...prev, server: e.target.value }))}
                  placeholder="pool.ntp.org"
                />
              </Field>
              <label style={{ display: "inline-flex", alignItems: "center", gap: 8, fontSize: "0.84rem", cursor: "pointer", marginBottom: 8 }}>
                <input
                  type="checkbox"
                  checked={ntpCfg.enabled}
                  onChange={(e) => setNtpCfg(prev => ({ ...prev, enabled: e.target.checked }))}
                />
                Sync Automatically on Boot
              </label>
              <button type="button" className="btn primary" disabled={ntpBusy} onClick={() => saveNtp(true)} style={{ marginBottom: 2 }}>
                {ntpBusy ? "Syncing..." : "Save & Sync Now"}
              </button>
              <button type="button" className="btn ghost" disabled={ntpBusy} onClick={syncFromBrowserClock} style={{ marginBottom: 2 }}>
                Sync from Browser
              </button>
              <button type="button" className="btn ghost" disabled={ntpBusy} onClick={loadNtp} style={{ marginBottom: 2 }}>
                Refresh
              </button>
            </div>
            {ntpMsg && <div style={{ marginTop: 10 }}><Pill tone="ok" dot>{ntpMsg}</Pill></div>}
            {ntpErr && <div style={{ marginTop: 10 }}><Pill tone="warn" dot>{ntpErr}</Pill></div>}
          </Card>
        )}

        {!firstRun && hasApi && isAdmin && (
          <Card
            title="Access Log"
            sub={`Recent authentication, callsign, TX, and RX events (${logEntries.length})`}
            className="span-12"
            right={
              <div style={{ display: "flex", gap: 8, alignItems: "center" }}>
                <input
                  type="text"
                  className="inp"
                  style={{ width: 180, padding: "4px 8px", fontSize: "0.8rem" }}
                  value={logFilter}
                  onChange={(e) => setLogFilter(e.target.value)}
                  placeholder="Filter user / event / IP..."
                />
                <button type="button" className="btn ghost sm" disabled={logBusy} onClick={loadAccessLog}>Refresh</button>
                <button type="button" className="btn ghost sm" disabled={logBusy} onClick={clearAccessLog}>Clear</button>
              </div>
            }
          >
            {logEntries.length === 0 ? (
              <div className="mono dim" style={{ fontSize: "0.8rem" }}>No access log entries yet.</div>
            ) : (
              <div style={{ maxHeight: 340, overflowY: "auto" }}>
                <table className="kv-tbl" style={{ width: "100%", fontSize: "0.78rem" }}>
                  <thead>
                    <tr><th align="left">Time</th><th align="left">Event</th><th align="left">User</th><th align="left">Role</th><th align="left">IP</th><th align="left">Detail</th></tr>
                  </thead>
                  <tbody>
                    {logEntries
                      .filter(e => {
                        if (!logFilter.trim()) return true;
                        const q = logFilter.trim().toLowerCase();
                        return [e.event, e.user, e.role, e.ip, e.detail].some(x => String(x || "").toLowerCase().includes(q));
                      })
                      .map((e, idx) => {
                        const warnEv = /FAIL|BLOCKED|FORBIDDEN|WEAK/.test(e.event || "");
                        return (
                          <tr key={idx}>
                            <td className="mono dim" style={{ whiteSpace: "nowrap" }}>{e.ts ? new Date(e.ts * 1000).toLocaleString() : "—"}</td>
                            <td className="mono"><Pill tone={warnEv ? "warn" : "ok"}>{e.event || "EVENT"}</Pill></td>
                            <td className="mono">{e.user || "—"}</td>
                            <td className="mono dim">{e.role || "—"}</td>
                            <td className="mono dim">{e.ip || "—"}</td>
                            <td>{e.detail || ""}</td>
                          </tr>
                        );
                      })}
                  </tbody>
                </table>
              </div>
            )}
          </Card>
        )}
      </div>

      {weakKeyPopup && (
        <div style={{ position: "fixed", inset: 0, zIndex: 9999, background: "rgba(0,0,0,0.74)", display: "flex", alignItems: "center", justifyContent: "center", padding: 20 }}>
          <div style={{ width: "100%", maxWidth: 490, background: "var(--panel)", border: "1px solid var(--bad)", borderRadius: 12, padding: 22, boxShadow: "0 18px 48px rgba(0,0,0,0.6)" }}>
            <div style={{ display: "flex", alignItems: "center", justifyContent: "space-between", gap: 10, marginBottom: 10 }}>
              <h2 style={{ margin: 0, fontSize: "1.05rem", color: "var(--bad)" }}>Unsafe Streaming Key Rejected</h2>
              <Pill tone="bad" dot>Security Warning</Pill>
            </div>
            <p style={{ margin: "0 0 10px", fontSize: "0.86rem", lineHeight: 1.5 }}>
              The streaming key <code className="mono">{weakKeyPopup.candidate}</code> failed the weak-key hash table &amp; strength check:
            </p>
            <div className="mono" style={{ fontSize: "0.8rem", padding: "10px 12px", borderRadius: 8, background: "rgba(255,90,90,0.10)", border: "1px solid rgba(255,90,90,0.35)", marginBottom: 14, lineHeight: 1.45 }}>
              {weakKeyPopup.reason}
            </div>
            <p className="dim" style={{ margin: "0 0 16px", fontSize: "0.81rem", lineHeight: 1.45 }}>
              Using common or short keys (such as <code>obs</code>, <code>1234</code>, <code>qwerty</code>) allows attackers to brute-force RTMP ingest and key your transmitter. Generate a random 20-character key instead.
            </p>
            <div style={{ display: "flex", gap: 8, flexWrap: "wrap", justifyContent: "flex-end" }}>
              <button type="button" className="btn ghost" style={{ borderColor: "var(--warn)", color: "var(--warn)" }} disabled={rtmpBusy} onClick={() => saveRtmpKey(true)}>
                Keep Weak Key Anyway
              </button>
              <button type="button" className="btn ghost" onClick={() => setWeakKeyPopup(null)}>
                Edit Key
              </button>
              <button type="button" className="btn primary" disabled={rtmpBusy} onClick={generateRtmpKey}>
                {rtmpBusy ? "Generating..." : "Generate Strong Random Key"}
              </button>
            </div>
          </div>
        </div>
      )}
    </div>
  );
}

// ---- Kalibrate from RF -----------------------------------------------------
const KAL_BANDS = ['GSM850', 'GSM-R', 'GSM900', 'EGSM', 'DCS'];

function Kalibrate({ d }) {
  const [calChan, setCalChan] = useS2(null);
  const [band, setBand] = useS2('GSM900');
  const logRef = React.useRef(null);
  const seenRef = React.useRef(0);
  const [logLines, setLogLines] = useS2([]);

  const status = d.kalibrateStatus || '';
  const channels = d.kalibrateChannels || [];
  const sorted = [...channels].sort((a, b) => b.power - a.power);
  const scanning = status === 'scanning';
  const calibrating = status === 'calibrating';


  useE2(() => { const el = logRef.current; if (el) el.scrollTop = el.scrollHeight; }, [logLines]);

  useE2(() => {
    const log = d.kalibrateLog || [];
    if (log.length > seenRef.current) {
      setLogLines(l => [...l, ...log.slice(seenRef.current)]);
      seenRef.current = log.length;
    }
  }, [(d.kalibrateLog || []).length]);

  const scan = () => { d.publish('system/kalibrate/scan', band); };
  const calibrate = (chan) => { setCalChan(chan); d.publish('system/kalibrate/run', String(chan)); };

  return (
    <div className="page">
      <div className="datv-head">
        <div className="datv-title">
          <h1>Kalibrate from RF</h1>
          <span className="datv-sub mono">Scan GSM channels · calibrate XO offset</span>
        </div>
        <div style={{ display: "flex", gap: "0.5em", alignItems: "center" }}>
          <Select value={band} onChange={setBand} options={KAL_BANDS} />
          <button className="btn primary" onClick={scan} disabled={scanning || calibrating}>
          <span className={scanning ? "spin" : ""} style={{ display: "inline-flex" }}><Icon name={scanning ? "refresh" : "search"} size={16} /></span>
          {scanning ? "Scanning…" : "Launch scan"}
        </button>
        </div>
      </div>

      <div className="grid-12">
        <Card title="XO correction" className="span-12">
          <div style={{ display: "flex", alignItems: "center", gap: "1.5em" }}>
            <Field label="Current correction">
              <span className="mono">{d.ppbCorrection != null ? (d.ppbCorrection / 1000).toFixed(2) + ' ppm' : d.freqCorrection != null ? freqCorrToPpm(d.freqCorrection).toFixed(2) + ' ppm' : '—'}</span>
            </Field>
            {d.kalibrateResultPpb != null && (
              <Field label="Kalibrate result">
                <span className="mono"><b>{d.kalibrateResultPpm != null ? d.kalibrateResultPpm.toFixed(3) + ' ppm' : ''}</b> ({d.kalibrateResultPpb.toFixed(1)} ppb)</span>
              </Field>
            )}
            {d.kalibrateResultPpb != null && status === 'done' && (
              <button className="btn primary btn-sm" style={{ marginLeft: "auto" }}
                onClick={() => {
                  const hz = ppmToFreqCorr(-d.kalibrateResultPpb / 1000);
                  d.publish('main/freq_correction', String(hz));
                }}>
                Apply to XO
              </button>
            )}
          </div>
        </Card>

        {status && (
          <Card title="Status" className="span-12">
            <Pill tone={status === 'done' ? 'ok' : status === 'error' ? 'warn' : 'info'} dot>{status}</Pill>
          </Card>
        )}

        {sorted.length > 0 ? (
          <Card title="GSM-900 channels" sub="Sorted by signal strength · click to calibrate" className="span-12" pad={false}>
            <table className="ver-table">
              <thead><tr><th>Chan</th><th>Freq (MHz)</th><th>Power (dBFS)</th><th></th></tr></thead>
              <tbody>
                {sorted.map(ch => {
                  const isCal = calChan === ch.chan;
                  const showResult = isCal && d.kalibrateResultPpm != null && status === 'done';
                  return (
                    <tr key={ch.chan}>
                      <td className="mono">{ch.chan}</td>
                      <td className="mono">{Number(ch.freq).toFixed(1)}</td>
                      <td className="mono">{Number(ch.power).toFixed(0)}</td>
                      <td>
                        <button className="btn ghost btn-sm" disabled={calibrating} onClick={() => calibrate(ch.chan)}>
                          {calibrating && isCal && <span className="spin" style={{ display: "inline-flex", marginRight: "4px" }}><Icon name="refresh" size={13} /></span>}
                          {showResult ? `${d.kalibrateResultPpm.toFixed(2)} ppm` : 'Kalibrate'}
                        </button>
                      </td>
                    </tr>
                  );
                })}
              </tbody>
            </table>
          </Card>
        ) : (
          !scanning && <Card className="span-12"><div className="logline log-empty mono">— launch a scan to discover GSM-900 channels —</div></Card>
        )}

        <Card title="kal output" sub="Raw stdout from kalibrate" className="span-12" pad={false}
          right={<button className="btn ghost btn-sm" onClick={() => { setLogLines([]); seenRef.current = (d.kalibrateLog || []).length; }}>Clear</button>}>
          <div className="logwin" ref={logRef}>
            {logLines.length === 0
              ? <div className="logline log-empty mono">— no output yet —</div>
              : logLines.map((line, i) => (
                <div key={i} className="logline"><span className="log-msg mono">{line}</span></div>
              ))}
          </div>
        </Card>
      </div>
    </div>
  );
}

// ---- Persistent storage ---------------------------------------------------
function Persistent({ d }) {
  const [loading, setLoading] = useS2(false);
  const [edits, setEdits] = useS2({});
  const [saved, setSaved] = useS2({});
  const [filter, setFilter] = useS2('');
  const [newName, setNewName] = useS2('');
  const [newVal, setNewVal] = useS2('');
  const [newSaved, setNewSaved] = useS2(false);
  const envVars = d.envVars || {};
  const requestedRef = React.useRef(false);

  useE2(() => {
    if (!d.mqtt || requestedRef.current) return;
    requestedRef.current = true;
    d.clearEnvVars();
    setLoading(true);
    d.publish('system/getenv', 'all');
  }, [d.mqtt]);

  useE2(() => {
    if (d.envCount != null) setLoading(false);
  }, [d.envCount]);

  const setEdit = (name, val) => setEdits(e => ({ ...e, [name]: val }));

  const save = (name) => {
    d.publish('system/setenv/' + name, edits[name]);
    setEdits(e => { const n = { ...e }; delete n[name]; return n; });
    setSaved(s => ({ ...s, [name]: true }));
    setTimeout(() => setSaved(s => { const n = { ...s }; delete n[name]; return n; }), 2000);
  };

  const refresh = () => {
    d.clearEnvVars();
    setLoading(true);
    setEdits({});
    requestedRef.current = false;
    d.publish('system/getenv', 'all');
  };

  const saveNew = () => {
    if (!newName.trim() || !/^[a-zA-Z0-9_]+$/.test(newName)) return;
    d.publish('system/setenv/' + newName, newVal);
    setNewSaved(true);
    setNewName('');
    setNewVal('');
    setTimeout(() => setNewSaved(false), 2000);
  };

  const entries = Object.entries(envVars)
    .filter(([k, v]) => !filter ||
      k.toLowerCase().includes(filter.toLowerCase()) ||
      v.toLowerCase().includes(filter.toLowerCase()))
    .sort(([a], [b]) => a.localeCompare(b));

  return (
    <div className="page">
      <div className="datv-head">
        <div className="datv-title">
          <h1>Persistent storage</h1>
          <span className="datv-sub mono">U-Boot environment · fw_printenv / fw_setenv</span>
        </div>
        <button className="btn primary" onClick={refresh} disabled={loading}>
          <span className={loading ? "spin" : ""} style={{ display: "inline-flex" }}><Icon name="refresh" size={16} /></span>
          {loading ? "Loading…" : "Refresh"}
        </button>
      </div>

      <div className="grid-12">
        <Card title="New variable" sub="Add or overwrite a U-Boot environment entry" className="span-12">
          <div style={{ display: 'flex', gap: '0.75em', alignItems: 'flex-end', flexWrap: 'wrap' }}>
            <Field label="Name">
              <TextInput value={newName} onChange={setNewName} placeholder="variable_name"
                onKeyDown={(e) => e.key === 'Enter' && saveNew()} />
            </Field>
            <Field label="Value" style={{ flex: 1 }}>
              <TextInput value={newVal} onChange={setNewVal} placeholder="value"
                onKeyDown={(e) => e.key === 'Enter' && saveNew()} />
            </Field>
            <div style={{ paddingBottom: '2px' }}>
              {newSaved
                ? <Pill tone="ok" dot>saved</Pill>
                : <button className="btn primary" onClick={saveNew}
                    disabled={!/^[a-zA-Z0-9_]+$/.test(newName)}>
                    <Icon name="save" size={15} /> Save
                  </button>}
            </div>
          </div>
        </Card>

        <Card title="Environment variables" sub={`${entries.length} variable${entries.length !== 1 ? 's' : ''}`} className="span-12" pad={false}
          right={<TextInput value={filter} onChange={setFilter} mono={false} placeholder="Filter…" />}>
          {entries.length === 0 ? (
            <div className="logline log-empty mono">
              {loading ? "— loading environment variables…" : "— no variables · press Refresh —"}
            </div>
          ) : (
            <table className="ver-table">
              <thead><tr><th>Variable</th><th>Value</th><th></th></tr></thead>
              <tbody>
                {entries.map(([name, val]) => {
                  const editVal = edits[name] !== undefined ? edits[name] : val;
                  const dirty = edits[name] !== undefined && edits[name] !== val;
                  const multiline = editVal.includes('\n');
                  return (
                    <tr key={name}>
                      <td className="mono vt-name" style={{ whiteSpace: 'nowrap', verticalAlign: 'top', paddingTop: 10 }}>{name}</td>
                      <td style={{ width: '100%' }}>
                        {multiline
                          ? <textarea className="mono" rows={Math.min(editVal.split('\n').length, 10)}
                              value={editVal} onChange={(e) => setEdit(name, e.target.value)}
                              style={{ width: '100%', resize: 'vertical', background: 'var(--bg-2)', color: 'var(--fg)', border: '1px solid var(--border)', borderRadius: 4, padding: '4px 6px', fontSize: 'inherit', fontFamily: 'inherit' }} />
                          : <TextInput value={editVal} onChange={(v) => setEdit(name, v)} />}
                      </td>
                      <td style={{ whiteSpace: 'nowrap', verticalAlign: 'top', paddingTop: 10 }}>
                        {dirty ? (
                          <div className="ab-btns">
                            <button className="btn primary btn-sm" onClick={() => save(name)}>
                              <Icon name="save" size={13} /> Save
                            </button>
                            <button className="btn ghost btn-sm" onClick={() => setEdit(name, val)}>Reset</button>
                          </div>
                        ) : saved[name] ? (
                          <Pill tone="ok" dot>saved</Pill>
                        ) : null}
                      </td>
                    </tr>
                  );
                })}
              </tbody>
            </table>
          )}
        </Card>
      </div>
    </div>
  );
}

// ---- GPIO -----------------------------------------------------------------
// /sys/class/leds names look like "led0:green" (numbered board LED, kernel
// heartbeat trigger, color known from the label) or a bare functional name
// like "ptt"/"lnb_power"/"lnb_18v" (indicator LEDs, no color in sysfs) — see
// api_controller.sh's gpio/<label> publish + led_state() helper.
const GPIO_LED_COLORS = { green: '#3ddc73', red: '#ff5252', blue: '#4da3ff', yellow: '#ffd43b', orange: '#ff9f43', amber: '#ffb238', white: '#f2f2f2' };

const GPIO_LABEL_ACRONYMS = { ptt: 'PTT', lnb: 'LNB', rf: 'RF', tx: 'TX', rx: 'RX' };

function describeGpioLed(name) {
  const numbered = /^led(\d+):(\w+)$/i.exec(name);
  if (numbered) return { label: `LED ${numbered[1]}`, color: GPIO_LED_COLORS[numbered[2].toLowerCase()] || null };
  if (/^\d+$/.test(name)) return { label: `GPIO ${name}`, color: null };
  const label = name.split(/[_-]+/).map((w) => {
    const lw = w.toLowerCase();
    if (GPIO_LABEL_ACRONYMS[lw]) return GPIO_LABEL_ACRONYMS[lw];
    if (/^\d+v$/i.test(w)) return w.toUpperCase(); // e.g. "18v" -> "18V"
    return w.charAt(0).toUpperCase() + w.slice(1);
  }).join(' ');
  return { label, color: null };
}

function GPIO({ d }) {
  const gpio = d.gpio || {};
  // Numbered board LEDs (led0, led1, …) first in index order, then any
  // named indicator LEDs (ptt, lnb_power, …) alphabetically.
  const pins = Object.keys(gpio).sort((a, b) => {
    const ma = /^led(\d+):/i.exec(a), mb = /^led(\d+):/i.exec(b);
    if (ma && mb) return +ma[1] - +mb[1];
    if (ma) return -1;
    if (mb) return 1;
    return a.localeCompare(b);
  });

  const toggle = (pin) => d.publish('gpio/' + pin, gpio[pin] ? '0' : '1');

  return (
    <div className="page">
      <div className="grid-12">
        <Card title="Board LEDs" sub={`/sys/class/leds · ${pins.length} LED${pins.length !== 1 ? 's' : ''} reported`} className="span-12">
          {pins.length === 0 ? (
            <div className="dim" style={{ padding: '12px 0', fontSize: 13 }}>No LED state received yet — waiting for <code>state/gpio/&lt;name&gt;</code> messages.</div>
          ) : (
            <div className="gpio-grid">
              {pins.map((pin) => {
                const on = gpio[pin];
                const { label, color } = describeGpioLed(pin);
                return (
                  <div key={pin} className={`gpio-pin ${on ? "gpio-on" : "gpio-off"}`} onClick={() => toggle(pin)} title={pin}>
                    <span className="gpio-num">{label}</span>
                    <span className={`gpio-dot ${on ? "on" : ""}`} style={on && color ? { background: color, boxShadow: `0 0 6px ${color}` } : undefined} />
                    <span className="gpio-state">{on ? "ON" : "OFF"}</span>
                  </div>
                );
              })}
            </div>
          )}
        </Card>
      </div>
    </div>
  );
}

// ---- Performance ----------------------------------------------------------
function Performance({ d }) {
  const requestedRef = React.useRef(false);

  useE2(() => {
    if (!d.mqtt || requestedRef.current) return;
    requestedRef.current = true;
    d.publish('system/overclock_cap', '1');
  }, [d.mqtt]);

  const caps = d.overclockCap || [];
  const options = caps.length
    ? caps.map(f => ({ v: f, l: f }))
    : [{ v: '', l: d.mqtt ? 'No profiles found' : 'Loading…' }];

  return (
    <div className="page">
      <div className="grid-12">
        <Card title="CPU" sub="ARM Cortex-A9 · Zynq-7020 processing system" className="span-6">
          <Field label="Overclock profile" hint="/boot/overclock · takes effect on next boot">
            <Select
              value={d.overclock || ''}
              onChange={(v) => { if (v) d.publish('system/overclock', v); }}
              options={options} />
          </Field>
        </Card>
      </div>
    </div>
  );
}

function GpsPage({ d }) {
  const fix = d.gpsfix || 'none';
  const locator = d.gpsLocator || '';

  const fixMeta = {
    '3D': { cls: 'ok',   label: '3D Fix',  desc: 'Full position + altitude' },
    '2D': { cls: 'warn', label: '2D Fix',  desc: 'Position — altitude unreliable' },
    'none': { cls: 'dim', label: 'No Fix', desc: 'Waiting for satellite fix' },
  };
  const meta = fixMeta[fix] || fixMeta['none'];

  return (
    <div className="page">
      <div className="grid-12">
        <Card title="GPS" sub="Fix status and Maidenhead locator via gpsd" className="span-12">
          <div className="gps-panel">
            <div className={`gps-fix gps-fix-${fix}`}>
              <Icon name="mappin" size={40} />
              <span className="gps-fix-label">{meta.label}</span>
              <span className="gps-fix-desc">{meta.desc}</span>
            </div>
            <div className="gps-sep" />
            <div className="gps-loc-wrap">
              <span className="gps-loc-cap">Maidenhead Locator</span>
              <span className="gps-loc mono">{locator || '—'}</span>
              {locator && <span className="gps-loc-hint">6-char grid square</span>}
            </div>
          </div>
        </Card>
      </div>
    </div>
  );
}

// ---- Clock reference -------------------------------------------------------
const CLKREF_SOURCE_LABELS = {
  '10mhz': '10 MHz reference (CLKIN)',
  pps: 'PPS (1 Hz)',
  none: 'No reference detected',
  internal: 'Internal TCXO',
  external: 'External reference',
};

function fmtClkrefFreq(freq) {
  const hz = parseFloat(freq);
  if (!(hz > 0)) return '—';
  if (hz >= 1e6) return `${(hz / 1e6).toFixed(6)} MHz`;
  if (hz >= 1e3) return `${(hz / 1e3).toFixed(3)} kHz`;
  return `${hz} Hz`;
}

// ADF4001 boards (PlutoSky R2): the FPGA closes the loop only while a valid
// 10 MHz is detected and reports the chip's lock detect; see RefFix in the
// board documentation. The LED on the case shows the same lock state.
const CLKREF_STATE_LABELS = {
  absent:  ['No reference', 'neutral'],
  acquire: ['Acquiring',    'warn'],
  locked:  ['Locked',       'ok'],
  recheck: ['Re-checking',  'warn'],
};
const CLKREF_MODE_OPTIONS = [
  { v: 'auto',     l: 'Automatic (follow the detector)' },
  { v: 'external', l: 'External: loop always closed' },
  { v: 'internal', l: 'Internal: VCTCXO free-running' },
];

function ClockRefAdf4001({ d }) {
  const state = d.clkrefState || '';
  const [stateLabel, stateTone] = CLKREF_STATE_LABELS[state] || ['Unknown', 'neutral'];
  const present = d.clkrefPresent === '1';
  const cp = d.clkrefCp === '1';
  const mode = ['auto', 'external', 'internal'].includes(d.clkrefMode) ? d.clkrefMode : 'auto';
  const count = d.clkrefCount;
  const countHint = count == null ? '' : `${count} R-divider edges per 102.4 us window (1024 = 10.000 MHz; tens of thousands = open input)`;

  return (
    <div className="page">
      <div className="datv-head">
        <div className="datv-title">
          <h1>Reference Clock</h1>
          <span className="datv-sub mono">ADF4001 PLL locking the 40 MHz VCTCXO to the 10 MHz input (CLKIN)</span>
        </div>
      </div>

      <div className="grid-12">
        <Card title="Reference clock" sub="What the FPGA sees on the ADF4001" className="span-12">
          <div style={{ display: "flex", alignItems: "center", gap: "2em", flexWrap: "wrap" }}>
            <Field label="Lock status">
              <Pill tone={stateTone} dot>{stateLabel}</Pill>
            </Field>
            <Field label="10 MHz input" hint={countHint || undefined}>
              <Pill tone={present ? "ok" : "neutral"} dot>{present ? "Present" : "Not detected"}</Pill>
            </Field>
            <Field label="Charge pump" hint="Active = loop closed, VCTCXO steered by the reference">
              <span className="mono">{cp ? "active" : "three-state"}</span>
            </Field>
            <Field label="Mode" hint="Stored in the boot environment; applied at once, no reboot">
              <Select value={mode} onChange={(v) => d.publish('system/clkref/mode', v)} options={CLKREF_MODE_OPTIONS} />
            </Field>
          </div>
          <div style={{ marginTop: 16 }}>
            <Pill tone="neutral" dot>Yellow LED on the case: on = locked, off = not locked (no reference, or loop forced open)</Pill>
          </div>
        </Card>
      </div>
    </div>
  );
}

function ClockRef({ d }) {
  if (d.clkrefHw === 'adf4001') return <ClockRefAdf4001 d={d} />;
  const source = d.clkrefSource || '';
  const locked = d.clkrefLock === '1';
  const freq = d.clkrefFrequency;
  const corr = d.clkrefCorrection;
  const hasFreq = freq && freq !== 'n/a';
  const hasCorr = corr && corr !== 'n/a';
  const sourceLabel = CLKREF_SOURCE_LABELS[source] || source || '—';

  return (
    <div className="page">
      <div className="datv-head">
        <div className="datv-title">
          <h1>Reference Clock</h1>
          <span className="datv-sub mono">VCTCXO reference-discipline loop status (vctcxo_lock)</span>
        </div>
      </div>

      <div className="grid-12">
        <Card title="Reference clock" sub="Lock state, source, and discipline status" className="span-12">
          <div style={{ display: "flex", alignItems: "center", gap: "2em", flexWrap: "wrap" }}>
            <Field label="Lock status">
              <Pill tone={locked ? "ok" : "warn"} dot>{locked ? "Locked" : "No lock"}</Pill>
            </Field>
            <Field label="Source" hint={hasCorr ? "Software-selected — the loop has no auto-detect for what's plugged in" : undefined}>
              {hasCorr ? (
                <Select
                  value={['10mhz', 'pps', 'none'].includes(source) ? source : '10mhz'}
                  onChange={(v) => d.publish('system/clkref/source', v)}
                  options={[
                    { v: '10mhz', l: CLKREF_SOURCE_LABELS['10mhz'] },
                    { v: 'pps',   l: CLKREF_SOURCE_LABELS['pps'] },
                    { v: 'none',  l: CLKREF_SOURCE_LABELS['none'] },
                  ]} />
              ) : (
                <span className="mono">{sourceLabel}</span>
              )}
            </Field>
            <Field label="Reference input frequency" hint="Nominal for the selected mode — not a live frequency measurement">
              <span className="mono">{hasFreq ? fmtClkrefFreq(freq) : '—'}</span>
            </Field>
            <Field label="Correction" hint="Live 16-bit VCTCXO DAC setpoint">
              <span className="mono">{hasCorr ? corr : '—'}</span>
            </Field>
          </div>
          {!hasCorr && (
            <div style={{ marginTop: 16 }}>
              <Pill tone="neutral" dot>No vctcxo_lock hardware detected on this board — reporting refclk_source only</Pill>
            </div>
          )}
        </Card>

        {hasCorr && (
          <Card title="DAC correction" sub="Live VCTCXO DAC setpoint over time (60-point history, 1 sample/poll)" className="span-12">
            <StreamChart fmt={(v) => v.toFixed(0)} series={[{ data: d.clkrefCorrH, color: "var(--c-purple)", label: "Correction" }]} />
          </Card>
        )}
      </div>
    </div>
  );
}

Object.assign(window, { DATV, Versions, Network, Transverter, IQTape, SigGen, Calibrate, Diagnostic, Reboot, Operator, Kalibrate, Persistent, Performance, GPIO, GpsPage, ClockRef });
