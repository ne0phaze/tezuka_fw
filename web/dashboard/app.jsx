// app.jsx — shell, routing, tweaks
const { useState: useA, useEffect: useAE } = React;

const VER = {
  model: "Tezuka SDR · Zynq-7020 / AD9363",
  serial: "104473ce6991-0006ecff2800",
  tezuka: "v2.4.1-g9a3f",
  linux: "5.15.0 #2 SMP PREEMPT",
  uboot: "v2023.01-Tezuka-0043",
  fpga: "2026_r1-gd7a2c1",
  rootfs: "v2.4-8405-g04dce",
  iio: "0.25 (git tag v0.25)",
};

const NAV = [
  { group: null, items: [["dashboard", "Dashboard", "dashboard"]] },
  { group: "RF", items: [["spectrum", "Spectrum", "spectrum"], ["radioastro", "Radio Astronomy", "target"], ["classifier", "Signal Classifier", "search"], ["arch", "Architecture", "chip"], ["maiasdr", "Maia SDR", "wave"]] },
  { group: "Application", items: [["dvbt_rx", "DVB-T Receiver", "play"], ["dvbt_tx", "DVB-T Transmitter", "datv"], ["dvbt_webcam", "DVB-T Webcam", "wave"], ["webtioune", "Webtioune", "play", [["analysis", "Analysis", "analysis"]]], ["transverter", "Transverter", "transverter"], ["iqtape", "IQ Tape", "tape"], ["siggen", "Signal generator", "wave"], ["rftest", "RF Test Frequencies", "rf"], ["radio", "Radio", "headphone"]] },
  { group: "System", items: [["versions", "Versions", "versions"], ["network", "Network", "network"], ["diagnostic", "Diagnostic", "pulse"], ["calibrate", "Calibrate", "target", [["kalibrate", "Kalibrate", "search"]]], ["performance", "Performance", "chip"], ["gpio", "GPIO", "circuit"], ["persistent", "Persistent", "save"], ["gps", "GPS", "mappin"], ["clkref", "Reference Clock", "clock"], ["midi", "MIDI controller", "sliders"], ["reboot", "Reboot", "power"]] },
  { group: "Documentation", items: [["docs", "Documentation", "book"]] },
];

const TWEAK_DEFAULTS = /*EDITMODE-BEGIN*/{
  "accent": "#F5B301",
  "accent2": "#5BB1F5",
  "density": "regular",
  "labels": true,
  "monoReadout": true
}/*EDITMODE-END*/;

function isSinglePortGateway() {
  return !!window.__DVBT_SINGLE_PORT__ || location.port === "8089" || location.port === "8489";
}

const STARTUP_APP_KEY = "dvbt_startup_app_v1";
function getSavedStartupApp() {
  try { const v = localStorage.getItem(STARTUP_APP_KEY); if (v) return v; } catch (e) {}
  try {
    const m = document.cookie.match(/(?:^|;\s*)dvbt_startup_app=([a-z0-9_]+)/);
    if (m) return m[1];
  } catch (e) {}
  return "dvbt_webcam";
}
function saveStartupApp(val) {
  try { localStorage.setItem(STARTUP_APP_KEY, val); } catch (e) {}
  try { document.cookie = `dvbt_startup_app=${encodeURIComponent(val)}; Path=/; SameSite=Lax; Max-Age=31536000`; } catch (e) {}
}

function roleCanTx(role) {
  return !role || role === "admin" || role === "operator" || role === "operator_maia";
}
function roleCanMaia(role) {
  return !role || role === "admin" || role === "maia" || role === "operator_maia";
}

function getNavForSession(singlePort, role, hideTxPage = false, activeMode = "dvbt", maiaAvailable = true) {
  const isAllstar = activeMode === "allstar";
  const canTx = roleCanTx(role);
  const canMaia = roleCanMaia(role) && maiaAvailable;

  if (isAllstar) {
    const aslItems = [
      ["allstar_node",  "AllStar Node",       "headphone"],
      ["allstar_rf",    "RF & Audio",         "rf"],
      ["allstar_links", "AllStar & EchoLink", "network"],
      ["allstar_dtmf",  "DTMF Controls",      "sliders"],
    ];
    if (singlePort) {
      return [
        { group: "AllStar Hotspot", items: aslItems },
        { group: "Documentation", items: [["docs", "Documentation", "book"]] },
      ];
    }
    return [
      { group: "AllStar Hotspot", items: aslItems },
      { group: "System", items: NAV.find((g) => g.group === "System").items },
      { group: "Documentation", items: [["docs", "Documentation", "book"]] },
    ];
  }

  if (!singlePort) {
    return NAV.map((sec) => ({
      ...sec,
      items: sec.items.filter(([k]) => (maiaAvailable || k !== "maiasdr")),
    }));
  }
  const dvbtItems = [];
  if (canTx) dvbtItems.push(["dvbt_webcam", "DVB-T Webcam", "wave"]);
  dvbtItems.push(["dvbt_rx", "DVB-T Receiver", "play"]);
  if (canTx && !hideTxPage) dvbtItems.push(["dvbt_tx", "DVB-T Transmitter", "datv"]);
  if (canMaia) dvbtItems.push(["maiasdr", "Maia SDR", "spectrum"]);
  return [
    { group: "DVB-T", items: dvbtItems },
    { group: "Documentation", items: [["docs", "Documentation", "book"]] },
  ];
}

function Sidebar({ route, setRoute, collapsed, mobileOpen, onCloseMobile, labels, operator, authEnabled, pendingCount, onLogout, navItems, activeMode = "dvbt" }) {
  const isAllstar = activeMode === "allstar";
  const pickRoute = (r) => {
    setRoute(r);
    if (onCloseMobile) onCloseMobile();
  };
  return (
    <>
      {mobileOpen && <div className="sb-backdrop" onClick={onCloseMobile} />}
      <aside className={`sidebar ${collapsed ? "collapsed" : ""} ${mobileOpen ? "mobile-open" : ""}`}>
        <div className="brand-row">
          <a className="brand" href="https://github.com/ne0phaze/tezuka_fw" target="_blank" rel="noopener noreferrer">
            <div className="brand-mark"><Icon name={isAllstar ? "headphone" : "wave"} size={20} /></div>
            {(!collapsed || mobileOpen) && <div className="brand-text">Tezuka<span>{isAllstar ? "AllStar Hotspot" : "DVB-T Control"}</span></div>}
          </a>
          {mobileOpen && (
            <button type="button" className="icon-btn sb-mobile-close" onClick={onCloseMobile} aria-label="Close navigation">
              <span style={{ fontSize: 20, lineHeight: 1 }}>×</span>
            </button>
          )}
        </div>
        <nav className="nav">
          {(navItems || NAV).map((sec, i) => (
            <div key={i} className="nav-sec">
              {sec.group && (!collapsed || mobileOpen) && <div className="nav-group">{sec.group}</div>}
              {sec.items.map((item) => {
                const [key, label, icon, children, disabled] = item;
                const childActive = children && children.some(([ck]) => ck === route);
                const open = children && (!collapsed || mobileOpen) && (route === key || childActive);
                return (
                  <React.Fragment key={key}>
                    <button className={`nav-item ${route === key ? "active" : ""}${disabled ? " nav-disabled" : ""}`} onClick={disabled ? undefined : () => pickRoute(key)} title={label}>
                      <Icon name={icon} size={20} />
                      {(!collapsed || mobileOpen) && labels && <span>{label}</span>}
                      {(!collapsed || mobileOpen) && labels && children && <span className={`nav-caret ${open ? "open" : ""}`}><Icon name="chevron" size={14} /></span>}
                      {route === key && <i className="nav-bar" />}
                    </button>
                    {open && (
                      <div className="nav-children">
                        {children.map(([ck, cl, ci, cDisabled]) => (
                          <button key={ck} className={`nav-item nav-child ${route === ck ? "active" : ""}${cDisabled ? " nav-disabled" : ""}`} onClick={cDisabled ? undefined : () => pickRoute(ck)} title={cl}>
                            <Icon name={ci} size={18} />
                            {labels && <span>{cl}</span>}
                            {route === ck && <i className="nav-bar" />}
                          </button>
                        ))}
                      </div>
                    )}
                  </React.Fragment>
                );
              })}
            </div>
          ))}
        </nav>
        <div className="sb-user">
          <button className={`sb-userbtn ${route === "operator" ? "active" : ""}`} onClick={() => pickRoute("operator")} title="Operator profile & login security">
            <div className="sb-avatar"><Icon name="user" size={18} /></div>
            {(!collapsed || mobileOpen) && (
              <div className="sb-uinfo">
                <b>{operator.name || "Operator"}{pendingCount > 0 ? ` · ${pendingCount} pending` : ""}</b>
                <span className="mono">{operator.callsign || "SWL-Anonymous"}</span>
              </div>
            )}
          </button>
          {(!collapsed || mobileOpen) && (
            <button className="sb-logout" onClick={authEnabled ? () => { if (onCloseMobile) onCloseMobile(); onLogout(); } : () => pickRoute("operator")} title={authEnabled ? "Sign out" : "Configure login password"}>
              <Icon name="power" size={16} />
            </button>
          )}
        </div>
      </aside>
    </>
  );
}

const TITLES = { dashboard: "Dashboard", spectrum: "Spectrum", radioastro: "Radio Astronomy", classifier: "Signal Classifier", dvbt_rx: "DVB-T Receiver", dvbt_tx: "DVB-T Transmitter", dvbt_webcam: "DVB-T Webcam", allstar_node: "AllStar Node", allstar_rf: "AllStar RF & Audio", allstar_links: "AllStar & EchoLink", allstar_dtmf: "AllStar DTMF Controls", webtioune: "Webtioune", rftest: "RF Test Frequencies", maiasdr: "Maia SDR", transverter: "Transverter", iqtape: "IQ Tape", siggen: "Signal generator", radio: "Radio", calibrate: "Calibrate", analysis: "Analysis", arch: "Architecture", versions: "Versions & system", network: "Network", diagnostic: "Diagnostic", kalibrate: "Kalibrate from RF", performance: "Performance", gpio: "GPIO", persistent: "Persistent storage", gps: "GPS", clkref: "Reference Clock", midi: "MIDI controller", reboot: "Reboot", operator: "Operator", docs: "Documentation" };

function Topbar({ onMenu, route, mqtt, ver, singlePort, auth, activeMode = "dvbt" }) {
  const isAllstar = activeMode === "allstar";
  return (
    <header className="topbar">
      <button className="icon-btn" onClick={onMenu} aria-label="Toggle menu"><Icon name="menu" size={20} /></button>
      <div className="crumb"><span className="dim crumb-root">{isAllstar ? "AllStar" : "Tezuka"}</span><span className="sep crumb-root">/</span><b>{TITLES[route] || (isAllstar ? "AllStar Node" : "DVB-T")}</b></div>
      <div className="topbar-title">Tezuka<span className="topbar-sub">{isAllstar ? "LibreSDR FPGA AllStar / EchoLink Node" : ver.model}</span></div>
      <div className="top-actions">
        <span className="mqtt-chip up mode-chip" style={isAllstar ? { borderColor: "#38bdf8", color: "#38bdf8", background: "rgba(56,189,248,0.12)" } : undefined}>
          <i style={isAllstar ? { background: "#38bdf8" } : undefined} />
          <span className="chip-full">{isAllstar ? "ALLSTAR MODE" : "DVB-T MODE"}</span>
          <span className="chip-short">{isAllstar ? "ALLSTAR" : "DVB-T"}</span>
        </span>
        {singlePort ? (
          auth && auth.enabled ? (
            <span className="mqtt-chip up mobile-hide"><i />{auth.username || "user"} · {auth.role || "viewer"}</span>
          ) : null
        ) : (
          <span className={`mqtt-chip mobile-hide ${mqtt ? "up" : ""}`}><i />MQTT</span>
        )}
      </div>
    </header>
  );
}

function txApiBase() {
  if (window.__DVBT_SINGLE_PORT__ || location.port === "8089" || location.port === "8489") return "";
  const isHttps = location.protocol === "https:";
  return `${isHttps ? "https" : "http"}://${location.hostname}:${isHttps ? 8489 : 8089}`;
}

function rxApiBase() {
  if (window.__DVBT_SINGLE_PORT__ || location.port === "8089" || location.port === "8489") return "/rx";
  const isHttps = location.protocol === "https:";
  return `${isHttps ? "https" : "http"}://${location.hostname}:${isHttps ? 8488 : 8088}`;
}

function getDashAuthToken() {
  try { const t = localStorage.getItem("dvbt_auth_token"); if (t) return t; } catch (e) {}
  const m = document.cookie.match(/(?:^|;\s*)dvbt_auth=([0-9a-f]{64})/);
  return m ? m[1] : "";
}
function setDashAuthToken(tok, maxAgeSec = 604800) {
  try {
    if (tok) localStorage.setItem("dvbt_auth_token", tok);
    else localStorage.removeItem("dvbt_auth_token");
  } catch (e) {}
  if (!isSinglePortGateway()) {
    const sec = location.protocol === "https:" ? "; Secure" : "";
    document.cookie = tok
      ? `dvbt_auth=${tok}; Path=/; SameSite=Lax${sec}; Max-Age=${maxAgeSec}`
      : `dvbt_auth=; Path=/; SameSite=Lax${sec}; Max-Age=0`;
  }
}
function dashAuthHeaders(extra = {}) {
  const t = getDashAuthToken();
  return t ? { ...extra, Authorization: "Bearer " + t } : extra;
}

function LoginGate({ apiBase, allowRegister = true, onLoggedIn }) {
  const [tab, setTab] = useA("signin");
  const [user, setUser] = useA("");
  const [pass, setPass] = useA("");
  const [rem, setRem] = useA(true);
  const [regUser, setRegUser] = useA("");
  const [regCall, setRegCall] = useA("");
  const [regNote, setRegNote] = useA("");
  const [regPw, setRegPw] = useA("");
  const [regPw2, setRegPw2] = useA("");
  const [busy, setBusy] = useA(false);
  const [err, setErr] = useA("");
  const [okMsg, setOkMsg] = useA("");

  const submitLogin = async (e) => {
    e.preventDefault();
    setBusy(true); setErr(""); setOkMsg("");
    try {
      const r = await fetch(apiBase + "/api/auth/login", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ username: user.trim(), password: pass, remember: rem }),
      });
      const j = await r.json().catch(() => ({}));
      if (!r.ok || !j.ok) {
        setErr(j.error || "Invalid username or password");
      } else {
        setDashAuthToken(j.token || "", j.expires_in || 604800);
        onLoggedIn(j.username || user.trim(), j.role || "viewer");
      }
    } catch (ex) {
      setErr("Could not reach SDR auth service on :8089 / :8489 (accept HTTPS cert on port 8489 if using HTTPS).");
    } finally {
      setBusy(false);
    }
  };

  const submitReg = async (e) => {
    e.preventDefault();
    setErr(""); setOkMsg("");
    if (regPw !== regPw2) { setErr("Passwords do not match"); return; }
    setBusy(true);
    try {
      const r = await fetch(apiBase + "/api/auth/register", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({
          username: regUser.trim(),
          callsign: regCall.trim(),
          note: regNote.trim(),
          password: regPw,
        }),
      });
      const j = await r.json().catch(() => ({}));
      if (!r.ok || !j.ok) {
        setErr(j.error || "Registration failed");
      } else {
        setOkMsg(j.message || "Access request submitted — awaiting admin approval.");
        setRegUser(""); setRegCall(""); setRegNote(""); setRegPw(""); setRegPw2("");
      }
    } catch (ex) {
      setErr("Request failed: " + ex.message);
    } finally {
      setBusy(false);
    }
  };

  return (
    <div style={{ minHeight: "100vh", display: "flex", alignItems: "center", justifyContent: "center", padding: 20, background: "var(--bg)" }}>
      <div style={{ width: "100%", maxWidth: 400, background: "var(--panel)", border: "1px solid var(--border)", borderRadius: 12, padding: 24, boxShadow: "0 12px 32px rgba(0,0,0,0.45)" }}>
        <div style={{ display: "flex", alignItems: "center", gap: 10, marginBottom: 14 }}>
          <div className="brand-mark"><Icon name="wave" size={20} /></div>
          <div>
            <div style={{ fontWeight: 700, fontSize: "1.05rem" }}>Tezuka DVB-T</div>
            <div className="mono dim" style={{ fontSize: "0.78rem" }}>Sign in to continue</div>
          </div>
        </div>
        {allowRegister && (
          <div style={{ display: "flex", gap: 6, marginBottom: 14 }}>
            <button type="button" className={`btn ${tab === "signin" ? "primary" : "ghost"}`} style={{ flex: 1, justifyContent: "center" }} onClick={() => { setTab("signin"); setErr(""); setOkMsg(""); }}>Sign In</button>
            <button type="button" className={`btn ${tab === "register" ? "primary" : "ghost"}`} style={{ flex: 1, justifyContent: "center" }} onClick={() => { setTab("register"); setErr(""); setOkMsg(""); }}>Request Account</button>
          </div>
        )}
        {tab === "signin" ? (
          <form onSubmit={submitLogin} style={{ display: "flex", flexDirection: "column", gap: 12 }}>
            <Field label="Username">
              <input type="text" className="inp" value={user} onChange={(e) => setUser(e.target.value)} placeholder="admin" autoComplete="username" required />
            </Field>
            <Field label="Password">
              <input type="password" className="inp" value={pass} onChange={(e) => setPass(e.target.value)} placeholder="••••••••" autoComplete="current-password" required />
            </Field>
            <label style={{ display: "flex", alignItems: "center", gap: 8, fontSize: "0.82rem", color: "var(--dim)", cursor: "pointer" }}>
              <input type="checkbox" checked={rem} onChange={(e) => setRem(e.target.checked)} />
              Remember this browser (7 days)
            </label>
            <button type="submit" className="btn primary" disabled={busy} style={{ width: "100%", justifyContent: "center", padding: "10px 14px" }}>
              {busy ? "Signing in..." : "Sign In"}
            </button>
          </form>
        ) : (
          <form onSubmit={submitReg} style={{ display: "flex", flexDirection: "column", gap: 10 }}>
            <Field label="Username (3–24 chars)">
              <input type="text" className="inp" value={regUser} onChange={(e) => setRegUser(e.target.value)} placeholder="e.g. w7abc" autoComplete="username" required />
            </Field>
            <Field label="Callsign (required)" hint="Valid amateur radio callsign, e.g. W7ABC">
              <input type="text" className="inp" value={regCall} onChange={(e) => setRegCall(e.target.value.toUpperCase())} placeholder="e.g. W7ABC" required />
            </Field>
            <Field label="Name (required)">
              <input type="text" className="inp" value={regNote} onChange={(e) => setRegNote(e.target.value)} placeholder="First name" required />
            </Field>
            <Field label="Password" hint="8+ chars with uppercase, lowercase, and a number">
              <input type="password" className="inp" value={regPw} onChange={(e) => setRegPw(e.target.value)} autoComplete="new-password" required />
            </Field>
            <Field label="Confirm Password">
              <input type="password" className="inp" value={regPw2} onChange={(e) => setRegPw2(e.target.value)} autoComplete="new-password" required />
            </Field>
            <button type="submit" className="btn primary" disabled={busy} style={{ width: "100%", justifyContent: "center", padding: "10px 14px" }}>
              {busy ? "Submitting..." : "Submit Access Request"}
            </button>
          </form>
        )}
        {err && <div style={{ marginTop: 12 }}><Pill tone="warn" dot>{err}</Pill></div>}
        {okMsg && <div style={{ marginTop: 12 }}><Pill tone="ok" dot>{okMsg}</Pill></div>}
      </div>
    </div>
  );
}

function App() {
  const singlePort = isSinglePortGateway();
  const t = TWEAK_DEFAULTS;
  const [startupApp, setStartupAppState] = useA(() => getSavedStartupApp());
  const [route, setRoute] = useA(() => {
    const h = location.hash.replace("#", "");
    const allowed = ["dvbt_webcam", "dvbt_rx", "dvbt_tx", "maiasdr", "docs", "operator"];
    if (singlePort) {
      if (allowed.includes(h)) return h;
      const pref = getSavedStartupApp();
      return allowed.includes(pref) ? pref : "dvbt_webcam";
    }
    return h || "dashboard";
  });
  const handleStartupAppChange = (nextApp) => {
    saveStartupApp(nextApp);
    setStartupAppState(nextApp);
  };
  const [collapsed, setCollapsed] = useA(false);
  const [mobileNavOpen, setMobileNavOpen] = useA(false);
  const [isMobile, setIsMobile] = useA(() => (typeof window !== "undefined" ? window.innerWidth <= 820 : false));

  useAE(() => {
    const mq = window.matchMedia("(max-width: 820px)");
    const sync = () => {
      setIsMobile(mq.matches);
      if (!mq.matches) setMobileNavOpen(false);
    };
    sync();
    if (mq.addEventListener) mq.addEventListener("change", sync);
    else mq.addListener(sync);
    const onKey = (e) => { if (e.key === "Escape") setMobileNavOpen(false); };
    window.addEventListener("keydown", onKey);
    return () => {
      if (mq.removeEventListener) mq.removeEventListener("change", sync);
      else mq.removeListener(sync);
      window.removeEventListener("keydown", onKey);
    };
  }, []);
  const [auth, setAuth] = useA({ checked: false, enabled: false, allowRegister: true, authenticated: false, unreachable: false, remoteLocked: false, viaCf: false, username: "", role: "admin", callsign: "", pendingCallsign: "", pendingCount: 0 });
  const [devOp, setDevOp] = useA({ loaded: false, configured: true, name: "", callsign: "", locator: "" });
  const [weakKeyModal, setWeakKeyModal] = useA({ open: false, reason: "", code: "", key: "", generated: false, busy: false, copied: false, err: "" });
  const d = useLiveData(!singlePort);

  const loadOperator = () => {
    fetch(txApiBase() + "/api/operator", { cache: "no-store", headers: dashAuthHeaders() })
      .then((r) => (r.ok ? r.json() : null))
      .then((j) => {
        if (!j || !j.ok) return;
        setDevOp({
          loaded: true,
          configured: !!j.configured,
          name: j.name || "",
          callsign: j.callsign || "",
          locator: j.locator || "",
        });
      })
      .catch(() => {});
  };

  const refreshAuthStatus = () => {
    const isPrivateHost = /^(localhost|127\.|10\.|192\.168\.|172\.(1[6-9]|2\d|3[01])\.|.*\.local$)/i.test(location.hostname);
    fetch(txApiBase() + "/api/auth/status", { cache: "no-store", headers: dashAuthHeaders() })
      .then((r) => (r.ok ? r.json() : null))
      .then((a) => {
        if (a && a.ok) {
          const isRemoteLocked = !!a.remote_locked || (!a.enabled && (!a.authenticated || !!a.via_cf || !isPrivateHost));
          setAuth({
            checked: true,
            enabled: !!a.enabled,
            allowRegister: a.allow_register !== false,
            authenticated: isRemoteLocked ? false : !!a.authenticated,
            unreachable: false,
            remoteLocked: isRemoteLocked,
            viaCf: !!a.via_cf || !isPrivateHost,
            maiaAvailable: a.maia_available !== false,
            activeCore: a.active_core || "",
            activeMode: a.active_mode || (a.allstar_axi ? "allstar" : "dvbt"),
            username: a.username || "",
            role: isRemoteLocked ? "none" : (a.role || "admin"),
            callsign: isRemoteLocked ? "" : (a.callsign || ""),
            pendingCallsign: isRemoteLocked ? "" : (a.pending_callsign || ""),
            pendingCount: isRemoteLocked ? 0 : Number(a.pending_count || 0),
          });
          if (!isRemoteLocked && a.authenticated) loadOperator();
        } else {
          setAuth({ checked: true, enabled: true, allowRegister: true, authenticated: false, unreachable: true, remoteLocked: false, viaCf: !isPrivateHost, maiaAvailable: true, activeCore: "", activeMode: "dvbt", username: "", role: "none", callsign: "", pendingCallsign: "", pendingCount: 0 });
        }
      })
      .catch(() => {
        setAuth({ checked: true, enabled: true, allowRegister: true, authenticated: false, unreachable: true, remoteLocked: false, viaCf: !isPrivateHost, maiaAvailable: true, activeCore: "", activeMode: "dvbt", username: "", role: "none", callsign: "", pendingCallsign: "", pendingCount: 0 });
      });
  };

  useAE(() => {
    refreshAuthStatus();
    const onCore = () => refreshAuthStatus();
    window.addEventListener("tezuka-fpga-core-changed", onCore);
    return () => {
      window.removeEventListener("tezuka-fpga-core-changed", onCore);
    };
  }, []);

  const handleLogout = async () => {
    await fetch(txApiBase() + "/api/auth/logout", { method: "POST", headers: dashAuthHeaders({ "Content-Type": "application/json" }), body: "{}" }).catch(() => {});
    setDashAuthToken("");
    if (window.__DVBT_SINGLE_PORT__) { location.reload(); return; }
    setAuth((prev) => ({ ...prev, authenticated: false, username: "", role: "none", callsign: "", pendingCallsign: "", pendingCount: 0 }));
  };

  const handleAuthChanged = (next) => {
    if (next.token !== undefined) setDashAuthToken(next.token || "", 604800);
    refreshAuthStatus();
  };

  const op = {
    name: devOp.name || d.opName || "",
    callsign: devOp.callsign || d.opCallsign || "",
    locator: devOp.locator || d.opLocator || "",
  };
  const isAdminSession = !auth.enabled || auth.role === "admin";
  useAE(() => {
    if (!auth.checked || !auth.authenticated || !isAdminSession || auth.activeMode === "allstar") return;
    let dismissed = false;
    try { dismissed = sessionStorage.getItem("dvbt_weak_key_dismissed") === "1"; } catch (e) {}
    if (dismissed) return;
    fetch(txApiBase() + "/api/admin/tx_rf", { cache: "no-store", credentials: "same-origin", headers: dashAuthHeaders() })
      .then((r) => (r.ok ? r.json() : null))
      .then((j) => {
        if (j && j.ok && j.rtmp_key_weak) {
          setWeakKeyModal({
            open: true,
            reason: j.rtmp_key_reason || "Weak or default streaming key detected.",
            code: j.rtmp_key_code || "weak",
            key: j.rtmp_key || "",
            generated: false,
            busy: false,
            copied: false,
            err: "",
          });
        }
      })
      .catch(() => {});
  }, [auth.checked, auth.authenticated, isAdminSession]);

  const generateStrongRtmpKey = async () => {
    setWeakKeyModal((prev) => ({ ...prev, busy: true, err: "" }));
    try {
      const r = await fetch(txApiBase() + "/api/admin/tx_rf", {
        method: "POST",
        credentials: "same-origin",
        headers: dashAuthHeaders({ "Content-Type": "application/json" }),
        body: JSON.stringify({ rtmp_key_generate: true }),
      });
      const j = await r.json().catch(() => ({}));
      if (r.ok && j.ok && j.rtmp_key) {
        try { sessionStorage.removeItem("dvbt_weak_key_dismissed"); } catch (e) {}
        setWeakKeyModal({
          open: true,
          reason: "",
          code: "strong",
          key: j.rtmp_key,
          generated: true,
          busy: false,
          copied: false,
          err: "",
        });
      } else {
        setWeakKeyModal((prev) => ({ ...prev, busy: false, err: j.error || "Failed to generate new key" }));
      }
    } catch (e) {
      setWeakKeyModal((prev) => ({ ...prev, busy: false, err: "Could not reach SDR service" }));
    }
  };

  const dismissWeakKeyModal = () => {
    try { sessionStorage.setItem("dvbt_weak_key_dismissed", "1"); } catch (e) {}
    setWeakKeyModal((prev) => ({ ...prev, open: false }));
  };

  const copyModalKey = () => {
    if (!weakKeyModal.key) return;
    if (navigator.clipboard && navigator.clipboard.writeText) {
      navigator.clipboard.writeText(weakKeyModal.key).catch(() => {});
    }
    setWeakKeyModal((prev) => ({ ...prev, copied: true }));
    setTimeout(() => setWeakKeyModal((prev) => ({ ...prev, copied: false })), 1800);
  };
  const sidebarOp = isAdminSession
    ? op
    : { name: auth.username || "Account", callsign: auth.callsign || op.callsign || "—", locator: "" };
  const needsOperator = isAdminSession && ((devOp.loaded && !devOp.configured) || (!devOp.loaded && d.mqtt && !op.callsign));
  const handleOperatorSaved = (next) => {
    setDevOp({ loaded: true, configured: true, name: next.name || "", callsign: next.callsign || "", locator: next.locator || "" });
    if (needsOperator) setRoute(singlePort ? "dvbt_rx" : "dashboard");
  };
  // MIDI handling is scoped per-page for now (starting with SpectrumPage),
  // not run globally — see midi.jsx. The MIDI status page calls the hook
  // itself so it still works as a standalone diagnostic screen.

  // Merge live MQTT version fields over the build-time defaults
  const ver = {
    ...VER,
    model:  d.hwModel          || VER.model,
    serial: d.serial           || VER.serial,
    tezuka: d.fwVersion        || VER.tezuka,
    linux:  d.linuxVersion     || VER.linux,
    uboot:  d.ubootVersion     || VER.uboot,
    rootfs: d.buildrootVersion || VER.rootfs,
    iio:    d.iioVersion       || VER.iio,
    fpga:   d.fpgaVersion      || VER.fpga,
  };

  useAE(() => { location.hash = route; }, [route]);
  useAE(() => {
    const r = document.documentElement;
    r.style.setProperty("--accent", t.accent);
    r.style.setProperty("--accent-2", t.accent2);
    r.dataset.density = t.density;
  }, [t.accent, t.accent2, t.density]);

  const activeRole = auth.enabled ? auth.role : "admin";
  const activeMode = auth.activeMode || "dvbt";
  const isAllstarMode = activeMode === "allstar";
  const maiaAvailable = auth.maiaAvailable !== false;
  const canTx = roleCanTx(activeRole);
  const canMaia = roleCanMaia(activeRole) && maiaAvailable;
  const isPrivateClient = /^(localhost|127\.|10\.|192\.168\.|172\.(1[6-9]|2\d|3[01])\.|.*\.local$)/i.test(location.hostname);
  const viaCf = !!window.__DVBT_VIA_CF__ || !!auth.viaCf || !isPrivateClient;
  const hideTxPage = viaCf && !isAdminSession;
  const isAllstarRoute = (r) => ["allstar_node", "allstar_rf", "allstar_links", "allstar_dtmf"].includes(r);
  const isSystemRoute = (r) => ["versions", "network", "diagnostic", "calibrate", "kalibrate", "performance", "gpio", "persistent", "gps", "clkref", "midi", "reboot"].includes(r);
  const isRouteAllowedSinglePort = (r) => {
    if (isAllstarMode) {
      return isAllstarRoute(r) || ["docs", "operator"].includes(r) || (canMaia && r === "maiasdr");
    }
    return ["dvbt_rx", "docs", "operator"].includes(r) ||
      (canTx && r === "dvbt_webcam") ||
      (canTx && !hideTxPage && r === "dvbt_tx") ||
      (canMaia && r === "maiasdr");
  };
  const isRouteAllowedAllstarFull = (r) =>
    isAllstarRoute(r) || isSystemRoute(r) || ["docs", "operator"].includes(r) || (canMaia && r === "maiasdr");
  const effectiveRoute = singlePort
    ? (isRouteAllowedSinglePort(route) ? route : (isAllstarMode ? "allstar_node" : (isRouteAllowedSinglePort(startupApp) ? startupApp : (canTx ? "dvbt_webcam" : "dvbt_rx"))))
    : (isAllstarMode ? (isRouteAllowedAllstarFull(route) ? route : "allstar_node") : (isAllstarRoute(route) ? "dashboard" : route));
  const navItems = getNavForSession(singlePort, activeRole, hideTxPage, activeMode, maiaAvailable);

  // When returning to DVB-T Webcam or DVB-T Receiver from an RF-altering page (e.g., Maia SDR / Spectrum),
  // restore the shared 6.857143 MSPS clock (and the user's first saved RX preset if configured).
  const prevRouteRef = React.useRef(null);
  useAE(() => {
    if (!auth.checked || !auth.authenticated) return;
    const prev = prevRouteRef.current;
    prevRouteRef.current = effectiveRoute;
    const rfPages = ["maiasdr", "spectrum", "radioastro", "classifier", "radio"];
    if (!canTx || prev === null || prev === effectiveRoute || !rfPages.includes(prev)) return;
    if (effectiveRoute !== "dvbt_webcam" && effectiveRoute !== "dvbt_rx") return;
    const ac = new AbortController();
    const base = rxApiBase();
    Promise.all([
      fetch(base + "/api/status", { cache: "no-store", credentials: "same-origin", headers: dashAuthHeaders(), signal: ac.signal }).then((r) => (r.ok ? r.json() : null)).catch(() => null),
      fetch(txApiBase() + "/api/presets", { cache: "no-store", credentials: "same-origin", headers: dashAuthHeaders(), signal: ac.signal }).then((r) => (r.ok ? r.json() : null)).catch(() => null),
    ])
      .then(([s, pj]) => {
        if (!s || !s.ok || ac.signal.aborted) return;
        if (!isAdminSession && s.net_lock) return;
        const firstRx = (pj && pj.ok && Array.isArray(pj.rx) && pj.rx.length > 0) ? pj.rx[0] : null;
        const fsOk = Math.abs(Number(s.fs_hz || 0) - 6857143) < 100;
        if (firstRx && Number(firstRx.freq_mhz) >= 70 && Number(firstRx.freq_mhz) <= 6000) {
          const wantHz = Math.round(Number(firstRx.freq_mhz) * 1e6);
          const alreadySet = fsOk && Math.abs(Number(s.freq_hz || 0) - wantHz) < 5000;
          if (alreadySet) return;
          return fetch(base + "/api/config", {
            method: "POST",
            credentials: "same-origin",
            headers: dashAuthHeaders({ "Content-Type": "application/json" }),
            signal: ac.signal,
            body: JSON.stringify({
              freq_mhz: Number(firstRx.freq_mhz),
              bw_mhz: Number(firstRx.bw_mhz) || 6,
              fec_rate: firstRx.fec_rate || "1/2",
              gi_sel: Number(firstRx.gi_sel || 0),
              gain_mode: s.gain_mode || "slow_attack",
              gain_db: Math.round(Number(s.gain_db || 50)),
            }),
          });
        }
        if (fsOk) return;
        return fetch(base + "/api/config", {
          method: "POST",
          credentials: "same-origin",
          headers: dashAuthHeaders({ "Content-Type": "application/json" }),
          signal: ac.signal,
          body: JSON.stringify({
            bw_mhz: (s.fpga && s.fpga.decim3) ? 2 : 6,
            fec_rate: s.fec_rate || "1/2",
            gi_sel: Number(s.gi_sel || 0),
            gain_mode: s.gain_mode || "slow_attack",
            gain_db: Math.round(Number(s.gain_db || 50)),
          }),
        });
      })
      .catch(() => {});
    return () => { try { ac.abort(); } catch (e) {} };
  }, [effectiveRoute, auth.checked, auth.authenticated, canTx, isAdminSession]);

  const page = () => {
    if (needsOperator) return <Operator d={d} operator={op} firstRun={true} apiBase={txApiBase()} auth={auth} hideTxPage={hideTxPage} startupApp={startupApp} onStartupAppChange={handleStartupAppChange} onAuthChanged={handleAuthChanged} onSaved={handleOperatorSaved} />;
    if (isAllstarMode) {
      switch (effectiveRoute) {
        case "allstar_node":  return <AllstarNodePage isAdmin={isAdminSession} canOperate={canTx} />;
        case "allstar_rf":    return <AllstarRfPage isAdmin={isAdminSession} />;
        case "allstar_links": return <AllstarLinksPage isAdmin={isAdminSession} />;
        case "allstar_dtmf":  return <AllstarDtmfPage isAdmin={isAdminSession} />;
        case "maiasdr":       return (
          <div className="page">
            <Card title="Maia SDR Unavailable in AllStar Mode" className="span-12">
              <p className="dim" style={{ margin: "0 0 12px", lineHeight: 1.55 }}>
                Maia SDR shares the AD9361 transceiver and would retune the radio away from your AllStar Hotspot frequency.
                Switch to a DVB-T / Maia FPGA core in <b>Operator → FPGA Core Selector</b> whenever you want to use Maia SDR.
              </p>
              <div style={{ display: "flex", gap: 8, flexWrap: "wrap" }}>
                <button type="button" className="btn primary" onClick={() => setRoute("allstar_node")}>Back to AllStar Node</button>
                <button type="button" className="btn ghost" onClick={() => setRoute("operator")}>Open FPGA Core Selector</button>
              </div>
            </Card>
          </div>
        );
        case "operator":      return <Operator d={d} operator={op} firstRun={false} apiBase={txApiBase()} auth={auth} hideTxPage={hideTxPage} startupApp={startupApp} onStartupAppChange={handleStartupAppChange} onAuthChanged={handleAuthChanged} onSaved={handleOperatorSaved} />;
        case "docs":          return <Documentation singlePort={singlePort} isAdmin={isAdminSession} />;
        case "versions":      return !singlePort ? <Versions ver={ver} /> : <AllstarNodePage isAdmin={isAdminSession} canOperate={canTx} />;
        case "network":       return !singlePort ? <Network d={d} /> : <AllstarNodePage isAdmin={isAdminSession} canOperate={canTx} />;
        case "diagnostic":    return !singlePort ? <Diagnostic d={d} /> : <AllstarNodePage isAdmin={isAdminSession} canOperate={canTx} />;
        case "calibrate":     return !singlePort ? <Calibrate d={d} navigate={setRoute} /> : <AllstarNodePage isAdmin={isAdminSession} canOperate={canTx} />;
        case "kalibrate":     return !singlePort ? <Kalibrate d={d} /> : <AllstarNodePage isAdmin={isAdminSession} canOperate={canTx} />;
        case "performance":   return !singlePort ? <Performance d={d} /> : <AllstarNodePage isAdmin={isAdminSession} canOperate={canTx} />;
        case "gpio":          return !singlePort ? <GPIO d={d} /> : <AllstarNodePage isAdmin={isAdminSession} canOperate={canTx} />;
        case "persistent":    return !singlePort ? <Persistent d={d} /> : <AllstarNodePage isAdmin={isAdminSession} canOperate={canTx} />;
        case "gps":           return !singlePort ? <GpsPage d={d} /> : <AllstarNodePage isAdmin={isAdminSession} canOperate={canTx} />;
        case "clkref":        return !singlePort ? <ClockRef d={d} /> : <AllstarNodePage isAdmin={isAdminSession} canOperate={canTx} />;
        case "midi":          return !singlePort ? <MidiPage d={d} /> : <AllstarNodePage isAdmin={isAdminSession} canOperate={canTx} />;
        case "reboot":        return !singlePort ? <Reboot d={d} ver={ver} /> : <AllstarNodePage isAdmin={isAdminSession} canOperate={canTx} />;
        default:              return <AllstarNodePage isAdmin={isAdminSession} canOperate={canTx} />;
      }
    }
    if (singlePort) {
      switch (effectiveRoute) {
        case "dvbt_webcam": return canTx ? <DvbtWebcamPage /> : <DvbtRxPage />;
        case "dvbt_rx": return <DvbtRxPage />;
        case "dvbt_tx": return (canTx && !hideTxPage) ? <DvbtTxPage /> : (canTx ? <DvbtWebcamPage /> : <DvbtRxPage />);
        case "maiasdr": return canMaia ? <MaiaSdr /> : <DvbtRxPage />;
        case "operator": return <Operator d={d} operator={op} firstRun={false} apiBase={txApiBase()} auth={auth} hideTxPage={hideTxPage} startupApp={startupApp} onStartupAppChange={handleStartupAppChange} onAuthChanged={handleAuthChanged} onSaved={handleOperatorSaved} />;
        case "docs": return <Documentation singlePort={true} isAdmin={isAdminSession} />;
        default: return canTx ? <DvbtWebcamPage /> : <DvbtRxPage />;
      }
    }
    switch (route) {
      case "dashboard": return <Dashboard d={d} ver={ver} />;
      case "spectrum": return <SpectrumPage d={d} />;
      case "radioastro": return <RadioAstronomyPage d={d} />;
      case "classifier": return <ClassifierPage d={d} />;
      case "dvbt_rx": return <DvbtRxPage />;
      case "dvbt_tx": return <DvbtTxPage />;
      case "dvbt_webcam": return <DvbtWebcamPage />;
      case "transverter": return <Transverter d={d} />;
      case "iqtape": return <IQTape d={d} />;
      case "siggen": return <SigGen d={d} callsign={op.callsign} />;
      case "rftest": return <RfTest d={d} />;
      case "calibrate": return <Calibrate d={d} navigate={setRoute} />;
      case "analysis": return <Analysis d={d} />;
      case "webtioune": return <Webtioune d={d} />;
      case "arch": return <Architecture d={d} />;
      case "maiasdr": return <MaiaSdr />;
      case "versions": return <Versions ver={ver} />;
      case "network": return <Network d={d} />;
      case "diagnostic": return <Diagnostic d={d} />;
      case "kalibrate": return <Kalibrate d={d} />;
      case "performance": return <Performance d={d} />;
      case "gpio": return <GPIO d={d} />;
      case "persistent": return <Persistent d={d} />;
      case "gps": return <GpsPage d={d} />;
      case "clkref": return <ClockRef d={d} />;
      case "midi": return <MidiPage d={d} />;
      case "reboot": return <Reboot d={d} ver={ver} />;
      case "operator": return <Operator d={d} operator={op} firstRun={false} apiBase={txApiBase()} auth={auth} hideTxPage={hideTxPage} startupApp={startupApp} onStartupAppChange={handleStartupAppChange} onAuthChanged={handleAuthChanged} onSaved={handleOperatorSaved} />;
      case "radio": return <RadioPage d={d} />;
      case "docs": return <Documentation singlePort={false} isAdmin={isAdminSession} />;
      default: return <Dashboard d={d} ver={ver} />;
    }
  };

  if (!auth.checked) {
    return (
      <div style={{ minHeight: "100vh", display: "flex", alignItems: "center", justifyContent: "center", background: "var(--bg)", color: "var(--dim)", fontFamily: "IBM Plex Mono, monospace", fontSize: "0.85rem" }}>
        Checking station authentication...
      </div>
    );
  }

  if (auth.unreachable) {
    return (
      <div style={{ minHeight: "100vh", display: "flex", alignItems: "center", justifyContent: "center", padding: 20, background: "var(--bg)" }}>
        <div style={{ width: "100%", maxWidth: 460, background: "var(--panel)", border: "1px solid var(--border)", borderRadius: 12, padding: 24 }}>
          <h2 style={{ margin: "0 0 8px", fontSize: "1.05rem" }}>Service Unavailable</h2>
          <p className="dim" style={{ margin: "0 0 12px", fontSize: "0.86rem", lineHeight: 1.5 }}>
            Could not reach the station service. Verify the device is online and try again.
          </p>
          <button className="btn primary" onClick={() => location.reload()}>Retry</button>
        </div>
      </div>
    );
  }

  if (auth.remoteLocked) {
    return (
      <div style={{ minHeight: "100vh", display: "flex", alignItems: "center", justifyContent: "center", padding: 20, background: "var(--bg)" }}>
        <div style={{ width: "100%", maxWidth: 460, background: "var(--panel)", border: "1px solid rgba(255,90,90,0.45)", borderRadius: 12, padding: 24, boxShadow: "0 12px 32px rgba(0,0,0,0.45)" }}>
          <div style={{ marginBottom: 10 }}><Pill tone="bad" dot>Remote Access Locked</Pill></div>
          <h2 style={{ margin: "0 0 8px", fontSize: "1.05rem" }}>Password Setup Required on LAN</h2>
          <p className="dim" style={{ margin: "0 0 12px", fontSize: "0.86rem", lineHeight: 1.5 }}>
            Password protection is not yet enabled on this LibreSDR. Remote access (Cloudflare Tunnel / reverse proxy / internet) is automatically blocked on fresh installs.
          </p>
          <p className="dim" style={{ margin: "0 0 16px", fontSize: "0.84rem", lineHeight: 1.5 }}>
            Connect from your <b>local network (LAN)</b>, open <b>Operator → Access Control &amp; Account Review</b>, enable password protection, and then reload this page.
          </p>
          <button className="btn primary" onClick={() => location.reload()}>Reload</button>
        </div>
      </div>
    );
  }

  if (auth.enabled && !auth.authenticated) {
    return (
      <LoginGate
        apiBase={txApiBase()}
        allowRegister={auth.allowRegister}
        onLoggedIn={() => refreshAuthStatus()}
      />
    );
  }

  return (
    <div className="app" data-density={t.density}>
      <Sidebar
        route={effectiveRoute}
        setRoute={(r) => setRoute(r)}
        collapsed={isMobile ? false : collapsed}
        mobileOpen={isMobile && mobileNavOpen}
        onCloseMobile={() => setMobileNavOpen(false)}
        labels={t.labels}
        operator={sidebarOp}
        authEnabled={auth.enabled}
        pendingCount={auth.pendingCount}
        onLogout={handleLogout}
        navItems={navItems}
        activeMode={activeMode}
      />
      <div className="main">
        <Topbar
          onMenu={() => (isMobile ? setMobileNavOpen((o) => !o) : setCollapsed((c) => !c))}
          route={effectiveRoute}
          mqtt={d.mqtt}
          ver={ver}
          singlePort={singlePort}
          auth={auth}
          activeMode={activeMode}
        />
        <div className="scroll" key={effectiveRoute}>{page()}</div>
      </div>

      {weakKeyModal.open && (
        <div style={{ position: "fixed", inset: 0, zIndex: 9999, background: "rgba(0,0,0,0.74)", display: "flex", alignItems: "center", justifyContent: "center", padding: 20 }}>
          <div style={{ width: "100%", maxWidth: 490, background: "var(--panel)", border: `1px solid ${weakKeyModal.generated ? "var(--ok)" : "var(--bad)"}`, borderRadius: 12, padding: 22, boxShadow: "0 18px 48px rgba(0,0,0,0.6)" }}>
            {!weakKeyModal.generated ? (
              <>
                <div style={{ display: "flex", alignItems: "center", justifyContent: "space-between", gap: 10, marginBottom: 10 }}>
                  <h2 style={{ margin: 0, fontSize: "1.05rem", color: "var(--bad)" }}>Weak Streaming Key Detected</h2>
                  <Pill tone="bad" dot>Brute-Force Risk</Pill>
                </div>
                <p style={{ margin: "0 0 10px", fontSize: "0.86rem", lineHeight: 1.5, color: "var(--text)" }}>
                  Your configured OBS / RTMP stream key (<code className="mono">{weakKeyModal.key || "—"}</code>) failed security validation:
                </p>
                <div className="mono" style={{ fontSize: "0.8rem", padding: "10px 12px", borderRadius: 8, background: "rgba(255,90,90,0.10)", border: "1px solid rgba(255,90,90,0.35)", marginBottom: 14, lineHeight: 1.45 }}>
                  {weakKeyModal.reason}
                </div>
                <p className="dim" style={{ margin: "0 0 16px", fontSize: "0.81rem", lineHeight: 1.45 }}>
                  An attacker who guesses your RTMP stream key can hijack streaming ingest. Generate a random 20-character key now and update OBS Studio.
                </p>
                {weakKeyModal.err && <div style={{ marginBottom: 10 }}><Pill tone="warn" dot>{weakKeyModal.err}</Pill></div>}
                <div style={{ display: "flex", gap: 8, flexWrap: "wrap", justifyContent: "flex-end" }}>
                  <button type="button" className="btn ghost" onClick={dismissWeakKeyModal}>Dismiss</button>
                  <button type="button" className="btn ghost" onClick={() => { dismissWeakKeyModal(); setRoute("operator"); }}>Security Settings</button>
                  <button type="button" className="btn primary" disabled={weakKeyModal.busy} onClick={generateStrongRtmpKey}>
                    {weakKeyModal.busy ? "Generating..." : "Generate Strong Random Key"}
                  </button>
                </div>
              </>
            ) : (
              <>
                <div style={{ display: "flex", alignItems: "center", justifyContent: "space-between", gap: 10, marginBottom: 10 }}>
                  <h2 style={{ margin: 0, fontSize: "1.05rem", color: "var(--ok)" }}>Strong Stream Key Active</h2>
                  <Pill tone="ok" dot>Protected</Pill>
                </div>
                <p style={{ margin: "0 0 10px", fontSize: "0.86rem", lineHeight: 1.5 }}>
                  A new 20-character random OBS / RTMP stream key has been saved on the SDR and the RTMP listener has restarted:
                </p>
                <div style={{ display: "flex", alignItems: "center", gap: 8, padding: "10px 12px", borderRadius: 8, background: "var(--inset)", border: "1px solid var(--border)", marginBottom: 10 }}>
                  <code className="mono" style={{ flex: 1, fontSize: "0.95rem", fontWeight: 700, wordBreak: "break-all" }}>{weakKeyModal.key}</code>
                  <button type="button" className="btn ghost" onClick={copyModalKey}>{weakKeyModal.copied ? "Copied!" : "Copy"}</button>
                </div>
                <div className="mono dim" style={{ fontSize: "0.78rem", marginBottom: 16 }}>
                  OBS Server: rtmp://{location.hostname}:1935/live
                </div>
                <div style={{ display: "flex", justifyContent: "flex-end" }}>
                  <button type="button" className="btn primary" onClick={() => setWeakKeyModal((prev) => ({ ...prev, open: false }))}>Done</button>
                </div>
              </>
            )}
          </div>
        </div>
      )}
    </div>
  );
}

ReactDOM.createRoot(document.getElementById("root")).render(<App />);
