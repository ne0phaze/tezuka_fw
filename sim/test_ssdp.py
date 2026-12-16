#!/usr/bin/env python3
"""
Tests for sw/dvbt_ssdpd.c (SSDP + device.json + avahi service file).
Runs the daemon on this host (-L: also serve loopback) next to a host TX
daemon so the 'present' flags and token secrecy can be checked.

Usage: python3 sim/test_ssdp.py [--ssdpd sim/dvbt_ssdpd] [--txd sim/dvbt_tx_daemon]
"""
import argparse
import json
import os
import shutil
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import urllib.request

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))
import dvbt_discover as dd  # noqa: E402

FAILS = []


def check(c, what):
    print(("  PASS " if c else "  FAIL ") + what)
    if not c:
        FAILS.append(what)


def msearch(st, unicast="127.0.0.1", mx=1, timeout=1.5):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(0.2)
    s.bind(("", 0))
    s.sendto((f"M-SEARCH * HTTP/1.1\r\nHOST: {unicast}:1900\r\nMAN: \"ssdp:discover\"\r\n"
              f"MX: {mx}\r\nST: {st}\r\n\r\n").encode(), (unicast, 1900))
    out = []
    end = time.time() + timeout
    while time.time() < end:
        try:
            d, _ = s.recvfrom(2048)
            out.append(dd.parse_headers(d)[1])
        except socket.timeout:
            pass
    s.close()
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ssdpd", default=os.path.join(ROOT, "sim/dvbt_ssdpd"))
    ap.add_argument("--txd", default=os.path.join(ROOT, "sim/dvbt_tx_daemon"))
    a = ap.parse_args()
    tmp = tempfile.mkdtemp(prefix="ssdp_")
    cfg, sysd, av = (os.path.join(tmp, x) for x in ("cfg", "sys", "avahi"))
    for d in (cfg, sysd, av):
        os.makedirs(d)
    for f in ("out_voltage0_hardwaregain", "out_altvoltage1_TX_LO_powerdown"):
        open(os.path.join(sysd, f), "w").write("0\n")
    # Stale legacy file: the operator profile must win over it.
    open(os.path.join(cfg, "tx_callsign.txt"), "w").write("OLDCALL_SDR\n")
    open(os.path.join(cfg, "operator.json"), "w").write(
        '{"configured":true,"name":"Test","callsign":"N0CALL","locator":"AA00aa"}\n')
    open(os.path.join(cfg, "auth.json"), "w").write('{"enabled":true,"allow_register":false}\n')

    # Listener for NOTIFY (must be up before the daemon starts)
    notifies = []
    stop = threading.Event()

    def listen():
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind(("", 1900))
        s.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP,
                     struct.pack("4s4s", socket.inet_aton(dd.SSDP_ADDR), socket.inet_aton("0.0.0.0")))
        s.settimeout(0.2)
        while not stop.is_set():
            try:
                d, _ = s.recvfrom(2048)
                st, h = dd.parse_headers(d)
                if st.startswith("NOTIFY"):
                    notifies.append(h)
            except socket.timeout:
                pass
        s.close()

    th = threading.Thread(target=listen)
    th.start()
    time.sleep(0.3)

    txd = subprocess.Popen([a.txd, "-p", "18089", "-f", "0"],  # upstream daemon: -p/-f only
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    sd = subprocess.Popen([a.ssdpd, "-c", cfg, "-L", "-A", av, "-R", "18088", "-T", "18089"],
                          stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        time.sleep(1.5)
        print("=== SSDP search targets ===")
        uuid = open(os.path.join(cfg, "device_uuid")).read().strip()
        r = msearch("ssdp:all")
        sts = sorted(h.get("ST") for h in r)
        check(len(r) == 5, f"ssdp:all -> 5 responses ({sts})")
        r = msearch(dd.DEVICE_TYPE)
        check(len(r) == 1 and r[0]["USN"] == f"uuid:{uuid}::{dd.DEVICE_TYPE}", "device type -> 1 response, correct USN")
        check(r and r[0]["LOCATION"] == "http://127.0.0.1:8087/description.xml", "LOCATION uses receiving interface IP")
        check(r and "X-DVBT-DEVICE-JSON" in r[0] and "BOOTID.UPNP.ORG" in r[0], "X-DVBT-DEVICE-JSON + BOOTID headers")
        check(len(msearch("upnp:rootdevice")) == 1, "upnp:rootdevice -> 1 response")
        check(len(msearch(f"uuid:{uuid}")) == 1, "uuid:<uuid> -> 1 response")
        check(len(msearch("urn:schemas-tezuka-dvbt:service:DvbtTx:1")) == 1, "TX service type -> 1 response")
        check(len(msearch("urn:schemas-tezuka-dvbt:device:DvbtTransceiver:2")) == 0, "higher version -> no response")
        check(len(msearch("urn:schemas-upnp-org:device:MediaRenderer:1")) == 0, "foreign type -> no response")

        print("=== device.json / description.xml ===")
        dj = json.loads(urllib.request.urlopen("http://127.0.0.1:8087/device.json", timeout=2).read())
        check(dj["schema"] == 1 and dj["uuid"] == uuid and dj["callsign"] == "N0CALL",
              "device.json identity (callsign from operator.json, not tx_callsign.txt)")
        check(dj["friendly_name"].startswith("N0CALL DVB-T"), f"friendly name ({dj['friendly_name']})")
        au = dj.get("auth", {})
        check(au.get("type") == "pairing" and au.get("enabled") is True and au.get("pairing") is True
              and au.get("pair", "").endswith(":18089/api/pair")
              and au.get("status", "").endswith(":18089/api/pair/status")
              and au.get("code_page", "").endswith(":18089/pair")
              and au.get("login", "").endswith(":18089/api/auth/login")
              and au.get("auth_status", "").endswith(":18089/api/auth/status"),
              "auth: pairing + session endpoints advertised by default")
        open(os.path.join(cfg, "auth.json"), "w").write('{"enabled":true,"allow_register":false,"pairing":false}\n')
        dj2 = json.loads(urllib.request.urlopen("http://127.0.0.1:8087/device.json", timeout=2).read())
        au2 = dj2.get("auth", {})
        check(au2.get("type") == "session" and au2.get("enabled") is True and au2.get("pairing") is False
              and au2.get("login", "").endswith(":18089/api/auth/login")
              and au2.get("status", "").endswith(":18089/api/auth/status"),
              "auth: session fallback advertised when pairing:false")
        open(os.path.join(cfg, "auth.json"), "w").write('{"enabled":true,"allow_register":false}\n')
        check("X-TX-Token" not in json.dumps(dj), "no legacy X-TX-Token auth advertised")
        check(dj["services"]["tx"]["present"] is True, "TX present (daemon running)")
        check(dj["services"]["rx"]["present"] is False, "RX not present (no daemon)")
        xml = urllib.request.urlopen("http://127.0.0.1:8087/description.xml", timeout=2).read().decode()
        check(f"<UDN>uuid:{uuid}</UDN>" in xml and dd.DEVICE_TYPE in xml, "description.xml UDN + deviceType")
        blob = json.dumps(dj) + xml + open(os.path.join(av, "tezuka-dvbt.service")).read()
        tok_path = os.path.join(cfg, "tx_token")  # only daemons with token auth create it
        if os.path.exists(tok_path):
            token = open(tok_path).read().strip()
            check(token not in blob, "TX token never published")
        svc = open(os.path.join(av, "tezuka-dvbt.service")).read()
        check("_tezuka-dvbt._tcp" in svc and "<port>8087</port>" in svc and uuid in svc, "avahi DNS-SD service file")

        print("=== NOTIFY ===")
        alive = [h for h in notifies if h.get("NTS") == "ssdp:alive"]
        check(any(h.get("NT") == dd.DEVICE_TYPE for h in alive), f"ssdp:alive announcements seen ({len(alive)})")
        sd.send_signal(signal.SIGTERM)
        sd.wait(3)
        time.sleep(0.5)
        bye = [h for h in notifies if h.get("NTS") == "ssdp:byebye"]
        check(any(h.get("NT") == dd.DEVICE_TYPE for h in bye), f"ssdp:byebye on exit ({len(bye)})")
    finally:
        stop.set()
        th.join()
        for p in (sd, txd):
            if p.poll() is None:
                p.terminate()
                p.wait(3)
        shutil.rmtree(tmp, ignore_errors=True)
    print("SSDP TESTS: " + ("PASS" if not FAILS else f"FAIL ({len(FAILS)})"))
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
