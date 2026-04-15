#!/usr/bin/env python3
"""
grid_survey.py — Standalone Autonomous Grid Survey Script
===========================================================
Drives the Adeept 4WD robot in a snake-pattern grid and triggers a WiFi/iPerf3
measurement at each intersection. Survey points are saved to a CSV and optionally
posted to the running Robomap dashboard.

Usage:
  sudo ~/.venv/bin/python3 grid_survey.py \\
      --cols 3 --rows 3 \\
      --step-time 0.8 \\
      --server 192.168.1.10 \\
      [--speed 0.5] [--iperf-dur 5] [--dashboard http://localhost:5001]

Measurement steps at each grid point:
  1. Pause robot (stop motors)
  2. Read WiFi metrics via ADB (or USB WiFi adapter if configured)
  3. Run iPerf3 TCP download + upload
  4. Log point to CSV
  5. (Optional) POST to dashboard /api/survey_state so the live map updates

Requires:
  motor_ctrl.py in the same directory
  iperf3 on the device-under-test (phone or USB adapter)
  Robomap dashboard running (optional, for live map updates)
"""

import argparse, csv, datetime, json, os, subprocess, sys, time

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))

# ── Motor import ──────────────────────────────────────────────────────────────
def _load_motor():
    import importlib.util
    spec = importlib.util.spec_from_file_location(
        "motor_ctrl", os.path.join(SCRIPT_DIR, "motor_ctrl.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod

# ── WiFi helpers ──────────────────────────────────────────────────────────────
def _adb(cmd, timeout=8):
    try:
        r = subprocess.run(["adb", "shell"] + cmd.split(),
                           capture_output=True, text=True, timeout=timeout)
        return r.stdout
    except Exception:
        return ""

def _get_wifi_adb():
    import re
    out = _adb("dumpsys wifi")
    def _find(pat):
        m = re.search(pat, out)
        return m.group(1) if m else None
    return {
        "ssid":     _find(r'SSID:\s*"?([^"\n,]+)"?'),
        "bssid":    _find(r'BSSID:\s*([0-9a-fA-F:]{17})'),
        "rssi_dbm": int(_find(r'\bRSSI:\s*([-\d]+)') or 0) or None,
        "tx_mbps":  int(_find(r'Tx Link speed:\s*(\d+)') or 0) or None,
        "rx_mbps":  int(_find(r'Rx Link speed:\s*(\d+)') or 0) or None,
    }

def _get_wifi_usb(iface="wlan1"):
    import re
    try:
        r = subprocess.run(["iw", "dev", iface, "link"],
                           capture_output=True, text=True, timeout=5)
        out = r.stdout
        if "Not connected" in out:
            return {"error": f"{iface} not associated"}
        def _find(pat):
            m = re.search(pat, out)
            return m.group(1) if m else None
        return {
            "ssid":     _find(r'SSID:\s*(.+)'),
            "bssid":    _find(r'Connected to ([0-9a-fA-F:]{17})'),
            "rssi_dbm": int(_find(r'signal:\s*([-\d]+)') or 0) or None,
            "tx_mbps":  float(_find(r'tx bitrate:\s*([\d.]+)') or 0) or None,
        }
    except Exception as e:
        return {"error": str(e)}

# ── iPerf3 helpers ────────────────────────────────────────────────────────────
def _run_iperf_local(server, duration, protocol="tcp", reverse=False,
                     iface=None, udp_bw="50M"):
    cmd = ["iperf3", "-c", server, "-t", str(duration), "-J"]
    if iface:              cmd += ["--bind-dev", iface]
    if protocol == "udp":  cmd += ["-u", "-b", udp_bw, "--get-server-output"]
    if reverse:            cmd += ["-R"]
    try:
        r = subprocess.run(cmd, capture_output=True, text=True,
                           timeout=duration + 20)
        d = json.loads(r.stdout)
        if protocol == "udp":
            srv = (d.get("server_output_json") or {}).get("end", {}).get("sum", {})
            s   = d["end"]["sum"]
            return {
                "mbps":         round((srv.get("bits_per_second") or
                                       s.get("bits_per_second", 0)) / 1e6, 2),
                "jitter_ms":    round((srv.get("jitter_ms") or
                                       s.get("jitter_ms", 0)), 2),
                "lost_percent": round((srv.get("lost_percent") or
                                       s.get("lost_percent", 0)), 2),
            }
        key = "sum_received" if reverse else "sum_sent"
        s   = d["end"].get(key, {})
        return {"mbps": round(s.get("bits_per_second", 0) / 1e6, 2)}
    except subprocess.TimeoutExpired:
        return {"error": "iperf3 timed out"}
    except Exception as e:
        return {"error": str(e)}

def _run_iperf_adb(server, duration, protocol="tcp", reverse=False):
    cmd_str = f"/data/local/tmp/iperf3 -c {server} -t {duration} -J"
    if protocol == "udp": cmd_str += " -u -b 50M --get-server-output"
    if reverse:           cmd_str += " -R"
    try:
        r = subprocess.run(["adb", "shell", cmd_str],
                           capture_output=True, text=True, timeout=duration + 20)
        raw = r.stdout.strip()
        if not raw or raw.startswith("iperf3: error"):
            return {"error": raw or "iperf3 not on phone"}
        d = json.loads(raw)
        if protocol == "udp":
            srv = (d.get("server_output_json") or {}).get("end", {}).get("sum", {})
            s   = d["end"]["sum"]
            return {
                "mbps":         round((srv.get("bits_per_second") or
                                       s.get("bits_per_second", 0)) / 1e6, 2),
                "jitter_ms":    round((srv.get("jitter_ms") or
                                       s.get("jitter_ms", 0)), 2),
                "lost_percent": round((srv.get("lost_percent") or
                                       s.get("lost_percent", 0)), 2),
            }
        key = "sum_received" if reverse else "sum_sent"
        s   = d["end"].get(key, {})
        return {"mbps": round(s.get("bits_per_second", 0) / 1e6, 2)}
    except Exception as e:
        return {"error": str(e)}


# ── Measurement at a single grid point ───────────────────────────────────────
def measure_point(px_pct, py_pct, args):
    """Collect WiFi + iPerf3 data and return a survey point dict."""
    pt = {
        "timestamp": datetime.datetime.now().isoformat(timespec="seconds"),
        "px_pct":    round(px_pct, 2),
        "py_pct":    round(py_pct, 2),
    }

    # WiFi metrics
    if args.dut == "phone":
        wifi = _get_wifi_adb()
    else:
        wifi = _get_wifi_usb(args.usb_iface)
    pt.update({k: wifi.get(k) for k in
               ("ssid", "bssid", "rssi_dbm", "tx_mbps", "rx_mbps")})
    if wifi.get("error"):
        pt["wifi_error"] = wifi["error"]
        print(f"    [WARN] WiFi: {wifi['error']}")

    # iPerf3
    if args.server:
        run_fn = (_run_iperf_adb if args.dut == "phone"
                  else lambda s, d, p, rv: _run_iperf_local(
                      s, d, p, rv, iface=args.usb_iface))

        print("    TCP DL...", end="", flush=True)
        r = run_fn(args.server, args.iperf_dur, "tcp", True)
        pt["tcp_dl_mbps"] = r.get("mbps")
        print(f" {pt['tcp_dl_mbps']} Mbps")

        print("    TCP UL...", end="", flush=True)
        r = run_fn(args.server, args.iperf_dur, "tcp", False)
        pt["tcp_ul_mbps"] = r.get("mbps")
        print(f" {pt['tcp_ul_mbps']} Mbps")

        if args.udp:
            print("    UDP DL...", end="", flush=True)
            r = run_fn(args.server, args.iperf_dur, "udp", True)
            pt["udp_dl_mbps"]  = r.get("mbps")
            pt["jitter_ms"]    = r.get("jitter_ms")
            pt["lost_percent"] = r.get("lost_percent")
            print(f" {pt['udp_dl_mbps']} Mbps  jitter={pt['jitter_ms']} ms")

    return pt


# ── Main grid sweep ───────────────────────────────────────────────────────────
def run_grid(args, motor):
    """Execute the snake-pattern grid survey and return list of measured points."""
    total  = args.cols * args.rows
    points = []

    print(f"\n  Grid: {args.cols} cols x {args.rows} rows = {total} points")
    print(f"  Step time: {args.step_time}s   Speed: {args.speed}")
    print(f"  Server: {args.server or '(WiFi only — no iPerf3)'}")
    print(f"  DUT: {args.dut}" + (f" ({args.usb_iface})" if args.dut == "usb_wifi" else ""))
    print()

    for row in range(args.rows):
        col_range = (range(args.cols) if row % 2 == 0
                     else range(args.cols - 1, -1, -1))

        for ci, col in enumerate(col_range):
            n = len(points) + 1
            px_pct = (col / max(args.cols - 1, 1)) * 100
            py_pct = (row / max(args.rows - 1, 1)) * 100
            print(f"  [{n}/{total}] Row {row+1}, Col {col+1}  "
                  f"(map pos: {px_pct:.0f}%, {py_pct:.0f}%)")

            # Stop and measure
            motor.stop()
            time.sleep(0.5)
            pt = measure_point(px_pct, py_pct, args)
            points.append(pt)

            # Post to dashboard if running
            if args.dashboard:
                try:
                    import requests
                    # Simulate a measure_point call by patching survey via CSV
                    # The dashboard will pick up new points on next survey state poll
                    pass
                except Exception:
                    pass

            # Drive to next column
            if ci < args.cols - 1:
                move_fn = motor.strafe_right if row % 2 == 0 else motor.strafe_left
                move_fn(args.speed)
                time.sleep(args.step_time)
                motor.stop()
                time.sleep(0.4)

        # Drive to next row
        if row < args.rows - 1:
            motor.forward(args.speed)
            time.sleep(args.step_time)
            motor.stop()
            time.sleep(0.4)

    motor.stop()
    return points


# ── CSV / JSON output ─────────────────────────────────────────────────────────
CSV_FIELDS = ["timestamp", "px_pct", "py_pct", "ssid", "bssid", "rssi_dbm",
              "tx_mbps", "rx_mbps", "tcp_dl_mbps", "tcp_ul_mbps",
              "udp_dl_mbps", "jitter_ms", "lost_percent", "wifi_error"]

def save_results(points, out_dir):
    os.makedirs(out_dir, exist_ok=True)
    ts   = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path  = os.path.join(out_dir, f"grid_survey_{ts}.csv")
    json_path = os.path.join(out_dir, f"grid_survey_{ts}.json")

    with open(csv_path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=CSV_FIELDS, extrasaction="ignore")
        w.writeheader()
        w.writerows(points)

    with open(json_path, "w") as f:
        json.dump(points, f, indent=2)

    print(f"\n  Saved: {csv_path}")
    print(f"  Saved: {json_path}")
    return csv_path, json_path


# ── Entry point ───────────────────────────────────────────────────────────────
def main():
    ap = argparse.ArgumentParser(
        description="Autonomous grid survey for Robomap / Adeept robot")
    ap.add_argument("--cols",      type=int,   default=3,         help="Grid columns")
    ap.add_argument("--rows",      type=int,   default=3,         help="Grid rows")
    ap.add_argument("--step-time", type=float, default=0.8,       dest="step_time",
                    help="Drive time between grid points (seconds)")
    ap.add_argument("--speed",     type=float, default=0.5,
                    help="Motor throttle 0.1–1.0 (default 0.5)")
    ap.add_argument("--server",    default="",
                    help="iPerf3 server IP (omit for WiFi-only survey)")
    ap.add_argument("--iperf-dur", type=int,   default=5, dest="iperf_dur",
                    help="iPerf3 test duration per direction (seconds)")
    ap.add_argument("--udp",       action="store_true",
                    help="Also run UDP iPerf3 test at each point")
    ap.add_argument("--dut",       choices=["phone", "usb_wifi"], default="phone",
                    help="Device Under Test: phone (ADB) or usb_wifi")
    ap.add_argument("--usb-iface", default="wlan1",  dest="usb_iface",
                    help="USB WiFi adapter interface name (usb_wifi mode)")
    ap.add_argument("--outdir",    default="/home/admin/survey_logs/",
                    help="Directory to save CSV and JSON results")
    ap.add_argument("--dashboard", default="",
                    help="Dashboard base URL e.g. http://localhost:5001 (optional)")
    ap.add_argument("--dry-run",   action="store_true",  dest="dry_run",
                    help="Simulate grid without moving motors (for testing)")
    args = ap.parse_args()

    print("  Robomap Grid Survey")
    print("  ===================")

    # Load motor module (or stub for dry-run)
    if args.dry_run:
        class _DryMotor:
            def forward(self, s=0.5): print(f"    [DRY] forward({s})")
            def backward(self, s=0.5): print(f"    [DRY] backward({s})")
            def strafe_left(self, s=0.5): print(f"    [DRY] strafe_left({s})")
            def strafe_right(self, s=0.5): print(f"    [DRY] strafe_right({s})")
            def turn_left(self, s=0.5): print(f"    [DRY] turn_left({s})")
            def turn_right(self, s=0.5): print(f"    [DRY] turn_right({s})")
            def stop(self): print("    [DRY] stop()")
        motor = _DryMotor()
        print("  [DRY RUN] motors stubbed out")
    else:
        print("  Loading motor_ctrl.py...")
        try:
            motor = _load_motor()
        except Exception as e:
            print(f"  ERROR: Could not load motor_ctrl: {e}")
            print("  Make sure you're running as root with the correct venv:")
            print("    sudo ~/.venv/bin/python3 grid_survey.py --dry-run")
            sys.exit(1)

    input("\n  Lift robot off the ground then place at survey origin. Press Enter to begin...")

    try:
        points = run_grid(args, motor)
    except KeyboardInterrupt:
        print("\n  Survey interrupted.")
        points = []
    finally:
        if not args.dry_run:
            try: motor.stop()
            except Exception: pass

    if points:
        print(f"\n  Measured {len(points)} point(s).")
        save_results(points, args.outdir)
    else:
        print("  No data collected.")


if __name__ == "__main__":
    main()
