#!/usr/bin/env python3
"""
adb_collector.py — WiFi/5G Signal Collector via ADB
=====================================================
Polls the phone every INTERVAL seconds for a configurable DURATION.
Computes per-session averages and logs to CSV.
Displays a live terminal dashboard during collection.

Usage:
  python3 adb_collector.py                          # 30-second run, 5-second interval
  python3 adb_collector.py --duration 60            # 60-second run
  python3 adb_collector.py --duration 120 --interval 2   # 120s, 2-second interval
  python3 adb_collector.py --continuous             # run indefinitely (Ctrl-C to stop)
  python3 adb_collector.py --duration 30 --output /home/admin/survey_logs/
"""

import subprocess, re, csv, time, datetime, argparse, os, sys, json
from collections import defaultdict

# ── ANSI colours ──────────────────────────────────────────────────────────────
RESET  = "\033[0m";  BOLD   = "\033[1m"
GREEN  = "\033[92m"; YELLOW = "\033[93m"; RED    = "\033[91m"
CYAN   = "\033[96m"; BLUE   = "\033[94m"; MAGENTA= "\033[95m"
WHITE  = "\033[97m"; DIM    = "\033[2m"

def clr(text, color): return f"{color}{text}{RESET}"

# ── ADB helper ────────────────────────────────────────────────────────────────
def adb(cmd, timeout=8):
    try:
        r = subprocess.run(
            ["adb", "shell"] + cmd.split(),
            capture_output=True, text=True, timeout=timeout
        )
        return r.stdout
    except subprocess.TimeoutExpired:
        return ""
    except FileNotFoundError:
        print(clr("ERROR: 'adb' not found. Install with: sudo apt install adb", RED))
        sys.exit(1)

def check_device():
    try:
        r = subprocess.run(["adb", "devices"], capture_output=True, text=True, timeout=5)
        lines = [l for l in r.stdout.strip().splitlines() if "\t" in l]
        connected = [l for l in lines if "device" in l and "offline" not in l]
        return len(connected) > 0, len(connected)
    except Exception:
        return False, 0

# ── WiFi parser ───────────────────────────────────────────────────────────────
def get_wifi_info():
    out = adb("dumpsys wifi")
    info = {}

    m = re.search(r'BSSID:\s*([0-9a-fA-F:]{17})', out)
    info['bssid'] = m.group(1).lower() if m else None

    m = re.search(r'SSID:\s*"?([^"\n,]+)"?', out)
    info['ssid'] = m.group(1).strip() if m else None

    m = re.search(r'\bRSSI:\s*([-\d]+)', out)
    info['rssi_dbm'] = int(m.group(1)) if m else None

    m = re.search(r'Tx Link speed:\s*(\d+)\s*Mbps', out)
    info['tx_mbps'] = int(m.group(1)) if m else None

    m = re.search(r'Rx Link speed:\s*(\d+)\s*Mbps', out)
    info['rx_mbps'] = int(m.group(1)) if m else None

    m = re.search(r'Frequency:\s*(\d+)\s*MHz', out)
    info['freq_mhz'] = int(m.group(1)) if m else None

    if info.get('freq_mhz'):
        info['band'] = '5 GHz' if info['freq_mhz'] >= 5000 else '2.4 GHz'
    else:
        info['band'] = None

    m = re.search(r'wifiStandard=(\d+)', out)
    std_map = {'4':'802.11n','5':'802.11ac','6':'802.11ax (Wi-Fi 6)','7':'802.11be (Wi-Fi 7)'}
    info['wifi_std'] = std_map.get(m.group(1), f'std={m.group(1)}') if m else None

    return info

# ── Cellular parser ───────────────────────────────────────────────────────────
def get_cell_info():
    out = adb("dumpsys telephony.registry")
    info = {}

    # 5G NR
    m = re.search(r'ssRsrp\s*=\s*([-\d]+)', out)
    info['nr_rsrp'] = int(m.group(1)) if m and int(m.group(1)) != 2147483647 else None

    m = re.search(r'ssRsrq\s*=\s*([-\d]+)', out)
    info['nr_rsrq'] = int(m.group(1)) if m and int(m.group(1)) != 2147483647 else None

    m = re.search(r'ssSinr\s*=\s*([-\d]+)', out)
    info['nr_sinr'] = int(m.group(1)) if m and int(m.group(1)) != 2147483647 else None

    # LTE fallback
    if info.get('nr_rsrp') is None:
        m = re.search(r'(?<![s])rsrp\s*=\s*([-\d]+)', out)
        info['lte_rsrp'] = int(m.group(1)) if m and int(m.group(1)) != 2147483647 else None

        m = re.search(r'(?<![s])rsrq\s*=\s*([-\d]+)', out)
        info['lte_rsrq'] = int(m.group(1)) if m and int(m.group(1)) != 2147483647 else None

        m = re.search(r'rssnr\s*=\s*([-\d]+)', out)
        info['lte_snr'] = int(m.group(1)) if m and int(m.group(1)) != 2147483647 else None
    else:
        info['lte_rsrp'] = info['lte_rsrq'] = info['lte_snr'] = None

    return info

# ── Signal quality helpers ────────────────────────────────────────────────────
def rssi_bar(rssi):
    if rssi is None: return clr("  ——  no data", DIM)
    if rssi >= -50:  return clr("████ Excellent", GREEN)
    if rssi >= -60:  return clr("███░ Good", GREEN)
    if rssi >= -70:  return clr("██░░ Fair", YELLOW)
    if rssi >= -80:  return clr("█░░░ Poor", YELLOW)
    return clr("░░░░ Weak", RED)

def rssi_color(rssi):
    if rssi is None: return DIM
    if rssi >= -60: return GREEN
    if rssi >= -70: return YELLOW
    return RED

def avg(lst):
    vals = [v for v in lst if v is not None]
    return round(sum(vals) / len(vals), 1) if vals else None

def fmt(val, unit="", decimals=1):
    if val is None: return clr("N/A", DIM)
    return f"{val:.{decimals}f}{unit}"

# ── Terminal dashboard ────────────────────────────────────────────────────────
def clear_screen():
    print("\033[H\033[J", end="")

def draw_dashboard(samples, elapsed, duration, interval, averages, prev_bssid, roam_count):
    clear_screen()
    now = datetime.datetime.now().strftime("%H:%M:%S")
    total = "∞" if duration is None else f"{duration}s"
    pct   = "" if duration is None else f"  {min(100, int(elapsed/duration*100)):3d}%"

    # Header
    print(clr("╔══════════════════════════════════════════════════════════╗", BLUE))
    print(clr("║", BLUE) + clr("   📡  WiFi / 5G Signal Dashboard  —  ADB Collector", BOLD) + clr("       ║", BLUE))
    print(clr("╚══════════════════════════════════════════════════════════╝", BLUE))
    print()

    # Progress
    elapsed_s = int(elapsed)
    if duration:
        bar_len = 40
        filled = min(bar_len, int(elapsed / duration * bar_len))
        bar = clr("█" * filled, CYAN) + clr("░" * (bar_len - filled), DIM)
        print(f"  {clr('Time', BOLD)}  [{bar}] {elapsed_s}s / {total}{pct}")
    else:
        print(f"  {clr('Time', BOLD)}  {elapsed_s}s elapsed  (continuous — Ctrl-C to stop)")

    n = len(samples)
    print(f"  {clr('Samples', BOLD)}  {n} collected  |  interval: {interval}s  |  {clr(now, DIM)}")
    print()

    if n == 0:
        print(clr("  Waiting for first sample...", DIM))
        return

    latest = samples[-1]
    wifi = latest.get('wifi', {})
    cell = latest.get('cell', {})

    # ── WiFi section ──────────────────────────────────────────────────────────
    print(clr("  ─── WiFi ─────────────────────────────────────────────────", CYAN))
    ssid  = wifi.get('ssid')  or "—"
    bssid = wifi.get('bssid') or "—"
    rssi  = wifi.get('rssi_dbm')
    band  = wifi.get('band')  or "—"
    std   = wifi.get('wifi_std') or "—"
    tx    = wifi.get('tx_mbps')
    rx    = wifi.get('rx_mbps')

    print(f"  {'SSID':<12} {clr(ssid, WHITE)}")
    print(f"  {'BSSID':<12} {clr(bssid, CYAN)}")
    rssi_str = clr(f"{rssi} dBm", rssi_color(rssi)) if rssi else clr("N/A", DIM)
    print(f"  {'RSSI':<12} {rssi_str}  {rssi_bar(rssi)}")
    print(f"  {'Band':<12} {band}   Standard: {std}")
    tx_s = clr(f"{tx} Mbps", GREEN) if tx else clr("N/A", DIM)
    rx_s = clr(f"{rx} Mbps", BLUE)  if rx else clr("N/A", DIM)
    print(f"  {'TX / RX':<12} {tx_s}  ↑  /  {rx_s}  ↓")
    print()

    # ── Cellular section ──────────────────────────────────────────────────────
    print(clr("  ─── Cellular ─────────────────────────────────────────────", MAGENTA))
    nr_rsrp = cell.get('nr_rsrp');  lte_rsrp = cell.get('lte_rsrp')
    if nr_rsrp is not None:
        print(f"  {'5G NR RSRP':<12} {clr(f'{nr_rsrp} dBm', GREEN)}")
        print(f"  {'5G NR RSRQ':<12} {fmt(cell.get('nr_rsrq'),' dB')}")
        print(f"  {'5G NR SINR':<12} {fmt(cell.get('nr_sinr'),' dB')}")
    elif lte_rsrp is not None:
        print(f"  {'LTE RSRP':<12} {clr(f'{lte_rsrp} dBm', YELLOW)}")
        print(f"  {'LTE RSRQ':<12} {fmt(cell.get('lte_rsrq'),' dB')}")
        print(f"  {'LTE SNR':<12} {fmt(cell.get('lte_snr'),' dB')}")
    else:
        print(clr("  No cellular data available", DIM))
    print()

    # ── Averages (shown after ≥2 samples) ────────────────────────────────────
    if n >= 2 and averages:
        print(clr("  ─── Session Averages ─────────────────────────────────────", YELLOW))
        def avg_line(label, key, unit, color=WHITE):
            v = averages.get(key)
            s = clr(f"{v}{unit}", color) if v is not None else clr("N/A", DIM)
            print(f"  {label:<18} {s}   (over {n} samples)")

        avg_line("Avg RSSI",      "rssi_dbm",  " dBm", rssi_color(averages.get("rssi_dbm")))
        avg_line("Avg TX speed",  "tx_mbps",   " Mbps", GREEN)
        avg_line("Avg RX speed",  "rx_mbps",   " Mbps", BLUE)
        if averages.get("nr_rsrp") is not None:
            avg_line("Avg 5G RSRP",   "nr_rsrp",   " dBm", GREEN)
            avg_line("Avg 5G SINR",   "nr_sinr",   " dB",  GREEN)
        elif averages.get("lte_rsrp") is not None:
            avg_line("Avg LTE RSRP",  "lte_rsrp",  " dBm", YELLOW)
            avg_line("Avg LTE SNR",   "lte_snr",   " dB",  YELLOW)
        print()

    # ── Roaming events ────────────────────────────────────────────────────────
    if roam_count > 0:
        print(clr(f"  ⚡ Roaming events detected this session: {roam_count}", YELLOW))
        print()

    print(clr("  Press Ctrl-C to stop early and save results.", DIM))

# ── CSV output ────────────────────────────────────────────────────────────────
SURVEY_FIELDS = [
    'timestamp','bssid','ssid','rssi_dbm','tx_mbps','rx_mbps',
    'freq_mhz','band','wifi_std',
    'nr_rsrp','nr_rsrq','nr_sinr',
    'lte_rsrp','lte_rsrq','lte_snr',
]
ROAMING_FIELDS = [
    'timestamp','from_bssid','to_bssid','rssi_at_roam','roam_latency_ms'
]
SUMMARY_FIELDS = [
    'session_start','session_end','duration_s','samples',
    'avg_rssi_dbm','avg_tx_mbps','avg_rx_mbps',
    'avg_nr_rsrp','avg_nr_sinr',
    'avg_lte_rsrp','avg_lte_snr',
    'roam_count','bssids_seen',
]

def build_averages(samples):
    avgs = {}
    for k in ['rssi_dbm','tx_mbps','rx_mbps']:
        avgs[k] = avg([s.get('wifi',{}).get(k) for s in samples])
    for k in ['nr_rsrp','nr_rsrq','nr_sinr','lte_rsrp','lte_rsrq','lte_snr']:
        avgs[k] = avg([s.get('cell',{}).get(k) for s in samples])
    return avgs

# ── Main collection loop ──────────────────────────────────────────────────────
def run_collection(duration, interval, output_dir, label=None):
    # Check ADB
    ok, n_dev = check_device()
    if not ok:
        print(clr("⚠️  No ADB device found. Connect phone via USB and enable USB Debugging.", RED))
        print("   Run: adb devices   — to verify")
        sys.exit(1)
    print(clr(f"✓ ADB: {n_dev} device(s) connected", GREEN))
    time.sleep(0.5)

    os.makedirs(output_dir, exist_ok=True)
    ts_str   = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    tag      = label or ts_str
    survey_path  = os.path.join(output_dir, f"survey_{tag}.csv")
    roaming_path = os.path.join(output_dir, f"roaming_{tag}.csv")
    summary_path = os.path.join(output_dir, f"summary_{tag}.json")

    samples    = []
    roam_rows  = []
    roam_count = 0
    prev_bssid = None
    prev_time  = None
    averages   = {}
    bssids_seen = set()

    session_start = datetime.datetime.now()

    sf = open(survey_path,  'w', newline='')
    rf = open(roaming_path, 'w', newline='')
    sw = csv.DictWriter(sf, fieldnames=SURVEY_FIELDS);  sw.writeheader()
    rw = csv.DictWriter(rf, fieldnames=ROAMING_FIELDS); rw.writeheader()

    try:
        while True:
            t0 = time.time()
            elapsed = (datetime.datetime.now() - session_start).total_seconds()

            if duration and elapsed >= duration:
                break

            # Poll phone
            now_ts = datetime.datetime.now().isoformat(timespec='seconds')
            wifi   = get_wifi_info()
            cell   = get_cell_info()

            # Detect roaming
            bssid = wifi.get('bssid')
            if bssid:
                bssids_seen.add(bssid)
            if prev_bssid and bssid and bssid != prev_bssid:
                latency = int((time.time() - prev_time) * 1000) if prev_time else None
                roam_row = {
                    'timestamp':    now_ts,
                    'from_bssid':   prev_bssid,
                    'to_bssid':     bssid,
                    'rssi_at_roam': wifi.get('rssi_dbm'),
                    'roam_latency_ms': latency,
                }
                rw.writerow(roam_row); rf.flush()
                roam_rows.append(roam_row)
                roam_count += 1

            prev_bssid = bssid
            prev_time  = time.time()

            # Log survey row
            row = {
                'timestamp': now_ts,
                **{k: wifi.get(k) for k in ['bssid','ssid','rssi_dbm','tx_mbps','rx_mbps','freq_mhz','band','wifi_std']},
                **{k: cell.get(k) for k in ['nr_rsrp','nr_rsrq','nr_sinr','lte_rsrp','lte_rsrq','lte_snr']},
            }
            sw.writerow(row); sf.flush()
            samples.append({'wifi': wifi, 'cell': cell})

            # Rebuild averages
            if len(samples) >= 2:
                averages = build_averages(samples)

            # Update dashboard
            draw_dashboard(samples, elapsed, duration, interval, averages, prev_bssid, roam_count)

            # Sleep for remainder of interval
            sleep_s = max(0, interval - (time.time() - t0))
            time.sleep(sleep_s)

    except KeyboardInterrupt:
        print(clr("\n\n  Collection stopped by user.", YELLOW))

    finally:
        sf.close(); rf.close()
        session_end = datetime.datetime.now()
        elapsed_total = (session_end - session_start).total_seconds()
        averages = build_averages(samples)

        # Save JSON summary
        summary = {
            'session_start': session_start.isoformat(),
            'session_end':   session_end.isoformat(),
            'duration_s':    round(elapsed_total, 1),
            'samples':       len(samples),
            'avg_rssi_dbm':  averages.get('rssi_dbm'),
            'avg_tx_mbps':   averages.get('tx_mbps'),
            'avg_rx_mbps':   averages.get('rx_mbps'),
            'avg_nr_rsrp':   averages.get('nr_rsrp'),
            'avg_nr_sinr':   averages.get('nr_sinr'),
            'avg_lte_rsrp':  averages.get('lte_rsrp'),
            'avg_lte_snr':   averages.get('lte_snr'),
            'roam_count':    roam_count,
            'bssids_seen':   sorted(bssids_seen),
        }
        with open(summary_path, 'w') as jf:
            json.dump(summary, jf, indent=2)

        # Final summary printout
        clear_screen()
        print(clr("╔══════════════════════════════════════════════════════════╗", GREEN))
        print(clr("║", GREEN) + clr("   ✅  Collection Complete — Session Summary", BOLD) + clr("            ║", GREEN))
        print(clr("╚══════════════════════════════════════════════════════════╝", GREEN))
        print()
        print(f"  {'Duration':<20} {round(elapsed_total,1)} seconds")
        print(f"  {'Samples collected':<20} {len(samples)}")
        print(f"  {'Interval':<20} {interval} seconds")
        print()
        print(clr("  ─── WiFi Averages ───────────────────────────────────────", CYAN))
        v = averages.get('rssi_dbm')
        print(f"  {'Avg RSSI':<20} {clr(f'{v} dBm', rssi_color(v)) if v else clr('N/A', DIM)}")
        print(f"  {'Avg TX speed':<20} {fmt(averages.get('tx_mbps'), ' Mbps')}")
        print(f"  {'Avg RX speed':<20} {fmt(averages.get('rx_mbps'), ' Mbps')}")
        print()
        if averages.get('nr_rsrp') is not None:
            print(clr("  ─── 5G NR Averages ──────────────────────────────────────", MAGENTA))
            print(f"  {'Avg RSRP':<20} {fmt(averages.get('nr_rsrp'), ' dBm')}")
            print(f"  {'Avg SINR':<20} {fmt(averages.get('nr_sinr'), ' dB')}")
            print()
        elif averages.get('lte_rsrp') is not None:
            print(clr("  ─── LTE Averages ────────────────────────────────────────", MAGENTA))
            print(f"  {'Avg RSRP':<20} {fmt(averages.get('lte_rsrp'), ' dBm')}")
            print(f"  {'Avg SNR':<20} {fmt(averages.get('lte_snr'), ' dB')}")
            print()

        if roam_count:
            print(clr(f"  ⚡ Roaming events: {roam_count}", YELLOW))
        if bssids_seen:
            print(f"  {'APs seen':<20} {', '.join(sorted(bssids_seen))}")
        print()
        print(clr("  ─── Output Files ────────────────────────────────────────", DIM))
        print(f"  Survey CSV  : {survey_path}")
        print(f"  Roaming CSV : {roaming_path}")
        print(f"  Summary JSON: {summary_path}")
        print()

        return summary, samples

# ── Entry point ───────────────────────────────────────────────────────────────
if __name__ == "__main__":
    ap = argparse.ArgumentParser(
        description="WiFi/5G ADB Signal Collector with live dashboard and averaging"
    )
    ap.add_argument("--duration",   type=int,   default=30,
                    help="Collection duration in seconds (default: 30). Use 0 for continuous.")
    ap.add_argument("--interval",   type=float, default=5.0,
                    help="Sampling interval in seconds (default: 5)")
    ap.add_argument("--continuous", action="store_true",
                    help="Run indefinitely until Ctrl-C (overrides --duration)")
    ap.add_argument("--output",     default="/home/admin/survey_logs/",
                    help="Output directory for CSV and JSON files")
    ap.add_argument("--label",      default=None,
                    help="Session label used in output filenames (default: timestamp)")

    args = ap.parse_args()

    duration = None if args.continuous or args.duration == 0 else args.duration

    print(clr("\n  📡  WiFi/5G ADB Signal Collector", BOLD + CYAN))
    print(f"  Duration: {clr(str(duration)+'s', WHITE) if duration else clr('continuous', YELLOW)}")
    print(f"  Interval: {clr(str(args.interval)+'s', WHITE)}")
    print(f"  Output  : {clr(args.output, WHITE)}\n")

    run_collection(
        duration=duration,
        interval=args.interval,
        output_dir=args.output,
        label=args.label,
    )
