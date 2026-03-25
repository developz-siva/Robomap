#!/usr/bin/env python3
"""
dashboard_app.py — Live Signal Dashboard Web App
=================================================
Flask web application that:
  1. Shows a live auto-refreshing dashboard of current signal metrics
  2. Lets you trigger a timed collection run from the browser
  3. Displays session averages and roaming events
  4. Loads and serves the latest summary JSON automatically

Run on Raspberry Pi:
  python3 dashboard_app.py

Then open in browser:
  http://<pi-ip>:5001

Requirements:
  pip install flask --break-system-packages
"""

import subprocess, re, json, csv, time, os, glob, threading, datetime, io
import argparse
from flask import Flask, render_template_string, jsonify, request, Response

app = Flask(__name__)

# ── Config ────────────────────────────────────────────────────────────────────
LOG_DIR      = "/home/admin/survey_logs/"
DEFAULT_DUR  = 30    # seconds
DEFAULT_INT  = 5.0   # seconds
POLL_INTERVAL= 3     # dashboard auto-refresh seconds

# ── State (shared between threads) ───────────────────────────────────────────
state = {
    "running": False,
    "samples": [],
    "roam_events": [],
    "averages": {},
    "latest": {},
    "session_start": None,
    "duration": DEFAULT_DUR,
    "interval": DEFAULT_INT,
    "elapsed": 0,
    "bssids_seen": set(),
    "error": None,
}
state_lock = threading.Lock()

# ── ADB helpers ───────────────────────────────────────────────────────────────
def adb(cmd, timeout=8):
    try:
        r = subprocess.run(["adb","shell"] + cmd.split(),
                           capture_output=True, text=True, timeout=timeout)
        return r.stdout
    except Exception:
        return ""

def adb_connected():
    try:
        r = subprocess.run(["adb","devices"], capture_output=True, text=True, timeout=5)
        return any("\tdevice" in l for l in r.stdout.splitlines())
    except Exception:
        return False

def get_wifi():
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
    info['band'] = ('5 GHz' if (info.get('freq_mhz') or 0) >= 5000 else '2.4 GHz') if info.get('freq_mhz') else None
    m = re.search(r'wifiStandard=(\d+)', out)
    std_map = {'4':'802.11n','5':'802.11ac','6':'Wi-Fi 6 (ax)','7':'Wi-Fi 7 (be)'}
    info['wifi_std'] = std_map.get(m.group(1)) if m else None
    return info

def get_cell():
    out = adb("dumpsys telephony.registry")
    info = {}
    INF = 2147483647
    def safe(pat, s):
        m = re.search(pat, s)
        if m:
            v = int(m.group(1))
            return v if v != INF else None
        return None
    info['nr_rsrp']  = safe(r'ssRsrp\s*=\s*([-\d]+)', out)
    info['nr_rsrq']  = safe(r'ssRsrq\s*=\s*([-\d]+)', out)
    info['nr_sinr']  = safe(r'ssSinr\s*=\s*([-\d]+)', out)
    info['lte_rsrp'] = safe(r'(?<![s])rsrp\s*=\s*([-\d]+)', out) if info['nr_rsrp'] is None else None
    info['lte_rsrq'] = safe(r'(?<![s])rsrq\s*=\s*([-\d]+)', out) if info['nr_rsrp'] is None else None
    info['lte_snr']  = safe(r'rssnr\s*=\s*([-\d]+)', out)        if info['nr_rsrp'] is None else None
    return info

def compute_avgs(samples):
    avgs = {}
    for k in ['rssi_dbm','tx_mbps','rx_mbps']:
        vals = [s.get('wifi',{}).get(k) for s in samples if s.get('wifi',{}).get(k) is not None]
        avgs[k] = round(sum(vals)/len(vals),1) if vals else None
    for k in ['nr_rsrp','nr_rsrq','nr_sinr','lte_rsrp','lte_rsrq','lte_snr']:
        vals = [s.get('cell',{}).get(k) for s in samples if s.get('cell',{}).get(k) is not None]
        avgs[k] = round(sum(vals)/len(vals),1) if vals else None
    return avgs

# ── Collection thread ─────────────────────────────────────────────────────────
def collection_thread(duration, interval):
    os.makedirs(LOG_DIR, exist_ok=True)
    tag = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    survey_path  = os.path.join(LOG_DIR, f"survey_{tag}.csv")
    roaming_path = os.path.join(LOG_DIR, f"roaming_{tag}.csv")

    SFIELDS = ['timestamp','bssid','ssid','rssi_dbm','tx_mbps','rx_mbps',
               'freq_mhz','band','wifi_std','nr_rsrp','nr_rsrq','nr_sinr',
               'lte_rsrp','lte_rsrq','lte_snr']
    RFIELDS = ['timestamp','from_bssid','to_bssid','rssi_at_roam','roam_latency_ms']

    prev_bssid = None
    prev_time  = None

    with open(survey_path,'w',newline='') as sf, open(roaming_path,'w',newline='') as rf:
        sw = csv.DictWriter(sf, fieldnames=SFIELDS); sw.writeheader()
        rw = csv.DictWriter(rf, fieldnames=RFIELDS); rw.writeheader()

        start = time.time()
        while True:
            t0      = time.time()
            elapsed = t0 - start
            if duration and elapsed >= duration:
                break

            with state_lock:
                if not state["running"]:
                    break

            ts   = datetime.datetime.now().isoformat(timespec='seconds')
            wifi = get_wifi()
            cell = get_cell()
            bssid = wifi.get('bssid')

            # Roaming detection
            if prev_bssid and bssid and bssid != prev_bssid:
                lat = int((time.time() - prev_time)*1000) if prev_time else None
                rrow = {
                    'timestamp': ts,
                    'from_bssid': prev_bssid, 'to_bssid': bssid,
                    'rssi_at_roam': wifi.get('rssi_dbm'),
                    'roam_latency_ms': lat,
                }
                rw.writerow(rrow); rf.flush()
                with state_lock:
                    state["roam_events"].append(rrow)

            prev_bssid = bssid
            prev_time  = time.time()

            row = {
                'timestamp': ts,
                **{k: wifi.get(k) for k in ['bssid','ssid','rssi_dbm','tx_mbps','rx_mbps','freq_mhz','band','wifi_std']},
                **{k: cell.get(k) for k in ['nr_rsrp','nr_rsrq','nr_sinr','lte_rsrp','lte_rsrq','lte_snr']},
            }
            sw.writerow(row); sf.flush()

            with state_lock:
                state["samples"].append({'wifi': wifi, 'cell': cell, 'ts': ts})
                state["latest"]  = {'wifi': wifi, 'cell': cell, 'ts': ts}
                state["elapsed"] = elapsed
                if bssid:
                    state["bssids_seen"].add(bssid)
                if len(state["samples"]) >= 2:
                    state["averages"] = compute_avgs(state["samples"])

            sleep_s = max(0, interval - (time.time() - t0))
            time.sleep(sleep_s)

    # Save summary JSON
    with state_lock:
        avgs = state["averages"]
        summary = {
            "session_start": datetime.datetime.fromtimestamp(start).isoformat(),
            "session_end":   datetime.datetime.now().isoformat(),
            "duration_s":    round(time.time() - start, 1),
            "samples":       len(state["samples"]),
            "averages":      avgs,
            "roam_count":    len(state["roam_events"]),
            "bssids_seen":   sorted(state["bssids_seen"]),
        }
        with open(os.path.join(LOG_DIR, f"summary_{tag}.json"), 'w') as jf:
            json.dump(summary, jf, indent=2)
        state["running"] = False

# ── HTML Frontend ─────────────────────────────────────────────────────────────
HTML = r"""
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>📡 Signal Dashboard</title>
<style>
  :root {
    --bg: #0d1117; --card: #161b22; --border: #30363d;
    --blue: #58a6ff; --green: #3fb950; --yellow: #e3b341;
    --red: #f85149; --purple: #bc8cff; --cyan: #39d353;
    --text: #c9d1d9; --dim: #6e7681; --white: #f0f6fc;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body { background: var(--bg); color: var(--text); font-family: 'Segoe UI', system-ui, sans-serif; padding: 16px; }
  h1 { color: var(--blue); font-size: 1.4rem; margin-bottom: 4px; }
  .subtitle { color: var(--dim); font-size: 0.85rem; margin-bottom: 20px; }

  .grid { display: grid; gap: 16px; grid-template-columns: repeat(auto-fit, minmax(260px, 1fr)); }
  .card {
    background: var(--card); border: 1px solid var(--border);
    border-radius: 10px; padding: 16px; position: relative;
  }
  .card-title { color: var(--dim); font-size: 0.75rem; text-transform: uppercase; letter-spacing: 0.08em; margin-bottom: 10px; }
  .metric { font-size: 2rem; font-weight: 700; margin-bottom: 4px; }
  .metric-sub { font-size: 0.85rem; color: var(--dim); }

  .green  { color: var(--green); }
  .yellow { color: var(--yellow); }
  .red    { color: var(--red); }
  .blue   { color: var(--blue); }
  .purple { color: var(--purple); }
  .cyan   { color: var(--cyan); }
  .dim    { color: var(--dim); }

  /* Signal bar */
  .bar-wrap { height: 8px; background: var(--border); border-radius: 4px; margin: 8px 0; overflow: hidden; }
  .bar-fill { height: 100%; border-radius: 4px; transition: width 0.5s ease; }

  /* Progress ring */
  .progress-ring { position: absolute; top: 12px; right: 12px; }
  .progress-ring circle { transition: stroke-dashoffset 0.5s ease; }

  /* Controls */
  .controls { background: var(--card); border: 1px solid var(--border); border-radius: 10px; padding: 16px; margin-bottom: 20px; }
  .controls h2 { color: var(--white); font-size: 1rem; margin-bottom: 12px; }
  .row { display: flex; flex-wrap: wrap; gap: 12px; align-items: flex-end; }
  label { font-size: 0.8rem; color: var(--dim); display: block; margin-bottom: 4px; }
  input[type=number] {
    background: var(--bg); border: 1px solid var(--border);
    color: var(--white); padding: 8px 12px; border-radius: 6px; width: 110px;
    font-size: 0.95rem;
  }
  button {
    padding: 9px 20px; border: none; border-radius: 6px;
    font-size: 0.9rem; font-weight: 600; cursor: pointer; transition: opacity 0.15s;
  }
  button:hover { opacity: 0.85; }
  #btn-start { background: var(--green); color: #000; }
  #btn-stop  { background: var(--red);   color: #fff; }
  #btn-cont  { background: var(--blue);  color: #000; }

  /* Status bar */
  .status-bar {
    display: flex; align-items: center; gap: 10px;
    background: var(--card); border: 1px solid var(--border);
    border-radius: 8px; padding: 10px 16px; margin-bottom: 16px;
    font-size: 0.9rem;
  }
  .dot { width: 10px; height: 10px; border-radius: 50%; flex-shrink: 0; }
  .dot.running  { background: var(--green); animation: pulse 1.2s infinite; }
  .dot.stopped  { background: var(--dim); }
  .dot.error    { background: var(--red); }
  @keyframes pulse { 0%,100%{opacity:1} 50%{opacity:0.3} }

  /* Progress bar (linear) */
  .prog-wrap { height: 4px; background: var(--border); border-radius: 2px; margin: 8px 0 12px; overflow: hidden; }
  .prog-fill { height: 100%; background: var(--blue); border-radius: 2px; transition: width 0.5s; }

  /* Roaming events table */
  table { width: 100%; border-collapse: collapse; font-size: 0.82rem; margin-top: 10px; }
  th { text-align: left; color: var(--dim); padding: 6px 8px; border-bottom: 1px solid var(--border); font-weight: 500; }
  td { padding: 6px 8px; border-bottom: 1px solid #21262d; }
  tr:last-child td { border-bottom: none; }

  /* Averages section */
  .avg-grid { display: grid; grid-template-columns: 1fr 1fr; gap: 8px; margin-top: 6px; }
  .avg-item { background: #0d1117; border-radius: 6px; padding: 8px 12px; }
  .avg-label { font-size: 0.72rem; color: var(--dim); }
  .avg-val { font-size: 1.1rem; font-weight: 600; }

  .section-title { color: var(--white); font-size: 1rem; font-weight: 600; margin: 20px 0 12px; }
</style>
</head>
<body>

<h1>📡 WiFi / 5G Signal Dashboard</h1>
<p class="subtitle">Live signal metrics from phone via ADB — auto-refreshes every 3 seconds</p>

<!-- Controls -->
<div class="controls">
  <h2>▶ Collection Control</h2>
  <div class="row">
    <div>
      <label>Duration (seconds)</label>
      <input type="number" id="duration" value="30" min="5" max="3600">
    </div>
    <div>
      <label>Interval (seconds)</label>
      <input type="number" id="interval" value="5" min="1" max="60" step="0.5">
    </div>
    <button id="btn-start" onclick="startCollection()">▶ Start</button>
    <button id="btn-cont"  onclick="startContinuous()">⟳ Continuous</button>
    <button id="btn-stop"  onclick="stopCollection()" style="display:none">■ Stop</button>
  </div>

  <!-- Progress -->
  <div id="prog-section" style="display:none; margin-top:12px;">
    <div style="display:flex; justify-content:space-between; font-size:0.8rem; color:var(--dim)">
      <span id="prog-label">0s / 0s</span>
      <span id="prog-pct">0%</span>
    </div>
    <div class="prog-wrap"><div class="prog-fill" id="prog-fill" style="width:0%"></div></div>
  </div>
</div>

<!-- Status -->
<div class="status-bar" id="status-bar">
  <div class="dot stopped" id="status-dot"></div>
  <span id="status-text">Idle — press Start to begin collection</span>
</div>

<!-- Live Metrics -->
<div class="section-title">📶 Live Signal</div>
<div class="grid" id="live-grid">
  <div class="card">
    <div class="card-title">WiFi RSSI</div>
    <div class="metric dim" id="rssi-val">—</div>
    <div class="bar-wrap"><div class="bar-fill" id="rssi-bar" style="width:0%;background:#6e7681"></div></div>
    <div class="metric-sub" id="rssi-qual">No data</div>
  </div>
  <div class="card">
    <div class="card-title">TX / RX Speed</div>
    <div class="metric dim" id="tx-val">— Mbps</div>
    <div class="metric-sub" id="rx-val">RX: — Mbps</div>
  </div>
  <div class="card">
    <div class="card-title">Access Point</div>
    <div style="font-size:1.1rem; font-weight:700; color:var(--cyan)" id="ssid-val">—</div>
    <div class="metric-sub" style="margin-top:6px" id="bssid-val">BSSID: —</div>
    <div class="metric-sub" id="band-val">—</div>
  </div>
  <div class="card">
    <div class="card-title">Cellular (5G / LTE)</div>
    <div class="metric dim" id="cell-rsrp">—</div>
    <div class="metric-sub" id="cell-sinr">SINR/SNR: —</div>
    <div class="metric-sub" id="cell-type">—</div>
  </div>
</div>

<!-- Session Averages -->
<div class="section-title" id="avg-title" style="display:none">📊 Session Averages</div>
<div id="avg-section" style="display:none">
  <div class="grid">
    <div class="card">
      <div class="card-title">Avg RSSI</div>
      <div class="metric dim" id="avg-rssi">—</div>
      <div class="metric-sub" id="avg-rssi-qual">—</div>
    </div>
    <div class="card">
      <div class="card-title">Avg TX / RX Speed</div>
      <div class="metric dim" id="avg-tx">—</div>
      <div class="metric-sub" id="avg-rx">RX: —</div>
    </div>
    <div class="card">
      <div class="card-title">Avg Cellular</div>
      <div class="metric dim" id="avg-cell">—</div>
      <div class="metric-sub" id="avg-cell-label">—</div>
    </div>
    <div class="card">
      <div class="card-title">Samples / Roaming</div>
      <div class="metric blue" id="avg-samples">0</div>
      <div class="metric-sub" id="avg-roam">Roaming events: 0</div>
    </div>
  </div>
</div>

<!-- Roaming Events -->
<div id="roam-section" style="display:none">
  <div class="section-title">⚡ Roaming Events</div>
  <div class="card">
    <table>
      <thead><tr><th>Time</th><th>From BSSID</th><th>To BSSID</th><th>RSSI at Roam</th><th>Latency</th></tr></thead>
      <tbody id="roam-tbody"></tbody>
    </table>
  </div>
</div>

<script>
let refreshTimer = null;

function rssiColor(v) {
  if (v == null) return 'dim';
  if (v >= -60) return 'green';
  if (v >= -70) return 'yellow';
  return 'red';
}
function rssiQual(v) {
  if (v == null) return 'No data';
  if (v >= -50) return 'Excellent';
  if (v >= -60) return 'Good';
  if (v >= -70) return 'Fair';
  if (v >= -80) return 'Poor';
  return 'Weak';
}
function rssiBarPct(v) {
  if (v == null) return 0;
  return Math.max(0, Math.min(100, ((v + 100) / 60 * 100)));
}
function rssiBarColor(v) {
  if (v == null) return '#6e7681';
  if (v >= -60) return '#3fb950';
  if (v >= -70) return '#e3b341';
  return '#f85149';
}

function fmt(v, unit) { return v != null ? v + unit : '—'; }

async function fetchState() {
  try {
    const r = await fetch('/api/state');
    const d = await r.json();
    updateUI(d);
  } catch(e) {}
}

function updateUI(d) {
  const running = d.running;
  const n = d.sample_count;
  const avgs = d.averages || {};
  const wifi = (d.latest || {}).wifi || {};
  const cell = (d.latest || {}).cell || {};

  // Status bar
  const dot = document.getElementById('status-dot');
  dot.className = 'dot ' + (running ? 'running' : 'stopped');
  const st = document.getElementById('status-text');
  if (running) {
    st.textContent = `Collecting… ${n} sample${n!==1?'s':''} — ${Math.round(d.elapsed)}s elapsed`;
  } else if (n > 0) {
    st.textContent = `Done — ${n} samples collected over ${Math.round(d.elapsed)}s`;
  } else {
    st.textContent = d.adb_connected ? 'ADB connected — press Start' : '⚠️ No ADB device found';
  }

  // Progress
  const progSec = document.getElementById('prog-section');
  if (running && d.duration) {
    progSec.style.display = 'block';
    const pct = Math.min(100, Math.round(d.elapsed / d.duration * 100));
    document.getElementById('prog-fill').style.width  = pct + '%';
    document.getElementById('prog-label').textContent = `${Math.round(d.elapsed)}s / ${d.duration}s`;
    document.getElementById('prog-pct').textContent   = pct + '%';
  } else if (!running) {
    progSec.style.display = 'none';
  }

  // Buttons
  document.getElementById('btn-start').style.display = running ? 'none' : '';
  document.getElementById('btn-cont').style.display  = running ? 'none' : '';
  document.getElementById('btn-stop').style.display  = running ? '' : 'none';

  // RSSI
  const rssi = wifi.rssi_dbm;
  const rssiEl = document.getElementById('rssi-val');
  rssiEl.textContent = rssi != null ? rssi + ' dBm' : '—';
  rssiEl.className   = 'metric ' + rssiColor(rssi);
  document.getElementById('rssi-bar').style.width      = rssiBarPct(rssi) + '%';
  document.getElementById('rssi-bar').style.background = rssiBarColor(rssi);
  document.getElementById('rssi-qual').textContent     = rssiQual(rssi);

  // TX/RX
  const txEl = document.getElementById('tx-val');
  txEl.textContent = wifi.tx_mbps != null ? wifi.tx_mbps + ' Mbps ↑' : '— Mbps';
  txEl.className   = 'metric ' + (wifi.tx_mbps ? 'green' : 'dim');
  document.getElementById('rx-val').textContent = fmt(wifi.rx_mbps, ' Mbps ↓');

  // AP info
  document.getElementById('ssid-val').textContent  = wifi.ssid  || '—';
  document.getElementById('bssid-val').textContent = 'BSSID: ' + (wifi.bssid || '—');
  document.getElementById('band-val').textContent  = [wifi.band, wifi.wifi_std].filter(Boolean).join('  ·  ') || '—';

  // Cellular
  const cellRsrp = document.getElementById('cell-rsrp');
  const cellSinr = document.getElementById('cell-sinr');
  const cellType = document.getElementById('cell-type');
  if (cell.nr_rsrp != null) {
    cellRsrp.textContent = cell.nr_rsrp + ' dBm';
    cellRsrp.className   = 'metric green';
    cellSinr.textContent = 'SINR: ' + fmt(cell.nr_sinr, ' dB');
    cellType.textContent = '5G NR';
  } else if (cell.lte_rsrp != null) {
    cellRsrp.textContent = cell.lte_rsrp + ' dBm';
    cellRsrp.className   = 'metric yellow';
    cellSinr.textContent = 'SNR: ' + fmt(cell.lte_snr, ' dB');
    cellType.textContent = 'LTE';
  } else {
    cellRsrp.textContent = '—';
    cellRsrp.className   = 'metric dim';
    cellSinr.textContent = '—';
    cellType.textContent = 'No cellular data';
  }

  // Averages
  if (n >= 2) {
    document.getElementById('avg-title').style.display   = '';
    document.getElementById('avg-section').style.display = '';

    const ar = document.getElementById('avg-rssi');
    ar.textContent = avgs.rssi_dbm != null ? avgs.rssi_dbm + ' dBm' : '—';
    ar.className   = 'metric ' + rssiColor(avgs.rssi_dbm);
    document.getElementById('avg-rssi-qual').textContent = rssiQual(avgs.rssi_dbm);

    const at = document.getElementById('avg-tx');
    at.textContent = avgs.tx_mbps != null ? avgs.tx_mbps + ' Mbps ↑' : '—';
    at.className   = 'metric ' + (avgs.tx_mbps ? 'green' : 'dim');
    document.getElementById('avg-rx').textContent = fmt(avgs.rx_mbps, ' Mbps ↓');

    const ac = document.getElementById('avg-cell');
    const al = document.getElementById('avg-cell-label');
    if (avgs.nr_rsrp != null) {
      ac.textContent = avgs.nr_rsrp + ' dBm'; ac.className = 'metric green';
      al.textContent = '5G NR RSRP  ·  SINR: ' + fmt(avgs.nr_sinr, ' dB');
    } else if (avgs.lte_rsrp != null) {
      ac.textContent = avgs.lte_rsrp + ' dBm'; ac.className = 'metric yellow';
      al.textContent = 'LTE RSRP  ·  SNR: ' + fmt(avgs.lte_snr, ' dB');
    } else {
      ac.textContent = '—'; ac.className = 'metric dim';
      al.textContent = 'No cellular data';
    }
    document.getElementById('avg-samples').textContent = n;
    document.getElementById('avg-roam').textContent    = 'Roaming events: ' + d.roam_count;
  }

  // Roaming events
  const roamSec = document.getElementById('roam-section');
  if (d.roam_count > 0) {
    roamSec.style.display = '';
    const tb = document.getElementById('roam-tbody');
    tb.innerHTML = '';
    (d.roam_events || []).forEach(ev => {
      const tr = document.createElement('tr');
      tr.innerHTML = `
        <td style="color:var(--dim)">${ev.timestamp||''}</td>
        <td>${ev.from_bssid||''}</td>
        <td style="color:var(--cyan)">${ev.to_bssid||''}</td>
        <td style="color:var(--yellow)">${ev.rssi_at_roam!=null?ev.rssi_at_roam+' dBm':'—'}</td>
        <td>${ev.roam_latency_ms!=null?ev.roam_latency_ms+' ms':'—'}</td>`;
      tb.appendChild(tr);
    });
  }
}

async function startCollection() {
  const dur = parseInt(document.getElementById('duration').value) || 30;
  const ivl = parseFloat(document.getElementById('interval').value) || 5;
  await fetch('/api/start', {
    method:'POST',
    headers:{'Content-Type':'application/json'},
    body: JSON.stringify({duration:dur, interval:ivl})
  });
  document.getElementById('prog-section').style.display = 'block';
  startRefresh();
}
async function startContinuous() {
  const ivl = parseFloat(document.getElementById('interval').value) || 5;
  await fetch('/api/start', {
    method:'POST',
    headers:{'Content-Type':'application/json'},
    body: JSON.stringify({duration:0, interval:ivl})
  });
  startRefresh();
}
async function stopCollection() {
  await fetch('/api/stop', {method:'POST'});
}
function startRefresh() {
  clearInterval(refreshTimer);
  refreshTimer = setInterval(fetchState, {{POLL_INTERVAL}}000);
}

// Initial fetch and auto-start refresh
fetchState();
startRefresh();
</script>
</body>
</html>
""".replace("{{POLL_INTERVAL}}", str(POLL_INTERVAL))

# ── Flask routes ──────────────────────────────────────────────────────────────
@app.route("/")
def index():
    return render_template_string(HTML)

@app.route("/api/state")
def api_state():
    with state_lock:
        # Convert set to list for JSON
        bssids = sorted(state["bssids_seen"])
        return jsonify({
            "running":       state["running"],
            "sample_count":  len(state["samples"]),
            "elapsed":       state["elapsed"],
            "duration":      state["duration"],
            "interval":      state["interval"],
            "latest":        state["latest"],
            "averages":      state["averages"],
            "roam_count":    len(state["roam_events"]),
            "roam_events":   state["roam_events"][-20:],   # last 20
            "bssids_seen":   bssids,
            "adb_connected": adb_connected(),
            "error":         state["error"],
        })

@app.route("/api/start", methods=["POST"])
def api_start():
    with state_lock:
        if state["running"]:
            return jsonify({"status": "already running"}), 400
        data = request.get_json(force=True) or {}
        duration = int(data.get("duration", DEFAULT_DUR)) or None
        interval = float(data.get("interval", DEFAULT_INT))
        # Reset state
        state.update({
            "running": True,
            "samples": [],
            "roam_events": [],
            "averages": {},
            "latest": {},
            "session_start": time.time(),
            "duration": duration,
            "interval": interval,
            "elapsed": 0,
            "bssids_seen": set(),
            "error": None,
        })

    t = threading.Thread(target=collection_thread, args=(duration, interval), daemon=True)
    t.start()
    return jsonify({"status": "started", "duration": duration, "interval": interval})

@app.route("/api/stop", methods=["POST"])
def api_stop():
    with state_lock:
        state["running"] = False
    return jsonify({"status": "stopping"})

@app.route("/api/latest_summary")
def api_latest_summary():
    """Return the most recent saved summary JSON from LOG_DIR."""
    files = sorted(glob.glob(os.path.join(LOG_DIR, "summary_*.json")), reverse=True)
    if not files:
        return jsonify({"error": "no summaries found"}), 404
    with open(files[0]) as f:
        return jsonify(json.load(f))

# ── Entry point ───────────────────────────────────────────────────────────────
if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="Signal Dashboard Web App")
    ap.add_argument("--port",    type=int, default=5001, help="HTTP port (default 5001)")
    ap.add_argument("--host",    default="0.0.0.0",      help="Bind host (default 0.0.0.0)")
    ap.add_argument("--logdir",  default=LOG_DIR,        help="Survey log directory")
    args = ap.parse_args()
    LOG_DIR = args.logdir
    os.makedirs(LOG_DIR, exist_ok=True)
    print(f"  📡  Signal Dashboard → http://{args.host}:{args.port}")
    print(f"  Log dir: {LOG_DIR}")
    app.run(host=args.host, port=args.port, debug=False, threaded=True)
