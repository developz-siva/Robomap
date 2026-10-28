#!/usr/bin/env python3
"""
dashboard_app.py — WiFi/5G Live Dashboard + Survey Heatmapper + PDF Report
===========================================================================
Tabs:
  1. 📶 Live   — real-time ADB signal metrics, session averages, roaming events
  2. 📍 Survey — upload floor plan, click-to-place points, run iPerf3 per point
  3. 🗺 Heatmap — RBF-interpolated overlay per metric (RSSI, TCP/UDP throughput…)
                  Generate PDF report button

Install:
  pip install flask scipy numpy pillow fpdf2 matplotlib --break-system-packages
  sudo apt install iperf3 -y

Run:
  python3 dashboard_app.py [--port 5001] [--logdir /home/admin/survey_logs/]

iPerf3 server (run on any LAN machine):
  iperf3 -s
"""

import subprocess, re, json, csv, time, os, glob, threading, datetime, io, math
import base64, argparse, tempfile
from flask import Flask, jsonify, request, send_file, render_template_string

# Set matplotlib backend ONCE at module level before any other matplotlib import
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
matplotlib_lock = threading.Lock()   # matplotlib is not thread-safe

app      = Flask(__name__)

# ── Report job state (background PDF generation) ────────────────────────────────
report_job = {"running": False, "path": None, "error": None, "progress": ""}
report_lock = threading.Lock()

# ── Config ─────────────────────────────────────────────────────────────────────
LOG_DIR       = "/home/admin/survey_logs/"
UPLOAD_DIR    = "/home/admin/survey_logs/uploads/"
FLOORPLAN_PATH = "/home/admin/survey_logs/uploads/floorplan.png"
PATH_SAVE_FILE = "/home/admin/survey_logs/saved_path.json"
ROOMS_DIR     = "/home/admin/survey_logs/rooms/"   # named room profiles
DEFAULT_DUR   = 30
DEFAULT_INT   = 5.0
POLL_INTERVAL = 3

os.makedirs(LOG_DIR,    exist_ok=True)
os.makedirs(UPLOAD_DIR, exist_ok=True)

# ── Live state ─────────────────────────────────────────────────────────────────
state = {
    "running": False, "samples": [], "roam_events": [], "averages": {},
    "latest": {}, "session_start": None, "duration": DEFAULT_DUR,
    "interval": DEFAULT_INT, "elapsed": 0, "bssids_seen": set(), "error": None,
}
state_lock = threading.Lock()

# ── Survey state ───────────────────────────────────────────────────────────────
survey = {
    "floorplan_path": None,
    "floorplan_b64":  None,
    "fp_w": 0, "fp_h": 0,
    "points": [],
    "server_ip": "",
    "iperf_dur": 5,
    "path": [],           # [{px_pct, py_pct, is_test_point}]
    "fp_scale_w": 10.0,   # floor plan real-world width  (metres)
    "fp_scale_h":  8.0,   # floor plan real-world height (metres)
}
survey_lock = threading.Lock()

def _load_survey_from_disk():
    """Reload floor plan and saved path from disk on startup."""
    # Floor plan
    if os.path.exists(FLOORPLAN_PATH):
        try:
            from PIL import Image
            img = Image.open(FLOORPLAN_PATH).convert('RGB')
            buf = io.BytesIO(); img.save(buf, format='PNG'); buf.seek(0)
            b64 = base64.b64encode(buf.read()).decode()
            with survey_lock:
                survey["floorplan_path"] = FLOORPLAN_PATH
                survey["floorplan_b64"]  = b64
                survey["fp_w"], survey["fp_h"] = img.size
            print(f"  Loaded floor plan: {FLOORPLAN_PATH} ({img.size[0]}x{img.size[1]})")
        except Exception as e:
            print(f"  [WARN] Could not load floor plan: {e}")
    # Saved path
    if os.path.exists(PATH_SAVE_FILE):
        try:
            with open(PATH_SAVE_FILE) as f:
                data = json.load(f)
            with survey_lock:
                survey["path"]        = data.get("path", [])
                survey["fp_scale_w"]  = data.get("fp_scale_w", 10.0)
                survey["fp_scale_h"]  = data.get("fp_scale_h", 8.0)
            n = len(survey["path"])
            tp = sum(1 for w in survey["path"] if w.get("is_test_point"))
            print(f"  Loaded saved path: {n} waypoints, {tp} test points")
        except Exception as e:
            print(f"  [WARN] Could not load saved path: {e}")

# ── DUT config ──────────────────────────────────────────────────────────────────
# mode: "phone"    → ADB (Android phone connected via USB)
#       "usb_wifi" → USB WiFi adapter plugged into Pi (e.g. wlan1)
dut_config = {
    "mode":          "phone",
    "usb_interface": "wlan1",
}
dut_lock = threading.Lock()

# ── Robot control state ──────────────────────────────────────────────────────────
robot_state = {
    "mode":           "dashboard",  # dashboard | keyboard | bluetooth | auto_grid
    "auto_pos":       False,        # sensor-based auto floor-plan placement
    "position":       {"x": 0.0, "y": 0.0, "heading": 0.0},
    "grid_running":   False,
    "grid_progress":  "",
    "grid_cancel":    False,
    "path_running":   False,
    "path_progress":  "",
    "path_cancel":    False,
    "path_done":      0,
    "path_total":     0,
}
robot_lock = threading.Lock()

# Lazy motor import — only works on Pi with Adeept HAT wiring
_motor_mod = None
_motor_err = None
def _read_distance_cm():
    """Read latest HC-SR04 distance written by sensor_ctrl.py (cm), or None.
    Returns None if the file is older than 2 s (sensor daemon not running)
    so a stale value from a previous session cannot trigger a false wall-stop."""
    import os
    try:
        path = "/tmp/robomap_distance.txt"
        if time.time() - os.path.getmtime(path) > 2.0:
            return None          # stale — sensor_ctrl.py not running
        with open(path) as f:
            return float(f.read().strip())
    except Exception:
        return None

def _get_motor():
    global _motor_mod, _motor_err
    if _motor_mod is not None:
        return _motor_mod, None
    if _motor_err:
        return None, _motor_err
    try:
        import importlib.util
        _dir = os.path.dirname(os.path.abspath(__file__))
        spec = importlib.util.spec_from_file_location(
            "motor_ctrl", os.path.join(_dir, "motor_ctrl.py"))
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        _motor_mod = mod
        return _motor_mod, None
    except Exception as e:
        _motor_err = str(e)
        return None, _motor_err

_MOTOR_CMDS = {
    'fwd':   lambda m, s: m.forward(s),
    'back':  lambda m, s: m.backward(s),
    'left':  lambda m, s: m.strafe_left(s),
    'right': lambda m, s: m.strafe_right(s),
    'rotl':  lambda m, s: m.turn_left(s),
    'rotr':  lambda m, s: m.turn_right(s),
    'stop':  lambda m, s: m.stop(),
}

# ── Camera / Head servo ────────────────────────────────────────────────────────
# Head tilt servo on PCA9685 channel 0 (same board @ 0x5F).
# Angle 0°=down, 90°=centre, 150°=up (adjust limits to match your servo bracket).
_HEAD_TILT_ANGLE = 90   # degrees — start centred
_HEAD_TILT_MIN   = 30
_HEAD_TILT_MAX   = 150
_HEAD_TILT_STEP  = 15

_camera_lock = threading.Lock()
_camera_obj  = None   # picamera2 or cv2.VideoCapture instance

def _angle_to_duty(deg):
    """Convert servo angle (0-180°) to PCA9685 16-bit duty cycle."""
    pulse_us = 500 + (deg / 180.0) * 2000   # 500–2500 µs
    period_us = 1_000_000 / 50               # 50 Hz → 20 000 µs
    return int((pulse_us / period_us) * 65535)

def _set_head_tilt(deg):
    """Move tilt servo to absolute angle (degrees)."""
    global _HEAD_TILT_ANGLE
    deg = max(_HEAD_TILT_MIN, min(_HEAD_TILT_MAX, deg))
    _HEAD_TILT_ANGLE = deg
    try:
        import busio
        from board import SCL, SDA
        from adafruit_pca9685 import PCA9685 as _PCA
        i2c = busio.I2C(SCL, SDA)
        pca = _PCA(i2c, address=0x5f)
        pca.frequency = 50
        pca.channels[0].duty_cycle = _angle_to_duty(deg)
    except Exception as e:
        return str(e)
    return None

def _gen_camera_frames():
    """Generator: yield MJPEG frames from picamera2 (fallback: OpenCV)."""
    global _camera_obj
    try:
        from picamera2 import Picamera2
        with _camera_lock:
            if _camera_obj is None:
                cam = Picamera2()
                cfg = cam.create_video_configuration(
                    main={"size": (640, 480), "format": "RGB888"})
                cam.configure(cfg)
                cam.start()
                _camera_obj = cam
            cam = _camera_obj
        while True:
            frame = cam.capture_array()
            from PIL import Image as _Img
            buf = io.BytesIO()
            _Img.fromarray(frame).save(buf, format="JPEG", quality=70)
            yield (b"--frame\r\nContent-Type: image/jpeg\r\n\r\n"
                   + buf.getvalue() + b"\r\n")
            time.sleep(0.05)
    except Exception:
        # Fallback to OpenCV (USB webcam / legacy camera)
        try:
            import cv2
            with _camera_lock:
                if not isinstance(_camera_obj, type(None)):
                    pass  # reuse
                cap = cv2.VideoCapture(0)
                cap.set(cv2.CAP_PROP_FRAME_WIDTH,  640)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            while True:
                ok, frame = cap.read()
                if not ok:
                    time.sleep(0.1); continue
                _, jpg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
                yield (b"--frame\r\nContent-Type: image/jpeg\r\n\r\n"
                       + jpg.tobytes() + b"\r\n")
                time.sleep(0.05)
        except Exception:
            # No camera available — send a static grey placeholder frame
            from PIL import Image as _Img, ImageDraw as _Draw
            img = _Img.new("RGB", (320, 240), (40, 40, 40))
            _Draw.Draw(img).text((60, 110), "No camera found", fill=(180, 180, 180))
            buf = io.BytesIO(); img.save(buf, "JPEG"); data = buf.getvalue()
            while True:
                yield (b"--frame\r\nContent-Type: image/jpeg\r\n\r\n"
                       + data + b"\r\n")
                time.sleep(1)

METRIC_LABELS = {
    "rssi_dbm":     "Signal Strength (dBm)",
    "tx_mbps":      "TX Speed (Mbps)",
    "rx_mbps":      "RX Speed (Mbps)",
    "tcp_dl_mbps":  "TCP Download (Mbps)",
    "tcp_ul_mbps":  "TCP Upload (Mbps)",
    "udp_dl_mbps":  "UDP Download (Mbps)",
    "udp_ul_mbps":  "UDP Upload (Mbps)",
    "jitter_ms":    "Jitter (ms)",
    "lost_percent": "Lost Packets (%)",
    "nr_rsrp":      "5G NR RSRP (dBm)",
    "lte_rsrp":     "LTE RSRP (dBm)",
}

# ── ADB helpers ────────────────────────────────────────────────────────────────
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
    out = adb("dumpsys wifi"); info = {}
    m = re.search(r'BSSID:\s*([0-9a-fA-F:]{17})', out)
    info['bssid'] = m.group(1).lower() if m else None
    m = re.search(r'SSID:\s*"?([^"\n,]+)"?', out)
    info['ssid']  = m.group(1).strip() if m else None
    m = re.search(r'\bRSSI:\s*([-\d]+)', out)
    info['rssi_dbm'] = int(m.group(1)) if m else None
    m = re.search(r'Tx Link speed:\s*(\d+)\s*Mbps', out)
    info['tx_mbps']  = int(m.group(1)) if m else None
    m = re.search(r'Rx Link speed:\s*(\d+)\s*Mbps', out)
    info['rx_mbps']  = int(m.group(1)) if m else None
    m = re.search(r'Frequency:\s*(\d+)\s*MHz', out)
    info['freq_mhz'] = int(m.group(1)) if m else None
    info['band'] = ('5 GHz' if (info.get('freq_mhz') or 0) >= 5000 else '2.4 GHz') if info.get('freq_mhz') else None
    m = re.search(r'wifiStandard=(\d+)', out)
    info['wifi_std'] = {'4':'802.11n','5':'802.11ac','6':'Wi-Fi 6','7':'Wi-Fi 7'}.get(m.group(1)) if m else None
    return info

def get_cell():
    out = adb("dumpsys telephony.registry"); info = {}; INF = 2147483647
    def safe(pat, s):
        m = re.search(pat, s)
        return (lambda v: v if v != INF else None)(int(m.group(1))) if m else None
    info['nr_rsrp']  = safe(r'ssRsrp\s*=\s*([-\d]+)',      out)
    info['nr_rsrq']  = safe(r'ssRsrq\s*=\s*([-\d]+)',      out)
    info['nr_sinr']  = safe(r'ssSinr\s*=\s*([-\d]+)',      out)
    info['lte_rsrp'] = safe(r'(?<![s])rsrp\s*=\s*([-\d]+)',out) if info['nr_rsrp'] is None else None
    info['lte_snr']  = safe(r'rssnr\s*=\s*([-\d]+)',       out) if info['nr_rsrp'] is None else None
    return info

def get_wifi_usb(interface='wlan1'):
    """Read WiFi metrics from a local USB WiFi adapter using 'iw dev <iface> link'."""
    info = {}
    try:
        r = subprocess.run(['iw', 'dev', interface, 'link'],
                           capture_output=True, text=True, timeout=5)
        out = r.stdout
        if 'Not connected' in out:
            info['error'] = f'{interface} not connected to any AP'
            return info
        m = re.search(r'Connected to ([0-9a-fA-F:]{17})', out)
        info['bssid'] = m.group(1).lower() if m else None
        m = re.search(r'SSID:\s*(.+)', out)
        info['ssid'] = m.group(1).strip() if m else None
        m = re.search(r'signal:\s*([-\d]+)\s*dBm', out)
        info['rssi_dbm'] = int(m.group(1)) if m else None
        m = re.search(r'tx bitrate:\s*([\d.]+)', out)
        info['tx_mbps'] = round(float(m.group(1)), 1) if m else None
        m = re.search(r'rx bitrate:\s*([\d.]+)', out)
        info['rx_mbps'] = round(float(m.group(1)), 1) if m else None
        m = re.search(r'freq:\s*(\d+)', out)
        freq = int(m.group(1)) if m else None
        info['freq_mhz'] = freq
        if freq:
            if freq >= 5925:   info['band'] = '6 GHz'
            elif freq >= 5000: info['band'] = '5 GHz'
            else:              info['band'] = '2.4 GHz'
        # Wi-Fi 7 capable adapters will show VHT/HE/EHT in the bitrate line
        if 'EHT' in out:      info['wifi_std'] = 'Wi-Fi 7'
        elif 'HE' in out:     info['wifi_std'] = 'Wi-Fi 6'
        elif 'VHT' in out:    info['wifi_std'] = '802.11ac'
        elif 'MCS' in out:    info['wifi_std'] = '802.11n'
    except FileNotFoundError:
        info['error'] = 'iw not found — sudo apt install iw'
    except Exception as e:
        info['error'] = str(e)
    return info

def compute_avgs(samples):
    avgs = {}
    for k in ['rssi_dbm','tx_mbps','rx_mbps']:
        v = [s.get('wifi',{}).get(k) for s in samples if s.get('wifi',{}).get(k) is not None]
        avgs[k] = round(sum(v)/len(v),1) if v else None
    for k in ['nr_rsrp','nr_rsrq','nr_sinr','lte_rsrp','lte_snr']:
        v = [s.get('cell',{}).get(k) for s in samples if s.get('cell',{}).get(k) is not None]
        avgs[k] = round(sum(v)/len(v),1) if v else None
    return avgs

# ── iPerf3 helpers ─────────────────────────────────────────────────────────────
def run_iperf(server_ip, duration=5, protocol='tcp', reverse=False, udp_bw='50M'):
    if not server_ip:
        return {'error': 'No server IP set'}
    cmd = ['iperf3', '-c', server_ip, '-t', str(duration), '-J']
    if protocol == 'udp':
        cmd += ['-u', '-b', udp_bw, '--get-server-output']
    if reverse:
        cmd += ['-R']
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=duration + 20)
        d = json.loads(r.stdout)
        if protocol == 'udp':
            s = d['end']['sum']
            return {'mbps':         round(s['bits_per_second']/1e6, 2),
                    'jitter_ms':    round(s.get('jitter_ms', 0), 2),
                    'lost_packets': s.get('lost_packets', 0),
                    'lost_percent': round(s.get('lost_percent', 0), 2),
                    'packets':      s.get('packets', 0)}
        else:
            key = 'sum_received' if reverse else 'sum_sent'
            s   = d['end'].get(key, {})
            return {'mbps':        round(s.get('bits_per_second', 0)/1e6, 2),
                    'retransmits': d['end'].get('sum_sent', {}).get('retransmits', 0)}
    except subprocess.TimeoutExpired:
        return {'error': 'iperf3 timed out'}
    except FileNotFoundError:
        return {'error': 'iperf3 not found — sudo apt install iperf3'}
    except Exception as e:
        return {'error': str(e)}

def _parse_iperf_json(d, protocol, reverse):
    """Shared JSON parsing for iperf3 output regardless of execution method.

    UDP notes:
    - d['end']['sum'] contains SENDER stats (bits_per_second = what was sent,
      which equals the -b target rate, NOT the received WiFi throughput).
    - Receiver stats (jitter, lost_percent) are returned by the server and
      embedded in d['end']['sum'] when --get-server-output is used.
    - For DL (reverse): client is receiver → jitter/loss in d['end']['sum']
      are the client's received stats — correct.
    - For UL (normal):  server is receiver → jitter/loss only available via
      server_output_json in d. We extract those here.
    - Actual received Mbps for UDP is taken from server_output_json when
      available, otherwise falls back to sender rate (marked as sent_mbps).
    """
    if protocol == 'udp':
        s = d['end']['sum']
        result = {
            'sent_mbps':    round(s.get('bits_per_second', 0) / 1e6, 2),
            'jitter_ms':    round(s.get('jitter_ms', 0), 2),
            'lost_packets': s.get('lost_packets', 0),
            'lost_percent': round(s.get('lost_percent', 0), 2),
            'packets':      s.get('packets', 0),
        }
        # Try to get actual received throughput from server output
        srv = d.get('server_output_json') or {}
        srv_sum = (srv.get('end') or {}).get('sum') or {}
        if srv_sum.get('bits_per_second'):
            result['mbps'] = round(srv_sum['bits_per_second'] / 1e6, 2)
            # Prefer server-side jitter/loss (receiver is authoritative)
            if srv_sum.get('jitter_ms') is not None:
                result['jitter_ms']    = round(srv_sum['jitter_ms'], 2)
                result['lost_percent'] = round(srv_sum.get('lost_percent', 0), 2)
                result['lost_packets'] = srv_sum.get('lost_packets', 0)
        else:
            # No server output — for DL the client IS the receiver so sum is correct
            # For UL the sender rate is all we have
            result['mbps'] = result['sent_mbps']
        return result
    else:
        key = 'sum_received' if reverse else 'sum_sent'
        s   = d['end'].get(key, {})
        return {'mbps':        round(s.get('bits_per_second', 0) / 1e6, 2),
                'retransmits': d['end'].get('sum_sent', {}).get('retransmits', 0)}

def run_iperf_adb(server_ip, duration=5, protocol='tcp', reverse=False):
    """Run iperf3 ON THE PHONE via 'adb shell'.
    Requires iperf3 binary pushed to /data/local/tmp/iperf3 on the phone:
      adb push iperf3-arm64 /data/local/tmp/iperf3
      adb shell chmod +x /data/local/tmp/iperf3
    """
    if not server_ip:
        return {'error': 'No server IP set'}
    cmd_str = f'/data/local/tmp/iperf3 -c {server_ip} -t {duration} -J'
    if protocol == 'udp': cmd_str += ' -u -b 50M --get-server-output'
    if reverse:           cmd_str += ' -R'
    try:
        r = subprocess.run(['adb', 'shell', cmd_str],
                           capture_output=True, text=True, timeout=duration + 20)
        raw = r.stdout.strip()
        if not raw or raw.startswith('iperf3: error'):
            return {'error': raw or 'iperf3 not found on phone — see install note'}
        d = json.loads(raw)
        return _parse_iperf_json(d, protocol, reverse)
    except subprocess.TimeoutExpired:
        return {'error': 'iperf3 (phone ADB) timed out'}
    except json.JSONDecodeError:
        return {'error': f'iperf3 ADB parse error: {r.stdout[:120]}'}
    except Exception as e:
        return {'error': f'ADB iperf3: {e}'}

def run_iperf_local(server_ip, duration=5, protocol='tcp', reverse=False, interface=None, udp_bw='50M'):
    """Run iperf3 locally on the Pi, optionally bound to a specific interface (e.g. wlan1)."""
    if not server_ip:
        return {'error': 'No server IP set'}
    cmd = ['iperf3', '-c', server_ip, '-t', str(duration), '-J']
    if interface:         cmd += ['--bind-dev', interface]
    if protocol == 'udp': cmd += ['-u', '-b', udp_bw, '--get-server-output']
    if reverse:           cmd += ['-R']
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=duration + 20)
        d = json.loads(r.stdout)
        return _parse_iperf_json(d, protocol, reverse)
    except subprocess.TimeoutExpired:
        return {'error': 'iperf3 (local) timed out'}
    except FileNotFoundError:
        return {'error': 'iperf3 not found — sudo apt install iperf3'}
    except Exception as e:
        return {'error': str(e)}

def run_iperf_dut(server_ip, duration=5, protocol='tcp', reverse=False, udp_bw='50M'):
    """Dispatch iperf3 to the correct DUT based on dut_config['mode']."""
    with dut_lock:
        mode  = dut_config['mode']
        iface = dut_config['usb_interface']
    if mode == 'usb_wifi':
        return run_iperf_local(server_ip, duration, protocol, reverse, interface=iface, udp_bw=udp_bw)
    else:  # phone (ADB)
        return run_iperf_adb(server_ip, duration, protocol, reverse)

def get_wifi_dut():
    """Get WiFi metrics from whichever DUT is active."""
    with dut_lock:
        mode  = dut_config['mode']
        iface = dut_config['usb_interface']
    if mode == 'usb_wifi':
        return get_wifi_usb(iface), {}
    else:
        return get_wifi(), get_cell()

# ── Heatmap generation ─────────────────────────────────────────────────────────
def generate_heatmap_img(points, metric, floorplan_path, radius=30):
    try:
        import numpy as np
        from scipy.interpolate import RBFInterpolator
        from PIL import Image
    except ImportError as e:
        return None, f"Missing library: {e}"

    valid = [p for p in points if p.get(metric) is not None]
    if len(valid) < 3:
        return None, f"Need at least 3 points with '{metric}' data (have {len(valid)})"
    if not floorplan_path or not os.path.exists(floorplan_path):
        return None, "No floor plan uploaded"

    img  = Image.open(floorplan_path).convert('RGB')
    w, h = img.size

    xs   = np.array([p['px_pct'] for p in valid], dtype=float)
    ys   = np.array([p['py_pct'] for p in valid], dtype=float)
    vals = np.array([p[metric]   for p in valid], dtype=float)

    res  = 250
    xi   = np.linspace(0, 100, res);  yi = np.linspace(0, 100, res)
    Xi, Yi = np.meshgrid(xi, yi)

    rbf = RBFInterpolator(np.column_stack([xs, ys]), vals,
                          smoothing=max(0.1, radius/10.0), kernel='linear')
    Zi  = rbf(np.column_stack([Xi.ravel(), Yi.ravel()])).reshape(res, res)

    dpi = 96
    with matplotlib_lock:
        fig, ax = plt.subplots(figsize=(w/dpi, h/dpi), dpi=dpi)
        fig.subplots_adjust(0, 0, 1, 1);  ax.axis('off')
        ax.imshow(img, extent=[0, 100, 100, 0], aspect='auto')

        rev_cmap = metric in ('jitter_ms', 'lost_percent', 'lost_packets')
        cmap = 'RdYlGn_r' if rev_cmap else 'RdYlGn'
        im   = ax.imshow(Zi, extent=[0, 100, 100, 0], alpha=0.55, cmap=cmap,
                         vmin=float(np.percentile(vals, 5)),
                         vmax=float(np.percentile(vals, 95)),
                         aspect='auto', origin='upper')

        ax.scatter(xs, ys, c='white', s=70, zorder=5, edgecolors='black', linewidths=1.5)
        for i, p in enumerate(valid):
            ax.annotate(f"{p[metric]:.0f}", (xs[i], ys[i]),
                        xytext=(5, 5), textcoords='offset points',
                        fontsize=8, color='white', fontweight='bold',
                        bbox=dict(boxstyle='round,pad=0.15', facecolor='#000000aa', alpha=0.7))

        plt.colorbar(im, ax=ax, fraction=0.03, pad=0.01,
                     label=METRIC_LABELS.get(metric, metric))

        buf = io.BytesIO()
        fig.savefig(buf, format='png', dpi=dpi, bbox_inches='tight')
        buf.seek(0);  plt.close(fig)
    return base64.b64encode(buf.read()).decode(), None

# ── PDF report ─────────────────────────────────────────────────────────────────
def generate_pdf(points, floorplan_path, heatmaps):
    try:
        from fpdf import FPDF
    except ImportError:
        return None, "fpdf2 not installed — pip install fpdf2 --break-system-packages"

    pdf = FPDF(); pdf.set_auto_page_break(auto=True, margin=15)

    # Cover page
    pdf.add_page()
    pdf.set_fill_color(26, 54, 96); pdf.rect(0, 0, 210, 65, 'F')
    pdf.set_font('Helvetica', 'B', 28); pdf.set_text_color(255,255,255)
    pdf.set_xy(10, 10); pdf.cell(0, 14, 'Robomap', align='C')
    pdf.set_font('Helvetica', 'B', 16)
    pdf.set_xy(10, 26); pdf.cell(0, 10, 'WiFi / 5G Survey Report', align='C')
    pdf.set_font('Helvetica', '', 11)
    pdf.set_xy(10, 40); pdf.cell(0, 8, datetime.datetime.now().strftime('Generated: %Y-%m-%d  %H:%M'), align='C')
    pdf.set_xy(10, 50); pdf.cell(0, 8, f"Survey points: {len(points)}", align='C')
    pdf.set_text_color(0,0,0); pdf.set_xy(10, 74)

    def col_avg(k):
        v = [p[k] for p in points if p.get(k) is not None]
        return round(sum(v)/len(v),1) if v else None

    pdf.set_font('Helvetica','B',14); pdf.cell(0,8,'Signal Summary',ln=True)
    pdf.set_font('Helvetica','',11);  pdf.ln(2)
    for label, key, unit in [
        ('Avg RSSI',         'rssi_dbm',    'dBm'),
        ('Avg TX Speed',     'tx_mbps',     'Mbps'),
        ('Avg TCP Download', 'tcp_dl_mbps', 'Mbps'),
        ('Avg TCP Upload',   'tcp_ul_mbps', 'Mbps'),
        ('Avg UDP Download', 'udp_dl_mbps', 'Mbps'),
        ('Avg Jitter',       'jitter_ms',   'ms'),
        ('Avg Lost Packets', 'lost_percent','%'),
    ]:
        v = col_avg(key)
        if v is not None:
            pdf.cell(85,7,label+':'); pdf.cell(40,7,f"{v} {unit}",ln=True)

    # Floor plan page
    if floorplan_path and os.path.exists(floorplan_path):
        pdf.add_page()
        pdf.set_font('Helvetica','B',14); pdf.cell(0,10,'Floor Plan',ln=True)
        try: pdf.image(floorplan_path, x=10, w=190)
        except Exception: pass

    # Heatmap pages
    for metric, b64 in heatmaps.items():
        if not b64: continue
        pdf.add_page()
        pdf.set_font('Helvetica','B',14)
        pdf.cell(0,10,f"Heatmap: {METRIC_LABELS.get(metric,metric)}",ln=True)
        try:
            raw = base64.b64decode(b64)
            tf  = tempfile.NamedTemporaryFile(delete=False, suffix='.png')
            tf.write(raw); tf.flush(); tf.close()
            pdf.image(tf.name, x=10, w=190); os.unlink(tf.name)
        except Exception: pass

    # Data table
    if points:
        pdf.add_page()
        pdf.set_font('Helvetica','B',14); pdf.cell(0,10,'Survey Data Table',ln=True); pdf.ln(2)
        cols   = ['#','RSSI','TX','TCP DL','TCP UL','UDP DL','Jitter','Loss%','SSID']
        widths = [10, 18,   18,  22,      22,      22,      18,     15,    41]
        pdf.set_fill_color(26,54,96); pdf.set_text_color(255,255,255)
        pdf.set_font('Helvetica','B',8)
        for c,w in zip(cols,widths): pdf.cell(w,7,c,border=1,fill=True)
        pdf.ln(); pdf.set_text_color(0,0,0); pdf.set_font('Helvetica','',8)
        for i,p in enumerate(points):
            fl = i%2==1
            pdf.set_fill_color(240,245,255) if fl else pdf.set_fill_color(255,255,255)
            row = [str(i+1),
                   str(p.get('rssi_dbm') or '-'), str(p.get('tx_mbps') or '-'),
                   str(p.get('tcp_dl_mbps') or '-'), str(p.get('tcp_ul_mbps') or '-'),
                   str(p.get('udp_dl_mbps') or '-'), str(p.get('jitter_ms') or '-'),
                   str(p.get('lost_percent') or '-'), str(p.get('ssid') or '-')]
            for val,w in zip(row,widths): pdf.cell(w,6,val,border=1,fill=fl)
            pdf.ln()

    path = os.path.join(LOG_DIR, f"report_{datetime.datetime.now().strftime('%Y%m%d_%H%M%S')}.pdf")
    pdf.output(path)
    return path, None

# ── Live collection thread ─────────────────────────────────────────────────────
def collection_thread(duration, interval):
    os.makedirs(LOG_DIR, exist_ok=True)
    tag = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    SF  = os.path.join(LOG_DIR, f"survey_{tag}.csv")
    RF  = os.path.join(LOG_DIR, f"roaming_{tag}.csv")
    SFIELDS = ['timestamp','bssid','ssid','rssi_dbm','tx_mbps','rx_mbps',
               'freq_mhz','band','wifi_std','nr_rsrp','nr_rsrq','nr_sinr','lte_rsrp','lte_snr']
    RFIELDS = ['timestamp','from_bssid','to_bssid','rssi_at_roam','roam_latency_ms']
    prev_bssid = None; prev_time = None
    with open(SF,'w',newline='') as sf, open(RF,'w',newline='') as rf:
        sw = csv.DictWriter(sf,fieldnames=SFIELDS); sw.writeheader()
        rw = csv.DictWriter(rf,fieldnames=RFIELDS); rw.writeheader()
        start = time.time()
        while True:
            t0 = time.time(); elapsed = t0 - start
            if duration and elapsed >= duration: break
            with state_lock:
                if not state["running"]: break
            ts   = datetime.datetime.now().isoformat(timespec='seconds')
            wifi = get_wifi(); cell = get_cell(); bssid = wifi.get('bssid')
            if prev_bssid and bssid and bssid != prev_bssid:
                lat = int((time.time()-prev_time)*1000) if prev_time else None
                rrow = {'timestamp':ts,'from_bssid':prev_bssid,'to_bssid':bssid,
                        'rssi_at_roam':wifi.get('rssi_dbm'),'roam_latency_ms':lat}
                rw.writerow(rrow); rf.flush()
                with state_lock: state["roam_events"].append(rrow)
            prev_bssid = bssid; prev_time = time.time()
            row = {'timestamp':ts,
                   **{k:wifi.get(k) for k in ['bssid','ssid','rssi_dbm','tx_mbps','rx_mbps','freq_mhz','band','wifi_std']},
                   **{k:cell.get(k) for k in ['nr_rsrp','nr_rsrq','nr_sinr','lte_rsrp','lte_snr']}}
            sw.writerow(row); sf.flush()
            with state_lock:
                state["samples"].append({'wifi':wifi,'cell':cell,'ts':ts})
                state["latest"]  = {'wifi':wifi,'cell':cell,'ts':ts}
                state["elapsed"] = elapsed
                if bssid: state["bssids_seen"].add(bssid)
                if len(state["samples"])>=2: state["averages"] = compute_avgs(state["samples"])
            time.sleep(max(0, interval-(time.time()-t0)))
    with state_lock:
        avgs = state["averages"]
        summary = {"session_start":datetime.datetime.fromtimestamp(start).isoformat(),
                   "session_end":datetime.datetime.now().isoformat(),
                   "duration_s":round(time.time()-start,1),"samples":len(state["samples"]),
                   "averages":avgs,"roam_count":len(state["roam_events"]),
                   "bssids_seen":sorted(state["bssids_seen"])}
        with open(os.path.join(LOG_DIR,f"summary_{tag}.json"),'w') as jf: json.dump(summary,jf,indent=2)
        state["running"] = False

# ── HTML ───────────────────────────────────────────────────────────────────────
HTML = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Robomap Dashboard</title>
<style>
:root{--bg:#0d1117;--card:#161b22;--border:#30363d;--blue:#58a6ff;--green:#3fb950;
  --yellow:#e3b341;--red:#f85149;--purple:#bc8cff;--cyan:#39d353;--text:#c9d1d9;--dim:#6e7681;--white:#f0f6fc;}
*{box-sizing:border-box;margin:0;padding:0;}
body{background:var(--bg);color:var(--text);font-family:'Segoe UI',system-ui,sans-serif;padding:16px;}
h1{color:var(--blue);font-size:1.4rem;margin-bottom:4px;}
.sub{color:var(--dim);font-size:.85rem;margin-bottom:16px;}
.tab-bar{display:flex;gap:4px;margin-bottom:18px;border-bottom:1px solid var(--border);}
.tab-btn{padding:8px 20px;border:none;background:transparent;color:var(--dim);cursor:pointer;
  font-size:.9rem;border-bottom:2px solid transparent;transition:.15s;}
.tab-btn.active{color:var(--white);border-bottom-color:var(--blue);}
.tab-btn:hover:not(.active){color:var(--text);}
.tab-pane{display:none;} .tab-pane.active{display:block;}
.grid{display:grid;gap:14px;grid-template-columns:repeat(auto-fit,minmax(240px,1fr));}
.card{background:var(--card);border:1px solid var(--border);border-radius:10px;padding:16px;}
.card-title{color:var(--dim);font-size:.72rem;text-transform:uppercase;letter-spacing:.08em;margin-bottom:10px;}
.metric{font-size:2rem;font-weight:700;margin-bottom:4px;}
.metric-sub{font-size:.85rem;color:var(--dim);}
.green{color:var(--green);}.yellow{color:var(--yellow);}.red{color:var(--red);}
.blue{color:var(--blue);}.cyan{color:var(--cyan);}.dim{color:var(--dim);}
.bar-wrap{height:8px;background:var(--border);border-radius:4px;margin:8px 0;overflow:hidden;}
.bar-fill{height:100%;border-radius:4px;transition:width .5s;}
.ctrl{background:var(--card);border:1px solid var(--border);border-radius:10px;padding:16px;margin-bottom:14px;}
.ctrl h2{color:var(--white);font-size:1rem;margin-bottom:12px;}
.row{display:flex;flex-wrap:wrap;gap:10px;align-items:flex-end;}
label{font-size:.78rem;color:var(--dim);display:block;margin-bottom:3px;}
input[type=number],input[type=text]{background:var(--bg);border:1px solid var(--border);
  color:var(--white);padding:7px 11px;border-radius:6px;font-size:.9rem;}
input[type=number]{width:110px;} input[type=text]{width:180px;}
select{background:var(--bg);border:1px solid var(--border);color:var(--white);padding:7px 11px;border-radius:6px;font-size:.9rem;}
button{padding:8px 18px;border:none;border-radius:6px;font-size:.85rem;font-weight:600;cursor:pointer;transition:opacity .15s;}
button:hover{opacity:.85;}
.bg{background:var(--green);color:#000;}.br{background:var(--red);color:#fff;}
.bb{background:var(--blue);color:#000;}.bd{background:#30363d;color:var(--text);}.bp{background:var(--purple);color:#000;}
.status-bar{display:flex;align-items:center;gap:10px;background:var(--card);
  border:1px solid var(--border);border-radius:8px;padding:9px 14px;margin-bottom:14px;font-size:.9rem;}
.dot{width:10px;height:10px;border-radius:50%;}
.dot.run{background:var(--green);animation:pulse 1.2s infinite;}
.dot.stop{background:var(--dim);}
@keyframes pulse{0%,100%{opacity:1}50%{opacity:.3}}
.prog-wrap{height:4px;background:var(--border);border-radius:2px;margin:8px 0 10px;overflow:hidden;}
.prog-fill{height:100%;background:var(--blue);border-radius:2px;transition:width .5s;}
table{width:100%;border-collapse:collapse;font-size:.82rem;margin-top:8px;}
th{text-align:left;color:var(--dim);padding:6px 8px;border-bottom:1px solid var(--border);font-weight:500;}
td{padding:6px 8px;border-bottom:1px solid #21262d;}
#fp-wrap{position:relative;background:#111;border:1px solid var(--border);border-radius:8px;
  overflow:hidden;min-height:180px;margin-top:10px;}
#fp-canvas{display:block;max-width:100%;cursor:crosshair;}
.fp-ph{color:var(--dim);text-align:center;padding:60px 20px;font-size:.9rem;}
#hm-img-wrap{background:#111;border:1px solid var(--border);border-radius:8px;overflow:hidden;margin-top:12px;}
#hm-img{max-width:100%;display:block;}
.chk-row{display:flex;flex-wrap:wrap;gap:12px;margin-top:6px;}
.chk-row label{display:flex;align-items:center;gap:6px;font-size:.85rem;color:var(--text);cursor:pointer;}
.sec{color:var(--white);font-size:1rem;font-weight:600;margin:16px 0 10px;}
/* Robot tab */
.dpad{display:grid;grid-template-columns:repeat(3,58px);grid-template-rows:repeat(3,58px);gap:6px;margin:14px auto;width:fit-content;}
.dpad button{width:58px;height:58px;font-size:1.5rem;border-radius:8px;background:#21262d;border:1px solid var(--border);color:var(--text);cursor:pointer;transition:background .1s;user-select:none;}
.dpad button:active,.dpad button.held{background:var(--blue);color:#000;}
.dpad .dcenter{font-size:1.1rem;background:var(--red);color:#fff;border-color:var(--red);}
.radio-row{display:flex;flex-wrap:wrap;gap:8px;margin-bottom:14px;}
.radio-row label{display:flex;align-items:center;gap:6px;padding:8px 14px;border:1px solid var(--border);border-radius:6px;cursor:pointer;font-size:.85rem;color:var(--dim);}
.radio-row label:has(input:checked){border-color:var(--blue);color:var(--white);background:#0d1f33;}
.info-box{background:#0d1117;border:1px solid var(--border);border-radius:6px;padding:12px;font-size:.83rem;color:var(--dim);line-height:1.8;}
.info-box code{color:var(--cyan);font-family:monospace;}
.speed-row{display:flex;align-items:center;gap:10px;margin-bottom:4px;}
/* Path drawing */
.path-toolbar{display:flex;flex-wrap:wrap;gap:8px;align-items:center;margin:10px 0 6px;}
#btn-path-mode.active{background:var(--yellow);color:#000;}
#fp-canvas.path-mode{cursor:crosshair;}
</style>
</head>
<body>
<h1>&#128225; Robomap &mdash; WiFi/5G Dashboard</h1>
<p class="sub">Live monitoring &middot; Floor plan survey &middot; iPerf3 throughput &middot; Heatmaps &middot; PDF reports</p>

<div class="tab-bar">
  <button class="tab-btn active" onclick="showTab('live',this)">&#128246; Live</button>
  <button class="tab-btn"        onclick="showTab('survey',this)">&#128205; Survey</button>
  <button class="tab-btn"        onclick="showTab('heatmap',this)">&#128506; Heatmap</button>
  <button class="tab-btn"        onclick="showTab('robot',this)">&#129302; Robot</button>
</div>

<!-- LIVE TAB -->
<div id="tab-live" class="tab-pane active">
<div class="ctrl">
  <h2>&#9654; Collection Control</h2>
  <div class="row">
    <div><label>Duration (s)</label><input type="number" id="duration" value="30" min="5" max="3600"></div>
    <div><label>Interval (s)</label><input type="number" id="interval" value="5" min="1" max="60" step="0.5"></div>
    <button class="bg" id="btn-start" onclick="startCol()">&#9654; Start</button>
    <button class="bb" id="btn-cont"  onclick="startCont()">&#8635; Continuous</button>
    <button class="br" id="btn-stop"  onclick="stopCol()" style="display:none">&#9632; Stop</button>
  </div>
  <div id="prog-sec" style="display:none;margin-top:10px;">
    <div style="display:flex;justify-content:space-between;font-size:.78rem;color:var(--dim)">
      <span id="prog-lbl">0s / 0s</span><span id="prog-pct">0%</span></div>
    <div class="prog-wrap"><div class="prog-fill" id="prog-fill" style="width:0%"></div></div>
  </div>
</div>
<div class="status-bar"><div class="dot stop" id="status-dot"></div><span id="status-txt">Idle</span></div>
<div class="sec">Live Signal</div>
<div class="grid">
  <div class="card"><div class="card-title">WiFi RSSI</div>
    <div class="metric dim" id="rssi-val">&#8212;</div>
    <div class="bar-wrap"><div class="bar-fill" id="rssi-bar" style="width:0%;background:#6e7681"></div></div>
    <div class="metric-sub" id="rssi-q">No data</div></div>
  <div class="card"><div class="card-title">TX / RX Speed</div>
    <div class="metric dim" id="tx-val">&#8212;</div><div class="metric-sub" id="rx-val">RX: &#8212;</div></div>
  <div class="card"><div class="card-title">Access Point</div>
    <div style="font-size:1.1rem;font-weight:700;color:var(--cyan)" id="ssid-val">&#8212;</div>
    <div class="metric-sub" style="margin-top:6px" id="bssid-val">BSSID: &#8212;</div>
    <div class="metric-sub" id="band-val">&#8212;</div></div>
  <div class="card"><div class="card-title">Cellular</div>
    <div class="metric dim" id="cell-val">&#8212;</div>
    <div class="metric-sub" id="cell-sinr">&#8212;</div>
    <div class="metric-sub" id="cell-type">&#8212;</div></div>
</div>
<div id="avg-sec" style="display:none">
  <div class="sec">Session Averages</div>
  <div class="grid">
    <div class="card"><div class="card-title">Avg RSSI</div>
      <div class="metric dim" id="avg-rssi">&#8212;</div><div class="metric-sub" id="avg-rssi-q">&#8212;</div></div>
    <div class="card"><div class="card-title">Avg TX / RX</div>
      <div class="metric dim" id="avg-tx">&#8212;</div><div class="metric-sub" id="avg-rx">&#8212;</div></div>
    <div class="card"><div class="card-title">Avg Cellular</div>
      <div class="metric dim" id="avg-cell">&#8212;</div><div class="metric-sub" id="avg-cell-l">&#8212;</div></div>
    <div class="card"><div class="card-title">Samples / Roaming</div>
      <div class="metric blue" id="avg-n">0</div><div class="metric-sub" id="avg-roam">Roaming: 0</div></div>
  </div>
</div>
<div id="roam-sec" style="display:none">
  <div class="sec">Roaming Events</div>
  <div class="card"><table>
    <thead><tr><th>Time</th><th>From BSSID</th><th>To BSSID</th><th>RSSI</th><th>Latency</th></tr></thead>
    <tbody id="roam-tbody"></tbody>
  </table></div>
</div>
</div>

<!-- SURVEY TAB -->
<div id="tab-survey" class="tab-pane">
<div class="ctrl">
  <h2>&#9881; DUT Mode</h2>
  <div class="row" style="align-items:flex-start;gap:20px;flex-wrap:wrap;">
    <div>
      <label>Device Under Test (DUT)</label>
      <div style="display:flex;gap:10px;margin-top:6px;">
        <label style="display:flex;align-items:center;gap:6px;cursor:pointer;color:var(--white)">
          <input type="radio" name="dut-mode" value="phone" checked onchange="setDut()">
          📱 Phone (ADB)
        </label>
        <label style="display:flex;align-items:center;gap:6px;cursor:pointer;color:var(--white)">
          <input type="radio" name="dut-mode" value="usb_wifi" onchange="setDut()">
          📡 USB WiFi Adapter
        </label>
      </div>
    </div>
    <div id="iface-wrap" style="display:none">
      <label>USB Interface Name</label>
      <input type="text" id="usb-iface" value="wlan1" placeholder="wlan1" style="width:120px"
             onchange="setDut()">
    </div>
    <div id="dut-status" style="font-size:.82rem;color:var(--dim);align-self:flex-end;padding-bottom:4px"></div>
  </div>
  <div id="phone-note" style="margin-top:10px;font-size:.8rem;color:var(--dim)">
    iPerf3 runs via <code style="color:var(--cyan)">adb shell /data/local/tmp/iperf3</code>.
    Push the binary first: <code style="color:var(--cyan)">adb push iperf3-arm64 /data/local/tmp/iperf3 &amp;&amp; adb shell chmod +x /data/local/tmp/iperf3</code>
  </div>
  <div id="usb-note" style="margin-top:10px;font-size:.8rem;color:var(--dim);display:none">
    WiFi metrics read from <code style="color:var(--cyan)">iw dev wlan1 link</code>.
    iPerf3 runs locally on the Pi bound to the USB interface.
    Make sure the USB adapter is connected to your test WiFi network.
  </div>
</div>
<div class="ctrl">
  <h2>&#9881; Survey Settings</h2>
  <div class="row">
    <div><label>iPerf3 Server IP</label><input type="text" id="srv-ip" placeholder="192.168.1.x"></div>
    <div><label>Test Duration (s)</label><input type="number" id="ip-dur" value="5" min="2" max="30"></div>
    <div><label>UDP Target Bandwidth</label>
      <select id="udp-bw" style="width:110px">
        <option value="20M">20 Mbps</option>
        <option value="50M" selected>50 Mbps</option>
        <option value="100M">100 Mbps</option>
        <option value="200M">200 Mbps</option>
        <option value="500M">500 Mbps</option>
      </select>
    </div>
  </div>
  <p style="font-size:.78rem;color:var(--dim);margin-top:6px">
    UDP target = what the sender aims for. Jitter &amp; packet loss are measured at the receiver (actual WiFi quality).
  </p>
  <div style="margin-top:10px;">
    <label style="margin-bottom:6px;display:block">Tests to run at each point</label>
    <div class="chk-row">
      <label><input type="checkbox" id="chk-tcpdl" checked> TCP Download</label>
      <label><input type="checkbox" id="chk-tcpul" checked> TCP Upload</label>
      <label><input type="checkbox" id="chk-udpdl" checked> UDP Download</label>
      <label><input type="checkbox" id="chk-udpul"> UDP Upload</label>
      <label><input type="checkbox" id="chk-wifi" checked> WiFi metrics</label>
    </div>
  </div>
</div>
<div class="ctrl">
  <h2>Floor Plan</h2>
  <div class="row">
    <div><label>Load floor plan (PNG / JPG)</label>
      <input type="file" id="fp-file" accept="image/*" onchange="uploadFloorplan(this)" style="color:var(--text)"></div>
    <button class="bd" onclick="clearPoints()" style="margin-left:auto">Clear all points</button>
  </div>
  <!-- Room profiles -->
  <div style="margin-bottom:4px;display:flex;gap:4px;align-items:center;flex-wrap:wrap">
    <span style="font-size:.8rem;color:var(--dim)">Floor:</span>
    <button id="fl-btn-1" class="bb" onclick="selectFloor(1)" style="padding:2px 10px;font-size:.8rem">1st</button>
    <button id="fl-btn-2" class="bd" onclick="selectFloor(2)" style="padding:2px 10px;font-size:.8rem">2nd</button>
    <span id="fl-label" style="font-size:.78rem;color:var(--dim);margin-left:2px">Floor 1 active</span>
  </div>
  <div class="path-toolbar" style="margin-bottom:6px;gap:6px;flex-wrap:wrap">
    <span style="font-size:.8rem;color:var(--dim);align-self:center">Room:</span>
    <select id="room-select" style="background:var(--panel);color:var(--white);border:1px solid var(--border);border-radius:4px;padding:3px 6px;font-size:.83rem">
      <option value="">— select room —</option>
    </select>
    <button class="bb" onclick="loadRoom()" title="Load selected room's floor plan + path">&#8595; Load</button>
    <input id="room-name" type="text" placeholder="e.g. Living Room" style="background:var(--panel);color:var(--white);border:1px solid var(--border);border-radius:4px;padding:3px 8px;font-size:.83rem;width:130px">
    <button class="bg" onclick="saveRoom()" title="Save current floor plan + path as a room profile">&#128190; Save Room</button>
    <span id="room-msg" style="font-size:.78rem;color:var(--dim)"></span>
  </div>
  <!-- Path drawing toolbar -->
  <div class="path-toolbar">
    <button id="btn-path-mode" class="bb" onclick="togglePathMode()">&#9998; Draw Path</button>
    <button class="bd" onclick="undoWaypoint()">&#8617; Undo</button>
    <button class="br" onclick="clearPath()">&#10005; Clear Path</button>
    <span id="path-mode-hint" style="font-size:.78rem;color:var(--dim)">
      Normal mode &mdash; click map to place a manual survey point
    </span>
  </div>
  <p style="font-size:.78rem;color:var(--dim);margin-bottom:6px">
    <span id="path-click-hint">Click map to place point &rarr; press <b style="color:var(--white)">Measure at this point</b>.</span>
    <span id="path-draw-hint" style="display:none">
      <b style="color:var(--yellow)">Left-click</b> = add waypoint (yellow) &nbsp;&nbsp;
      <b style="color:#f85149">Right-click</b> = add test point (red circle &mdash; robot stops &amp; measures here)
    </span>
  </p>
  <div id="fp-wrap">
    <div class="fp-ph" id="fp-ph">No floor plan loaded</div>
    <canvas id="fp-canvas" style="display:none"></canvas>
  </div>
  <div id="measure-bar" style="display:none;margin-top:10px;">
    <div class="row">
      <span style="font-size:.85rem;color:var(--yellow)" id="pending-lbl">Point placed</span>
      <button class="bg" onclick="measurePoint()" id="btn-measure">Measure at this point</button>
      <button class="bd" onclick="cancelPoint()">Cancel</button>
    </div>
    <div id="measure-status" style="margin-top:8px;font-size:.82rem;color:var(--dim)"></div>
  </div>
</div>

<!-- PATH SURVEY SECTION -->
<div class="ctrl" style="margin-top:4px">
  <h2>&#128663; Path Survey</h2>
  <p style="font-size:.82rem;color:var(--dim);margin-bottom:12px">
    Draw a route on the floor plan above, then run the robot along it automatically.
    Enter the real-world dimensions so distances convert correctly to drive times.
  </p>
  <div class="row" style="margin-bottom:12px">
    <div><label>Floor plan width (m)</label>
      <input type="number" id="fp-scale-w" value="10" min="0.5" max="500" step="0.5" style="width:100px"></div>
    <div><label>Floor plan height (m)</label>
      <input type="number" id="fp-scale-h" value="8"  min="0.5" max="500" step="0.5" style="width:100px"></div>
    <div><label>Robot speed (m/s)</label>
      <input type="number" id="path-speed" value="0.15" min="0.02" max="0.8" step="0.01" style="width:90px"></div>
    <div><label>Turn rate (&#176;/s)</label>
      <input type="number" id="path-degps" value="90" min="10" max="360" step="5" style="width:90px"></div>
  </div>
  <div style="margin-bottom:10px;display:flex;align-items:center;gap:8px;flex-wrap:wrap">
    <label style="font-size:.82rem">Robot faces when placed:</label>
    <button id="hd-e" class="bb" onclick="setHeading(0)"   title="Facing right on map">&#8594; East</button>
    <button id="hd-s" class="bd" onclick="setHeading(90)"  title="Facing down on map">&#8595; South</button>
    <button id="hd-w" class="bd" onclick="setHeading(180)" title="Facing left on map">&#8592; West</button>
    <button id="hd-n" class="bd" onclick="setHeading(270)" title="Facing up on map">&#8593; North</button>
    <span id="hd-label" style="font-size:.78rem;color:var(--dim)">0° (East)</span>
  </div>
  <div id="path-summary" style="font-size:.82rem;color:var(--cyan);margin-bottom:10px">
    No path drawn yet.
  </div>
  <div class="row">
    <button class="bg" onclick="runPathSurvey()" id="btn-run-path">&#9654; Run Path Survey</button>
    <button class="br" onclick="stopPathSurvey()">&#9632; Stop</button>
  </div>
  <div id="path-run-status" style="margin-top:10px;font-size:.85rem;color:var(--dim)"></div>
</div>
<div id="pts-sec" style="display:none">
  <div class="sec">Collected Survey Points</div>
  <div class="card" style="overflow-x:auto"><table>
    <thead><tr><th>#</th><th>RSSI</th><th>SSID / BSSID</th>
      <th>TCP&#8595; Mbps</th><th>TCP&#8593; Mbps</th><th>UDP&#8595; Mbps</th>
      <th>Jitter ms</th><th>Loss %</th><th></th></tr></thead>
    <tbody id="pts-tbody"></tbody>
  </table></div>
</div>
</div>

<!-- HEATMAP TAB -->
<div id="tab-heatmap" class="tab-pane">
<div class="ctrl">
  <h2>Generate Heatmap</h2>
  <div class="row">
    <div><label>Select Metric</label>
      <select id="hm-metric">
        <option value="rssi_dbm">Signal Strength (dBm)</option>
        <option value="tcp_dl_mbps">TCP Download (Mbps)</option>
        <option value="tcp_ul_mbps">TCP Upload (Mbps)</option>
        <option value="udp_dl_mbps">UDP Download (Mbps)</option>
        <option value="udp_ul_mbps">UDP Upload (Mbps)</option>
        <option value="jitter_ms">Jitter (ms)</option>
        <option value="lost_percent">Lost Packets (%)</option>
        <option value="tx_mbps">WiFi TX Speed (Mbps)</option>
        <option value="nr_rsrp">5G NR RSRP (dBm)</option>
        <option value="lte_rsrp">LTE RSRP (dBm)</option>
      </select></div>
    <div><label>Smoothing radius: <span id="radius-val">30</span></label>
      <input type="range" id="hm-radius" min="5" max="100" value="30"
             oninput="document.getElementById('radius-val').textContent=this.value"
             style="width:160px;accent-color:var(--blue);display:block;margin-top:6px"></div>
    <button class="bb" onclick="genHeatmap()">Generate Heatmap</button>
  </div>
  <div id="hm-status" style="margin-top:8px;font-size:.82rem;color:var(--dim)"></div>
</div>
<div id="hm-img-wrap" style="display:none"><img id="hm-img" src="" alt="heatmap"></div>

<div class="ctrl" style="margin-top:16px">
  <h2>Generate PDF Report</h2>
  <p style="font-size:.85rem;color:var(--dim);margin-bottom:12px">
    Includes floor plan, selected heatmaps, signal summary and survey data table.
  </p>
  <div class="row">
    <div>
      <label style="margin-bottom:6px;display:block">Include heatmaps</label>
      <div class="chk-row">
        <label><input type="checkbox" id="rpt-rssi"  checked> Signal Strength</label>
        <label><input type="checkbox" id="rpt-tcpdl" checked> TCP Download</label>
        <label><input type="checkbox" id="rpt-tcpul" checked> TCP Upload</label>
        <label><input type="checkbox" id="rpt-udpdl" checked> UDP Download</label>
        <label><input type="checkbox" id="rpt-jitter"> Jitter</label>
      </div>
    </div>
    <button class="bp" onclick="genReport()" style="margin-left:auto">Generate PDF Report</button>
  </div>
  <div id="rpt-status" style="margin-top:10px;font-size:.85rem;color:var(--dim)"></div>
</div>
</div>

<!-- ROBOT TAB -->
<div id="tab-robot" class="tab-pane">

<div class="ctrl">
  <h2>&#129302; Robot Control Mode</h2>
  <div class="radio-row">
    <label><input type="radio" name="robot-mode" value="dashboard" checked onchange="setRobotMode(this.value)">&#128377; Dashboard D-pad</label>
    <label><input type="radio" name="robot-mode" value="keyboard"  onchange="setRobotMode(this.value)">&#9000; Keyboard SSH</label>
    <label><input type="radio" name="robot-mode" value="bluetooth" onchange="setRobotMode(this.value)">&#128268; Bluetooth</label>
    <label><input type="radio" name="robot-mode" value="auto_grid" onchange="setRobotMode(this.value)">&#127922; Auto Grid Survey</label>
  </div>
</div>

<!-- Dashboard D-pad panel -->
<div id="robot-panel-dashboard" class="ctrl">
  <h2>&#128377; D-pad Control</h2>
  <p style="font-size:.82rem;color:var(--dim)">Hold a button to move. Robot stops on release.</p>
  <div class="speed-row" style="margin-top:10px">
    <label style="margin:0">Speed</label>
    <input type="range" id="robot-speed" min="0.2" max="1.0" value="0.6" step="0.05"
           style="width:140px;accent-color:var(--blue)"
           oninput="document.getElementById('robot-speed-lbl').textContent=parseFloat(this.value).toFixed(2)">
    <span id="robot-speed-lbl" style="color:var(--cyan);font-size:.85rem;min-width:28px">0.60</span>
  </div>
  <div class="dpad">
    <div></div>
    <button onmousedown="startCmd('fwd')"  onmouseup="releaseCmd()" ontouchstart="startCmd('fwd')"  ontouchend="releaseCmd()" title="Forward">&#8593;</button>
    <div></div>
    <button onmousedown="startCmd('left')" onmouseup="releaseCmd()" ontouchstart="startCmd('left')" ontouchend="releaseCmd()" title="Strafe Left">&#8592;</button>
    <button class="dcenter" onmousedown="sendCmd('stop')" ontouchstart="sendCmd('stop')" title="Stop">&#9632;</button>
    <button onmousedown="startCmd('right')" onmouseup="releaseCmd()" ontouchstart="startCmd('right')" ontouchend="releaseCmd()" title="Strafe Right">&#8594;</button>
    <button onmousedown="startCmd('rotl')" onmouseup="releaseCmd()" ontouchstart="startCmd('rotl')" ontouchend="releaseCmd()" title="Rotate CCW">&#8635;</button>
    <button onmousedown="startCmd('back')" onmouseup="releaseCmd()" ontouchstart="startCmd('back')" ontouchend="releaseCmd()" title="Backward">&#8595;</button>
    <button onmousedown="startCmd('rotr')" onmouseup="releaseCmd()" ontouchstart="startCmd('rotr')" ontouchend="releaseCmd()" title="Rotate CW">&#8634;</button>
  </div>
  <div id="robot-cmd-status" style="text-align:center;font-size:.82rem;color:var(--dim);margin-top:2px">Idle</div>
  <div id="robot-motor-err" style="color:var(--red);font-size:.82rem;margin-top:8px;display:none"></div>
</div>

<!-- Camera & Head Tilt panel -->
<div class="ctrl" style="margin-top:4px">
  <h2>&#127909; Camera &amp; Head Tilt</h2>
  <div style="display:flex;gap:16px;align-items:flex-start;flex-wrap:wrap">
    <div style="flex:1;min-width:240px">
      <img id="cam-feed" src="/video_feed"
           style="width:100%;border-radius:6px;background:#111;border:1px solid var(--border)"
           onerror="this.style.opacity='0.3'"
           alt="Camera feed">
    </div>
    <div style="display:flex;flex-direction:column;gap:8px;align-items:center;padding-top:8px">
      <button class="bd" onclick="headCmd('up')"     style="width:72px;padding:10px 0;font-size:1.2rem" title="Tilt Up">&#8593;</button>
      <button class="bd" onclick="headCmd('centre')" style="width:72px;padding:6px 0;font-size:.8rem"   title="Centre">&#9675; Ctr</button>
      <button class="bd" onclick="headCmd('down')"   style="width:72px;padding:10px 0;font-size:1.2rem" title="Tilt Down">&#8595;</button>
      <span id="head-angle-lbl" style="font-size:.78rem;color:var(--dim)">90°</span>
    </div>
  </div>
  <div id="head-err" style="color:var(--red);font-size:.8rem;margin-top:6px;display:none"></div>
</div>

<!-- Keyboard SSH panel -->
<div id="robot-panel-keyboard" class="ctrl" style="display:none">
  <h2>&#9000; Keyboard Control via SSH</h2>
  <div class="info-box">
    SSH into the Pi, then run:<br>
    <code>cd ~/Robomap/scripts</code><br>
    <code>sudo ~/.venv/bin/python3 bt_controller.py</code><br><br>
    Use <strong>W A S D</strong> or arrow keys to drive &mdash; <strong>Q</strong> to quit.
  </div>
</div>

<!-- Bluetooth panel -->
<div id="robot-panel-bluetooth" class="ctrl" style="display:none">
  <h2>&#128268; Bluetooth (BlueDot)</h2>
  <div class="info-box">
    On the Pi, run:<br>
    <code>sudo ~/.venv/bin/python3 ~/Robomap/scripts/bluedot_ctrl.py</code><br><br>
    Open <strong>BlueDot</strong> on your Android and connect to the Pi's Bluetooth.<br>
    Touch the blue dot: top = forward, bottom = back, sides = turn.
  </div>
</div>

<!-- Auto Grid Survey panel -->
<div id="robot-panel-auto_grid" class="ctrl" style="display:none">
  <h2>&#127922; Autonomous Grid Survey</h2>
  <p style="font-size:.82rem;color:var(--dim);margin-bottom:12px">
    The robot drives a snake-pattern grid and takes a measurement at each intersection.
    Upload the floor plan and set the iPerf3 server in the Survey tab first.
  </p>
  <div class="row">
    <div><label>Columns</label><input type="number" id="grid-cols" value="3" min="1" max="10" style="width:80px"></div>
    <div><label>Rows</label><input type="number" id="grid-rows" value="3" min="1" max="10" style="width:80px"></div>
    <div><label>Step time (s)</label><input type="number" id="grid-step" value="0.8" min="0.2" max="5" step="0.1" style="width:90px"></div>
    <div><label>iPerf3 server IP</label><input type="text" id="grid-srv-ip" placeholder="192.168.1.x" style="width:160px"></div>
  </div>
  <div class="row" style="margin-top:12px">
    <button class="bg" onclick="startGrid()">&#9654; Start Grid Survey</button>
    <button class="br" onclick="stopGrid()">&#9632; Stop</button>
  </div>
  <div id="grid-status" style="margin-top:10px;font-size:.85rem;color:var(--dim)"></div>
</div>

<!-- Sensor Position Tracking -->
<div class="ctrl" style="margin-top:4px">
  <h2>&#128204; Sensor Position Tracking</h2>
  <div class="row" style="margin-bottom:10px">
    <label style="display:flex;align-items:center;gap:8px;cursor:pointer;color:var(--text)">
      <input type="checkbox" id="auto-pos-chk" onchange="setAutoPos(this.checked)">
      Auto-place survey markers using robot position (requires sensor_ctrl.py)
    </label>
  </div>
  <div style="font-size:.82rem;color:var(--dim);margin-bottom:10px">
    When enabled, clicking &ldquo;Measure at this point&rdquo; in the Survey tab places the marker
    at the robot&rsquo;s current estimated X/Y position from the onboard sensors.
  </div>
  <div id="pos-display" style="font-size:.85rem;color:var(--cyan);margin-bottom:6px">
    Position &mdash; X: <strong id="pos-x">0.00</strong> m &nbsp;
    Y: <strong id="pos-y">0.00</strong> m &nbsp;
    Heading: <strong id="pos-hdg">0.0</strong>&deg;
  </div>
  <div style="font-size:.78rem;color:var(--dim)">
    Run sensor daemon on Pi: <code style="color:var(--cyan)">sudo ~/.venv/bin/python3 ~/Robomap/scripts/sensor_ctrl.py</code>
  </div>
</div>

</div><!-- end tab-robot -->

<script>
function showTab(name,btn){
  document.querySelectorAll('.tab-pane').forEach(p=>p.classList.remove('active'));
  document.querySelectorAll('.tab-btn').forEach(b=>b.classList.remove('active'));
  document.getElementById('tab-'+name).classList.add('active');
  btn.classList.add('active');
}
function rc(v){if(v==null)return 'dim';if(v>=-60)return 'green';if(v>=-70)return 'yellow';return 'red';}
function rq(v){if(v==null)return 'No data';if(v>=-50)return 'Excellent';if(v>=-60)return 'Good';if(v>=-70)return 'Fair';if(v>=-80)return 'Poor';return 'Weak';}
function rp(v){return v==null?0:Math.max(0,Math.min(100,((v+100)/60*100)));}
function rb(v){if(v==null)return '#6e7681';if(v>=-60)return '#3fb950';if(v>=-70)return '#e3b341';return '#f85149';}
function f(v,u){return v!=null?v+u:'--';}
async function fetchState(){
  try{const r=await fetch('/api/state');const d=await r.json();updateLive(d);}catch(e){}
}
function updateLive(d){
  const run=d.running;const n=d.sample_count;const avgs=d.averages||{};
  const wifi=(d.latest||{}).wifi||{};const cell=(d.latest||{}).cell||{};
  document.getElementById('status-dot').className='dot '+(run?'run':'stop');
  document.getElementById('status-txt').textContent=run?'Collecting... '+n+' samples -- '+Math.round(d.elapsed)+'s elapsed'
    :n>0?'Done -- '+n+' samples over '+Math.round(d.elapsed)+'s'
    :(d.adb_connected?'ADB connected -- press Start':'No ADB device found');
  const ps=document.getElementById('prog-sec');
  if(run&&d.duration){ps.style.display='block';
    const pct=Math.min(100,Math.round(d.elapsed/d.duration*100));
    document.getElementById('prog-fill').style.width=pct+'%';
    document.getElementById('prog-lbl').textContent=Math.round(d.elapsed)+'s / '+d.duration+'s';
    document.getElementById('prog-pct').textContent=pct+'%';
  }else if(!run)ps.style.display='none';
  document.getElementById('btn-start').style.display=run?'none':'';
  document.getElementById('btn-cont').style.display=run?'none':'';
  document.getElementById('btn-stop').style.display=run?'':'none';
  const rssi=wifi.rssi_dbm;
  const re=document.getElementById('rssi-val');re.textContent=rssi!=null?rssi+' dBm':'--';re.className='metric '+rc(rssi);
  document.getElementById('rssi-bar').style.cssText='width:'+rp(rssi)+'%;background:'+rb(rssi);
  document.getElementById('rssi-q').textContent=rq(rssi);
  const te=document.getElementById('tx-val');te.textContent=wifi.tx_mbps!=null?wifi.tx_mbps+' Mbps':'--';te.className='metric '+(wifi.tx_mbps?'green':'dim');
  document.getElementById('rx-val').textContent='RX: '+f(wifi.rx_mbps,' Mbps');
  document.getElementById('ssid-val').textContent=wifi.ssid||'--';
  document.getElementById('bssid-val').textContent='BSSID: '+(wifi.bssid||'--');
  document.getElementById('band-val').textContent=[wifi.band,wifi.wifi_std].filter(Boolean).join(' / ')||'--';
  const ce=document.getElementById('cell-val');
  if(cell.nr_rsrp!=null){ce.textContent=cell.nr_rsrp+' dBm';ce.className='metric green';document.getElementById('cell-sinr').textContent='SINR: '+f(cell.nr_sinr,' dB');document.getElementById('cell-type').textContent='5G NR';}
  else if(cell.lte_rsrp!=null){ce.textContent=cell.lte_rsrp+' dBm';ce.className='metric yellow';document.getElementById('cell-sinr').textContent='SNR: '+f(cell.lte_snr,' dB');document.getElementById('cell-type').textContent='LTE';}
  else{ce.textContent='--';ce.className='metric dim';document.getElementById('cell-sinr').textContent='--';document.getElementById('cell-type').textContent='No cellular';}
  if(n>=2){document.getElementById('avg-sec').style.display='';
    const ar=document.getElementById('avg-rssi');ar.textContent=avgs.rssi_dbm!=null?avgs.rssi_dbm+' dBm':'--';ar.className='metric '+rc(avgs.rssi_dbm);
    document.getElementById('avg-rssi-q').textContent=rq(avgs.rssi_dbm);
    const at=document.getElementById('avg-tx');at.textContent=avgs.tx_mbps!=null?avgs.tx_mbps+' Mbps':'--';at.className='metric '+(avgs.tx_mbps?'green':'dim');
    document.getElementById('avg-rx').textContent='RX: '+f(avgs.rx_mbps,' Mbps');
    const ac=document.getElementById('avg-cell');
    if(avgs.nr_rsrp!=null){ac.textContent=avgs.nr_rsrp+' dBm';ac.className='metric green';document.getElementById('avg-cell-l').textContent='5G RSRP';}
    else if(avgs.lte_rsrp!=null){ac.textContent=avgs.lte_rsrp+' dBm';ac.className='metric yellow';document.getElementById('avg-cell-l').textContent='LTE RSRP';}
    else{ac.textContent='--';ac.className='metric dim';document.getElementById('avg-cell-l').textContent='No cellular';}
    document.getElementById('avg-n').textContent=n;
    document.getElementById('avg-roam').textContent='Roaming events: '+d.roam_count;
  }
  if(d.roam_count>0){document.getElementById('roam-sec').style.display='';
    const tb=document.getElementById('roam-tbody');tb.innerHTML='';
    (d.roam_events||[]).forEach(ev=>{
      const tr=document.createElement('tr');
      tr.innerHTML='<td style="color:var(--dim)">'+(ev.timestamp||'')+'</td><td>'+(ev.from_bssid||'')+'</td><td style="color:var(--cyan)">'+(ev.to_bssid||'')+'</td><td style="color:var(--yellow)">'+(ev.rssi_at_roam!=null?ev.rssi_at_roam+' dBm':'--')+'</td><td>'+(ev.roam_latency_ms!=null?ev.roam_latency_ms+' ms':'--')+'</td>';
      tb.appendChild(tr);
    });
  }
}
async function startCol(){const dur=parseInt(document.getElementById('duration').value)||30;const ivl=parseFloat(document.getElementById('interval').value)||5;await fetch('/api/start',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({duration:dur,interval:ivl})});}
async function startCont(){const ivl=parseFloat(document.getElementById('interval').value)||5;await fetch('/api/start',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({duration:0,interval:ivl})});}
async function stopCol(){await fetch('/api/stop',{method:'POST'});}
setInterval(fetchState,3000);fetchState();

// DUT mode
async function setDut(){
  const mode=document.querySelector('input[name="dut-mode"]:checked').value;
  const iface=document.getElementById('usb-iface').value||'wlan1';
  document.getElementById('iface-wrap').style.display=mode==='usb_wifi'?'':'none';
  document.getElementById('phone-note').style.display=mode==='phone'?'':'none';
  document.getElementById('usb-note').style.display=mode==='usb_wifi'?'':'none';
  // Update usb-note interface name dynamically
  document.getElementById('usb-note').innerHTML=
    `WiFi metrics read from <code style="color:var(--cyan)">iw dev ${iface} link</code>. `+
    `iPerf3 runs locally on the Pi bound to the USB interface. `+
    `Make sure the USB adapter is connected to your test WiFi network.`;
  const ds=document.getElementById('dut-status');
  ds.textContent='Applying...';
  try{
    const r=await fetch('/api/set_dut',{method:'POST',
      headers:{'Content-Type':'application/json'},
      body:JSON.stringify({mode,usb_interface:iface})});
    const d=await r.json();
    if(mode==='usb_wifi'){
      const w=d.status?.wifi_check||{};
      if(w.error) ds.innerHTML=`<span style="color:var(--red)">⚠ ${w.error}</span>`;
      else ds.innerHTML=`<span style="color:var(--green)">✓ ${iface}: ${w.ssid||'?'} ${w.rssi_dbm!=null?w.rssi_dbm+' dBm':''}</span>`;
    } else {
      const ok=d.status?.adb_connected;
      ds.innerHTML=ok?`<span style="color:var(--green)">✓ Phone ADB connected</span>`
                     :`<span style="color:var(--yellow)">⚠ No ADB device found</span>`;
    }
  }catch(e){ds.textContent='Error: '+e;}
}
// initialise DUT status on page load
window.addEventListener('DOMContentLoaded',()=>setDut());

// Floor plan
const canvas=document.getElementById('fp-canvas');
const ctx=canvas.getContext('2d');
let fpImg=null,pendX=null,pendY=null,survPts=[];
let pathMode=false, pathWaypoints=[];  // [{px_pct,py_pct,is_test_point}]
let pathPollTimer=null;

async function uploadFloorplan(inp){
  const file=inp.files[0];if(!file)return;
  const fd=new FormData();fd.append('file',file);
  const r=await fetch('/api/upload_floorplan',{method:'POST',body:fd});
  const d=await r.json();if(d.error){alert(d.error);return;}
  document.getElementById('fp-ph').style.display='none';canvas.style.display='block';
  fpImg=new Image();fpImg.onload=()=>{canvas.width=fpImg.width;canvas.height=fpImg.height;redraw();};
  fpImg.src='data:image/png;base64,'+d.b64;
}

// ── Path mode toggle ──────────────────────────────────────────────────────────
function togglePathMode(){
  pathMode=!pathMode;
  const btn=document.getElementById('btn-path-mode');
  btn.classList.toggle('active',pathMode);
  btn.textContent=pathMode?'✏ Path Mode ON':'✏ Draw Path';
  canvas.classList.toggle('path-mode',pathMode);
  document.getElementById('path-click-hint').style.display=pathMode?'none':'';
  document.getElementById('path-draw-hint').style.display=pathMode?'':'none';
  document.getElementById('path-mode-hint').textContent=pathMode
    ?'Path mode active — left-click waypoint, right-click test point'
    :'Normal mode — click map to place a manual survey point';
  // Hide measure bar when switching to path mode
  if(pathMode){pendX=null;pendY=null;document.getElementById('measure-bar').style.display='none';}
  redraw();
}

function _canvasCoords(e){
  const rect=canvas.getBoundingClientRect();
  return {
    px: ((e.clientX-rect.left)*(canvas.width /rect.width )/canvas.width )*100,
    py: ((e.clientY-rect.top )*(canvas.height/rect.height)/canvas.height)*100,
  };
}

// Left-click handler
canvas.addEventListener('click',function(e){
  if(!fpImg)return;
  const {px,py}=_canvasCoords(e);
  if(pathMode){
    pathWaypoints.push({px_pct:round2(px),py_pct:round2(py),is_test_point:false});
    _savePath(); redraw(); updatePathSummary(); return;
  }
  pendX=px; pendY=py;
  document.getElementById('measure-bar').style.display='block';
  document.getElementById('pending-lbl').textContent='Point at ('+px.toFixed(1)+'%, '+py.toFixed(1)+'%)';
  document.getElementById('measure-status').textContent='';
  redraw();
});

// Right-click handler — add test point in path mode
canvas.addEventListener('contextmenu',function(e){
  if(!fpImg||!pathMode)return;
  e.preventDefault();
  const {px,py}=_canvasCoords(e);
  pathWaypoints.push({px_pct:round2(px),py_pct:round2(py),is_test_point:true});
  _savePath(); redraw(); updatePathSummary();
});

function round2(v){return Math.round(v*100)/100;}

function cancelPoint(){pendX=null;pendY=null;document.getElementById('measure-bar').style.display='none';redraw();}

function undoWaypoint(){
  if(!pathWaypoints.length)return;
  pathWaypoints.pop();
  _savePath(); redraw(); updatePathSummary();
}

function clearPath(){
  if(!pathWaypoints.length)return;
  if(!confirm('Clear the drawn path?'))return;
  pathWaypoints=[];
  _savePath(); redraw(); updatePathSummary();
}

async function _savePath(){
  try{await fetch('/api/survey/path',{method:'POST',
    headers:{'Content-Type':'application/json'},
    body:JSON.stringify({
      path:       pathWaypoints,
      fp_scale_w: parseFloat(document.getElementById('fp-scale-w').value)||10,
      fp_scale_h: parseFloat(document.getElementById('fp-scale-h').value)||8,
    })});}catch(e){}
}

function updatePathSummary(){
  const tp=pathWaypoints.filter(w=>w.is_test_point).length;
  const wp=pathWaypoints.length;
  const el=document.getElementById('path-summary');
  if(!wp){el.textContent='No path drawn yet.';el.style.color='var(--dim)';return;}
  el.style.color='var(--cyan)';
  el.textContent=wp+' waypoint'+(wp!==1?'s':'')+' — '+tp+' test point'+(tp!==1?'s':'')+' (red circles)';
}

// ── Canvas redraw ─────────────────────────────────────────────────────────────
function redraw(){
  if(!fpImg)return;
  ctx.clearRect(0,0,canvas.width,canvas.height);
  ctx.drawImage(fpImg,0,0);

  // ── Draw path: yellow polyline + dots ────────────────────────────────────
  if(pathWaypoints.length>1){
    ctx.beginPath();
    ctx.moveTo(pathWaypoints[0].px_pct/100*canvas.width,
               pathWaypoints[0].py_pct/100*canvas.height);
    pathWaypoints.forEach(w=>{
      ctx.lineTo(w.px_pct/100*canvas.width, w.py_pct/100*canvas.height);
    });
    ctx.strokeStyle='rgba(255,210,0,0.85)';ctx.lineWidth=3;
    ctx.setLineDash([8,4]);ctx.stroke();ctx.setLineDash([]);
  }

  // Draw direction arrows on each segment
  for(let i=0;i<pathWaypoints.length-1;i++){
    const ax=pathWaypoints[i  ].px_pct/100*canvas.width;
    const ay=pathWaypoints[i  ].py_pct/100*canvas.height;
    const bx=pathWaypoints[i+1].px_pct/100*canvas.width;
    const by=pathWaypoints[i+1].py_pct/100*canvas.height;
    const mx=(ax+bx)/2, my=(ay+by)/2;
    const ang=Math.atan2(by-ay,bx-ax);
    const as=8;
    ctx.save();ctx.translate(mx,my);ctx.rotate(ang);
    ctx.beginPath();ctx.moveTo(as,0);ctx.lineTo(-as,-as*0.6);ctx.lineTo(-as,as*0.6);ctx.closePath();
    ctx.fillStyle='rgba(255,210,0,0.9)';ctx.fill();
    ctx.restore();
  }

  // Draw waypoints and test points
  let testNum=0;
  pathWaypoints.forEach((w,i)=>{
    const cx=w.px_pct/100*canvas.width, cy=w.py_pct/100*canvas.height;
    if(w.is_test_point){
      testNum++;
      // Red filled circle with number
      ctx.beginPath();ctx.arc(cx,cy,12,0,Math.PI*2);
      ctx.fillStyle='rgba(248,81,73,0.9)';ctx.fill();
      ctx.strokeStyle='white';ctx.lineWidth=2;ctx.stroke();
      ctx.fillStyle='white';ctx.font='bold 11px sans-serif';ctx.textAlign='center';
      ctx.fillText(testNum,cx,cy+4);
    } else {
      // Yellow dot waypoint
      ctx.beginPath();ctx.arc(cx,cy,6,0,Math.PI*2);
      ctx.fillStyle='rgba(255,210,0,0.9)';ctx.fill();
      ctx.strokeStyle='rgba(0,0,0,0.5)';ctx.lineWidth=1.5;ctx.stroke();
    }
  });

  // ── Existing survey points (green) ────────────────────────────────────────
  survPts.forEach((p,i)=>{
    const cx=p.px_pct/100*canvas.width,cy=p.py_pct/100*canvas.height;
    ctx.beginPath();ctx.arc(cx,cy,10,0,Math.PI*2);ctx.fillStyle='rgba(63,185,80,0.85)';ctx.fill();
    ctx.strokeStyle='white';ctx.lineWidth=2;ctx.stroke();
    ctx.fillStyle='white';ctx.font='bold 11px sans-serif';ctx.textAlign='center';ctx.fillText(i+1,cx,cy+4);
  });

  // Pending point (yellow crosshair)
  if(pendX!=null){
    const cx=pendX/100*canvas.width,cy=pendY/100*canvas.height;
    ctx.beginPath();ctx.arc(cx,cy,10,0,Math.PI*2);ctx.fillStyle='rgba(227,179,65,0.85)';ctx.fill();
    ctx.strokeStyle='white';ctx.lineWidth=2;ctx.stroke();
    ctx.fillStyle='white';ctx.font='bold 14px sans-serif';ctx.textAlign='center';ctx.fillText('+',cx,cy+5);
  }
}
async function measurePoint(){
  if(pendX==null)return;
  const btn=document.getElementById('btn-measure');btn.disabled=true;btn.textContent='Measuring...';
  document.getElementById('measure-status').textContent='Running WiFi + iPerf3 -- please wait...';
  const payload={px_pct:pendX,py_pct:pendY,
    server_ip:document.getElementById('srv-ip').value,
    iperf_dur:parseInt(document.getElementById('ip-dur').value)||5,
    udp_bw:document.getElementById('udp-bw').value||'50M',
    run_tcpdl:document.getElementById('chk-tcpdl').checked,
    run_tcpul:document.getElementById('chk-tcpul').checked,
    run_udpdl:document.getElementById('chk-udpdl').checked,
    run_udpul:document.getElementById('chk-udpul').checked,
    run_wifi:document.getElementById('chk-wifi').checked};
  try{
    const r=await fetch('/api/measure_point',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(payload)});
    const d=await r.json();
    if(d.error){document.getElementById('measure-status').textContent='Error: '+d.error;}
    else{survPts=d.points;pendX=null;pendY=null;document.getElementById('measure-bar').style.display='none';
      redraw();renderPts();document.getElementById('pts-sec').style.display='';}
  }catch(e){document.getElementById('measure-status').textContent='Failed: '+e;}
  btn.disabled=false;btn.textContent='Measure at this point';
}
async function clearPoints(){
  if(!confirm('Clear all survey points?'))return;
  await fetch('/api/clear_survey',{method:'POST'});
  survPts=[];pendX=null;pendY=null;redraw();renderPts();
  document.getElementById('pts-sec').style.display='none';
}
function renderPts(){
  const tb=document.getElementById('pts-tbody');tb.innerHTML='';
  survPts.forEach((p,i)=>{
    const tr=document.createElement('tr');
    tr.innerHTML='<td>'+(i+1)+'</td>'
      +'<td>'+(p.rssi_dbm!=null?p.rssi_dbm+' dBm':'--')+'</td>'
      +'<td><span style="color:var(--cyan)">'+(p.ssid||'--')+'</span><br><span style="color:var(--dim);font-size:.75rem">'+(p.bssid||'--')+'</span></td>'
      +'<td>'+(p.tcp_dl_mbps!=null?p.tcp_dl_mbps:'--')+'</td>'
      +'<td>'+(p.tcp_ul_mbps!=null?p.tcp_ul_mbps:'--')+'</td>'
      +'<td>'+(p.udp_dl_mbps!=null?p.udp_dl_mbps:'--')+'</td>'
      +'<td>'+(p.jitter_ms!=null?p.jitter_ms:'--')+'</td>'
      +'<td>'+(p.lost_percent!=null?p.lost_percent:'--')+'</td>'
      +'<td><button onclick="deletePoint('+i+')" style="padding:3px 10px;font-size:.75rem;background:var(--red);color:#fff;border:none;border-radius:4px;cursor:pointer">Del</button></td>';
    tb.appendChild(tr);
  });
}
async function deletePoint(i){
  if(!confirm('Delete point '+(i+1)+'? This cannot be undone.'))return;
  const r=await fetch('/api/delete_point',{method:'POST',
    headers:{'Content-Type':'application/json'},body:JSON.stringify({index:i})});
  const d=await r.json();
  survPts=d.points||[];
  redraw();renderPts();
  if(!survPts.length)document.getElementById('pts-sec').style.display='none';
}
// ── Room profile helpers ──────────────────────────────────────────────────────
let activeFloor=1;

function selectFloor(n){
  activeFloor=n;
  document.getElementById('fl-label').textContent='Floor '+n+' active';
  document.getElementById('fl-btn-1').className=n===1?'bb':'bd';
  document.getElementById('fl-btn-2').className=n===2?'bb':'bd';
  refreshRooms();
}

async function refreshRooms(){
  try{
    const r=await fetch('/api/rooms');
    const d=await r.json();
    const sel=document.getElementById('room-select');
    const cur=sel.value;
    sel.innerHTML='<option value="">— select room —</option>';
    // Group by floor prefix "Floor N - name"
    const prefix='Floor '+activeFloor+' - ';
    const floorRooms=(d.rooms||[]).filter(n=>n.startsWith(prefix));
    const otherRooms=(d.rooms||[]).filter(n=>!n.startsWith('Floor '));
    if(floorRooms.length){
      const grp=document.createElement('optgroup');
      grp.label='Floor '+activeFloor;
      floorRooms.forEach(n=>{
        const o=document.createElement('option');
        o.value=n;
        o.textContent=n.slice(prefix.length);  // display without prefix
        grp.appendChild(o);
      });
      sel.appendChild(grp);
    }
    if(otherRooms.length){
      const grp=document.createElement('optgroup');
      grp.label='Other';
      otherRooms.forEach(n=>{
        const o=document.createElement('option');
        o.value=o.textContent=n;
        grp.appendChild(o);
      });
      sel.appendChild(grp);
    }
    if(cur) sel.value=cur;
  }catch(e){}
}

async function saveRoom(){
  const name=(document.getElementById('room-name').value||'').trim();
  const msg=document.getElementById('room-msg');
  if(!name){msg.textContent='Enter a room name first.';return;}
  msg.textContent='Saving…';
  const fullName='Floor '+activeFloor+' - '+name;
  try{
    const r=await fetch('/api/rooms/save',{method:'POST',
      headers:{'Content-Type':'application/json'},
      body:JSON.stringify({name:fullName})});
    const d=await r.json();
    if(d.error){msg.textContent='Error: '+d.error;}
    else{
      msg.textContent='✓ Saved as "'+fullName+'"';
      document.getElementById('room-name').value='';
      await refreshRooms();
      document.getElementById('room-select').value=fullName;
    }
  }catch(e){msg.textContent='Save failed.';}
}

async function loadRoom(){
  const name=document.getElementById('room-select').value;
  const msg=document.getElementById('room-msg');
  if(!name){msg.textContent='Select a room first.';return;}
  msg.textContent='Loading…';
  try{
    const r=await fetch('/api/rooms/load',{method:'POST',
      headers:{'Content-Type':'application/json'},
      body:JSON.stringify({name})});
    const d=await r.json();
    if(d.error){msg.textContent='Error: '+d.error;return;}
    // Restore floor plan
    if(d.floorplan_b64){
      document.getElementById('fp-ph').style.display='none';
      canvas.style.display='block';
      fpImg=new Image();
      fpImg.onload=()=>{canvas.width=fpImg.width;canvas.height=fpImg.height;redraw();renderPts();};
      fpImg.src='data:image/png;base64,'+d.floorplan_b64;
    }
    // Restore path + scale
    pathWaypoints=d.path||[];
    if(d.fp_scale_w) document.getElementById('fp-scale-w').value=d.fp_scale_w;
    if(d.fp_scale_h) document.getElementById('fp-scale-h').value=d.fp_scale_h;
    updatePathSummary();
    msg.textContent='✓ Loaded "'+name+'"';
  }catch(e){msg.textContent='Load failed.';}
}

async function loadSurveyState(){
  try{const r=await fetch('/api/survey_state');const d=await r.json();
    survPts=d.points||[];
    pathWaypoints=d.path||[];
    // Restore saved scale values into UI inputs
    if(d.fp_scale_w) document.getElementById('fp-scale-w').value=d.fp_scale_w;
    if(d.fp_scale_h) document.getElementById('fp-scale-h').value=d.fp_scale_h;
    updatePathSummary();
    if(d.floorplan_b64){document.getElementById('fp-ph').style.display='none';canvas.style.display='block';
      fpImg=new Image();fpImg.onload=()=>{canvas.width=fpImg.width;canvas.height=fpImg.height;redraw();renderPts();if(survPts.length)document.getElementById('pts-sec').style.display='';};
      fpImg.src='data:image/png;base64,'+d.floorplan_b64;}
    else{redraw();}
  }catch(e){}
}
loadSurveyState();
refreshRooms();

// Heatmap & Report
async function genHeatmap(){
  const metric=document.getElementById('hm-metric').value;
  const radius=parseInt(document.getElementById('hm-radius').value);
  document.getElementById('hm-status').textContent='Generating heatmap...';
  document.getElementById('hm-img-wrap').style.display='none';
  const r=await fetch('/api/generate_heatmap',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({metric,radius})});
  const d=await r.json();
  if(d.error){document.getElementById('hm-status').textContent='Error: '+d.error;return;}
  document.getElementById('hm-status').textContent='';
  document.getElementById('hm-img').src='data:image/png;base64,'+d.b64;
  document.getElementById('hm-img-wrap').style.display='block';
}
// ── Heading selector ─────────────────────────────────────────────────────────
let robotInitHeading = 0;
const hdLabels = {0:'0° (East →)', 90:'90° (South ↓)', 180:'180° (West ←)', 270:'270° (North ↑)'};
const hdIds    = {0:'hd-e', 90:'hd-s', 180:'hd-w', 270:'hd-n'};
function setHeading(deg){
  robotInitHeading = deg;
  Object.entries(hdIds).forEach(([d,id])=>{
    document.getElementById(id).className = parseInt(d)===deg ? 'bb' : 'bd';
  });
  document.getElementById('hd-label').textContent = hdLabels[deg]||deg+'°';
}

// ── Path Survey ───────────────────────────────────────────────────────────────
async function runPathSurvey(){
  if(!pathWaypoints.length){
    document.getElementById('path-run-status').textContent='Draw a path first (Draw Path button above).';return;
  }
  const testPts=pathWaypoints.filter(w=>w.is_test_point);
  if(!testPts.length){
    document.getElementById('path-run-status').textContent='Right-click at least one point on the path to mark it as a test point (red circle).';return;
  }
  const payload={
    path:         pathWaypoints,
    scale_w:      parseFloat(document.getElementById('fp-scale-w').value)||10,
    scale_h:      parseFloat(document.getElementById('fp-scale-h').value)||8,
    speed_mps:    parseFloat(document.getElementById('path-speed').value)||0.15,
    deg_per_sec:  parseFloat(document.getElementById('path-degps').value)||90,
    init_heading: robotInitHeading,
    server_ip: document.getElementById('srv-ip').value.trim(),
    iperf_dur: parseInt(document.getElementById('ip-dur').value)||5,
    udp_bw:    document.getElementById('udp-bw').value||'50M',
    run_tcpdl: document.getElementById('chk-tcpdl').checked,
    run_tcpul: document.getElementById('chk-tcpul').checked,
    run_udpdl: document.getElementById('chk-udpdl').checked,
    run_udpul: document.getElementById('chk-udpul').checked,
    run_wifi:  document.getElementById('chk-wifi').checked,
  };
  document.getElementById('path-run-status').textContent='Starting path survey...';
  const r=await fetch('/api/robot/run_path',{method:'POST',
    headers:{'Content-Type':'application/json'},body:JSON.stringify(payload)});
  const d=await r.json();
  if(d.error){document.getElementById('path-run-status').textContent='Error: '+d.error;return;}
  if(pathPollTimer)clearInterval(pathPollTimer);
  pathPollTimer=setInterval(pollPathStatus,2000);
}
async function stopPathSurvey(){
  await fetch('/api/robot/stop_path',{method:'POST'});
  document.getElementById('path-run-status').textContent='Stop requested...';
}
async function pollPathStatus(){
  try{
    const r=await fetch('/api/robot/path_status');const d=await r.json();
    const el=document.getElementById('path-run-status');
    el.innerHTML=(d.running?'&#9654; ':'')+(d.progress||'');
    if(d.done>0||d.total>0){
      el.innerHTML+=' &nbsp;<span style="color:var(--cyan)">['+d.done+'/'+d.total+' test points]</span>';
    }
    if(!d.running&&pathPollTimer){
      clearInterval(pathPollTimer);pathPollTimer=null;
      // Refresh survey points on map
      loadSurveyState();
    }
  }catch(e){}
}

// ── Robot Control ──────────────────────────────────────────────────────────────
function setRobotMode(mode){
  ['dashboard','keyboard','bluetooth','auto_grid'].forEach(m=>{
    const p=document.getElementById('robot-panel-'+m);
    if(p) p.style.display=(m===mode)?'':'none';
  });
  fetch('/api/robot/mode',{method:'POST',headers:{'Content-Type':'application/json'},
    body:JSON.stringify({mode})}).catch(()=>{});
}
async function sendCmd(cmd){
  const speed=parseFloat(document.getElementById('robot-speed').value)||0.6;
  const errEl=document.getElementById('robot-motor-err');
  const stEl =document.getElementById('robot-cmd-status');
  try{
    const r=await fetch('/api/robot/command',{method:'POST',
      headers:{'Content-Type':'application/json'},body:JSON.stringify({cmd,speed})});
    const d=await r.json();
    if(d.error){errEl.style.display='';errEl.textContent='Motor error: '+d.error;stEl.textContent='Error';}
    else{errEl.style.display='none';stEl.textContent=(cmd==='stop'?'Stopped':'Moving: '+cmd);}
  }catch(e){errEl.style.display='';errEl.textContent='Request failed: '+e;}
}
let _held=false;
function startCmd(cmd){_held=true;sendCmd(cmd);}
function releaseCmd(){if(_held){_held=false;sendCmd('stop');}}
document.addEventListener('mouseup',()=>{if(_held)releaseCmd();});
document.addEventListener('touchend',()=>{if(_held)releaseCmd();});

// Head tilt control
async function headCmd(dir){
  const errEl=document.getElementById('head-err');
  try{
    const r=await fetch('/api/head',{method:'POST',
      headers:{'Content-Type':'application/json'},body:JSON.stringify({dir})});
    const d=await r.json();
    if(d.error){errEl.style.display='';errEl.textContent='Head error: '+d.error;}
    else{errEl.style.display='none';
      const lbl=document.getElementById('head-angle-lbl');
      if(lbl) lbl.textContent=d.angle+'°';
    }
  }catch(e){errEl.style.display='';errEl.textContent='Request failed: '+e;}
}

// Grid survey
let gridPollTimer=null;
async function startGrid(){
  const cols=Math.max(1,parseInt(document.getElementById('grid-cols').value)||3);
  const rows=Math.max(1,parseInt(document.getElementById('grid-rows').value)||3);
  const step_dur=parseFloat(document.getElementById('grid-step').value)||0.8;
  const server_ip=document.getElementById('grid-srv-ip').value.trim();
  document.getElementById('grid-status').textContent='Starting...';
  const r=await fetch('/api/robot/start_grid',{method:'POST',
    headers:{'Content-Type':'application/json'},
    body:JSON.stringify({cols,rows,step_dur,server_ip,run_tcpdl:true,run_tcpul:true,run_wifi:true})});
  const d=await r.json();
  if(d.error){document.getElementById('grid-status').textContent='Error: '+d.error;return;}
  if(gridPollTimer)clearInterval(gridPollTimer);
  gridPollTimer=setInterval(pollGridStatus,2000);
}
async function stopGrid(){
  await fetch('/api/robot/stop_grid',{method:'POST'});
  document.getElementById('grid-status').textContent='Stop requested...';
}
async function pollGridStatus(){
  try{const r=await fetch('/api/robot/grid_status');const d=await r.json();
    document.getElementById('grid-status').textContent=(d.running?'&#9654; ':'')+(d.progress||'');
    if(!d.running&&gridPollTimer){clearInterval(gridPollTimer);gridPollTimer=null;}
  }catch(e){}
}

// Position tracking
let posTrackTimer=null;
async function setAutoPos(enabled){
  await fetch('/api/robot/mode',{method:'POST',headers:{'Content-Type':'application/json'},
    body:JSON.stringify({auto_pos:enabled})}).catch(()=>{});
  if(enabled){if(!posTrackTimer)posTrackTimer=setInterval(updatePos,1000);}
  else{if(posTrackTimer){clearInterval(posTrackTimer);posTrackTimer=null;}}
}
async function updatePos(){
  try{const r=await fetch('/api/robot/position');const d=await r.json();
    document.getElementById('pos-x').textContent=(d.x||0).toFixed(2);
    document.getElementById('pos-y').textContent=(d.y||0).toFixed(2);
    document.getElementById('pos-hdg').textContent=(d.heading||0).toFixed(1);
  }catch(e){}
}

let reportPollTimer=null;
async function genReport(){
  const metrics=[];
  if(document.getElementById('rpt-rssi').checked)  metrics.push('rssi_dbm');
  if(document.getElementById('rpt-tcpdl').checked) metrics.push('tcp_dl_mbps');
  if(document.getElementById('rpt-tcpul').checked) metrics.push('tcp_ul_mbps');
  if(document.getElementById('rpt-udpdl').checked) metrics.push('udp_dl_mbps');
  if(document.getElementById('rpt-jitter').checked)metrics.push('jitter_ms');
  if(!metrics.length){document.getElementById('rpt-status').textContent='Select at least one metric.';return;}
  document.getElementById('rpt-status').textContent='Starting report generation...';
  const r=await fetch('/api/generate_report',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({metrics})});
  const d=await r.json();
  if(d.error){document.getElementById('rpt-status').textContent='Error: '+d.error;return;}
  // Poll status every 2 seconds
  if(reportPollTimer) clearInterval(reportPollTimer);
  reportPollTimer=setInterval(async()=>{
    const s=await(await fetch('/api/report_status')).json();
    if(s.error){
      document.getElementById('rpt-status').textContent='Error: '+s.error;
      clearInterval(reportPollTimer);
    } else if(!s.running && s.path){
      document.getElementById('rpt-status').innerHTML=
        '✅ Report ready &mdash; <a href="/api/download_report?path='+encodeURIComponent(s.path)+
        '" target="_blank" style="color:var(--blue);font-weight:600">Download PDF</a>';
      clearInterval(reportPollTimer);
    } else {
      document.getElementById('rpt-status').textContent='⏳ '+( s.progress||'Working...');
    }
  },2000);
}
</script>
</body>
</html>"""

# ── Flask routes — Live ─────────────────────────────────────────────────────────
@app.route("/")
def index(): return render_template_string(HTML)

@app.route("/api/state")
def api_state():
    with state_lock:
        return jsonify({
            "running": state["running"], "sample_count": len(state["samples"]),
            "elapsed": state["elapsed"], "duration": state["duration"],
            "latest": state["latest"], "averages": state["averages"],
            "roam_count": len(state["roam_events"]),
            "roam_events": state["roam_events"][-20:],
            "bssids_seen": sorted(state["bssids_seen"]),
            "adb_connected": adb_connected(),
        })

@app.route("/api/start", methods=["POST"])
def api_start():
    with state_lock:
        if state["running"]: return jsonify({"status":"already running"}), 400
        data = request.get_json(force=True) or {}
        duration = int(data.get("duration", DEFAULT_DUR)) or None
        interval = float(data.get("interval", DEFAULT_INT))
        state.update({"running":True,"samples":[],"roam_events":[],"averages":{},
                       "latest":{},"session_start":time.time(),"duration":duration,
                       "interval":interval,"elapsed":0,"bssids_seen":set(),"error":None})
    threading.Thread(target=collection_thread, args=(duration, interval), daemon=True).start()
    return jsonify({"status":"started"})

@app.route("/api/stop", methods=["POST"])
def api_stop():
    with state_lock: state["running"] = False
    return jsonify({"status":"stopping"})

@app.route("/api/latest_summary")
def api_latest_summary():
    files = sorted(glob.glob(os.path.join(LOG_DIR,"summary_*.json")), reverse=True)
    if not files: return jsonify({"error":"no summaries found"}), 404
    with open(files[0]) as f: return jsonify(json.load(f))

# ── Flask routes — Survey ───────────────────────────────────────────────────────
@app.route("/api/upload_floorplan", methods=["POST"])
def api_upload_floorplan():
    if 'file' not in request.files: return jsonify({"error":"no file"}), 400
    f = request.files['file']
    try:
        from PIL import Image
        img  = Image.open(f).convert('RGB')
        path = os.path.join(UPLOAD_DIR, "floorplan.png")
        img.save(path)
        buf = io.BytesIO(); img.save(buf, format='PNG'); buf.seek(0)
        b64 = base64.b64encode(buf.read()).decode()
        with survey_lock:
            survey["floorplan_path"] = path
            survey["floorplan_b64"]  = b64
            survey["fp_w"], survey["fp_h"] = img.size
        return jsonify({"b64": b64, "w": img.size[0], "h": img.size[1]})
    except Exception as e:
        return jsonify({"error": str(e)}), 500

@app.route("/api/survey_state")
def api_survey_state():
    with survey_lock:
        return jsonify({"points":        survey["points"],
                        "floorplan_b64": survey["floorplan_b64"],
                        "path":          survey["path"],
                        "fp_scale_w":    survey["fp_scale_w"],
                        "fp_scale_h":    survey["fp_scale_h"]})

@app.route("/api/measure_point", methods=["POST"])
def api_measure_point():
    data       = request.get_json(force=True) or {}
    px_pct     = float(data.get("px_pct", 0))
    py_pct     = float(data.get("py_pct", 0))
    server_ip  = data.get("server_ip", "").strip()
    iperf_dur  = int(data.get("iperf_dur", 5))
    udp_bw     = data.get("udp_bw", "50M")
    run_tcpdl  = data.get("run_tcpdl", True)
    run_tcpul  = data.get("run_tcpul", True)
    run_udpdl  = data.get("run_udpdl", True)
    run_udpul  = data.get("run_udpul", False)
    run_wifi   = data.get("run_wifi",  True)

    pt = {"px_pct": round(px_pct,2), "py_pct": round(py_pct,2),
          "timestamp": datetime.datetime.now().isoformat(timespec='seconds'),
          "udp_target_bw": udp_bw}

    if run_wifi:
        wifi, cell = get_wifi_dut()
        pt.update({k: wifi.get(k) for k in ['bssid','ssid','rssi_dbm','tx_mbps','rx_mbps','band','wifi_std']})
        pt.update({k: cell.get(k) for k in ['nr_rsrp','nr_rsrq','nr_sinr','lte_rsrp','lte_snr']})
        if wifi.get('error'): pt['wifi_error'] = wifi['error']

    if server_ip:
        if run_tcpdl:
            r = run_iperf_dut(server_ip, iperf_dur, 'tcp', reverse=True)
            pt['tcp_dl_mbps'] = r.get('mbps'); pt.setdefault('iperf_error', r.get('error'))
        if run_tcpul:
            r = run_iperf_dut(server_ip, iperf_dur, 'tcp', reverse=False)
            pt['tcp_ul_mbps'] = r.get('mbps')
        if run_udpdl:
            r = run_iperf_dut(server_ip, iperf_dur, 'udp', reverse=True, udp_bw=udp_bw)
            pt['udp_dl_mbps']     = r.get('mbps')
            pt['udp_dl_sent_mbps']= r.get('sent_mbps')
            pt['jitter_ms']       = r.get('jitter_ms')
            pt['lost_packets']    = r.get('lost_packets')
            pt['lost_percent']    = r.get('lost_percent')
        if run_udpul:
            r = run_iperf_dut(server_ip, iperf_dur, 'udp', reverse=False, udp_bw=udp_bw)
            pt['udp_ul_mbps']     = r.get('mbps')
            pt['udp_ul_sent_mbps']= r.get('sent_mbps')
            pt['udp_ul_jitter_ms']    = r.get('jitter_ms')
            pt['udp_ul_lost_percent'] = r.get('lost_percent')

    with survey_lock:
        survey["points"].append(pt)
        pts = list(survey["points"])

    csv_path = os.path.join(LOG_DIR, "survey_points.csv")
    fields   = ['timestamp','px_pct','py_pct','bssid','ssid','rssi_dbm','tx_mbps','rx_mbps',
                'tcp_dl_mbps','tcp_ul_mbps','udp_dl_mbps','udp_ul_mbps',
                'jitter_ms','lost_packets','lost_percent','nr_rsrp','lte_rsrp']
    with open(csv_path,'w',newline='') as cf:
        w = csv.DictWriter(cf, fieldnames=fields, extrasaction='ignore')
        w.writeheader(); w.writerows(pts)

    return jsonify({"points": pts})

@app.route("/api/clear_survey", methods=["POST"])
def api_clear_survey():
    with survey_lock: survey["points"] = []
    return jsonify({"status":"cleared"})

@app.route("/api/delete_point", methods=["POST"])
def api_delete_point():
    data  = request.get_json(force=True) or {}
    index = int(data.get("index", -1))
    with survey_lock:
        if 0 <= index < len(survey["points"]):
            survey["points"].pop(index)
        pts = list(survey["points"])
    # Rewrite CSV
    csv_path = os.path.join(LOG_DIR, "survey_points.csv")
    fields   = ['timestamp','px_pct','py_pct','bssid','ssid','rssi_dbm','tx_mbps','rx_mbps',
                'tcp_dl_mbps','tcp_ul_mbps','udp_dl_mbps','udp_ul_mbps',
                'jitter_ms','lost_packets','lost_percent','nr_rsrp','lte_rsrp']
    with open(csv_path,'w',newline='') as cf:
        w = csv.DictWriter(cf, fieldnames=fields, extrasaction='ignore')
        w.writeheader(); w.writerows(pts)
    return jsonify({"points": pts})

@app.route("/api/get_dut")
def api_get_dut():
    with dut_lock:
        return jsonify(dict(dut_config))

@app.route("/api/set_dut", methods=["POST"])
def api_set_dut():
    data = request.get_json(force=True) or {}
    with dut_lock:
        if 'mode' in data:
            dut_config['mode'] = data['mode']          # "phone" or "usb_wifi"
        if 'usb_interface' in data:
            dut_config['usb_interface'] = data['usb_interface']
    # If usb_wifi mode, do a quick sanity check
    status = {}
    with dut_lock:
        mode  = dut_config['mode']
        iface = dut_config['usb_interface']
    if mode == 'usb_wifi':
        info = get_wifi_usb(iface)
        status['wifi_check'] = info
    else:
        status['adb_connected'] = adb_connected()
    return jsonify({"dut": dict(dut_config), "status": status})

# ── Flask routes — Heatmap & Report ────────────────────────────────────────────
@app.route("/api/generate_heatmap", methods=["POST"])
def api_generate_heatmap():
    data   = request.get_json(force=True) or {}
    metric = data.get("metric", "rssi_dbm")
    radius = int(data.get("radius", 30))
    with survey_lock:
        pts = list(survey["points"])
        fp  = survey["floorplan_path"]
    b64, err = generate_heatmap_img(pts, metric, fp, radius)
    if err: return jsonify({"error": err}), 400
    return jsonify({"b64": b64, "metric": metric})

def _report_worker(metrics, pts, fp):
    """Background thread: generate heatmaps + PDF without blocking Flask."""
    with report_lock:
        report_job["running"] = True
        report_job["path"]    = None
        report_job["error"]   = None
    try:
        heatmaps = {}
        for i, m in enumerate(metrics):
            with report_lock:
                report_job["progress"] = f"Generating heatmap {i+1}/{len(metrics)}: {m}"
            b64, _ = generate_heatmap_img(pts, m, fp, 30)
            if b64: heatmaps[m] = b64
        with report_lock:
            report_job["progress"] = "Building PDF..."
        path, err = generate_pdf(pts, fp, heatmaps)
        with report_lock:
            if err:
                report_job["error"] = err
            else:
                report_job["path"]     = path
                report_job["progress"] = "Done"
    except Exception as e:
        with report_lock:
            report_job["error"] = str(e)
    finally:
        with report_lock:
            report_job["running"] = False

@app.route("/api/generate_report", methods=["POST"])
def api_generate_report():
    with report_lock:
        if report_job["running"]:
            return jsonify({"error": "Report already generating"}), 409
    data    = request.get_json(force=True) or {}
    metrics = data.get("metrics", ["rssi_dbm","tcp_dl_mbps","tcp_ul_mbps"])
    with survey_lock:
        pts = list(survey["points"])
        fp  = survey["floorplan_path"]
    threading.Thread(target=_report_worker, args=(metrics, pts, fp), daemon=True).start()
    return jsonify({"status": "started", "message": f"Generating report for {len(metrics)} metrics..."})

@app.route("/api/report_status")
def api_report_status():
    with report_lock:
        return jsonify(dict(report_job))

@app.route("/api/download_report")
def api_download_report():
    path = request.args.get("path","")
    if not path or not os.path.exists(path): return "Not found", 404
    return send_file(path, as_attachment=True,
                     download_name=os.path.basename(path), mimetype="application/pdf")

# ── Flask routes — Path Survey ──────────────────────────────────────────────────
@app.route("/api/survey/path", methods=["GET", "POST"])
def api_survey_path():
    if request.method == "GET":
        with survey_lock:
            return jsonify({"path": survey["path"],
                            "fp_scale_w": survey["fp_scale_w"],
                            "fp_scale_h": survey["fp_scale_h"]})
    data = request.get_json(force=True) or {}
    with survey_lock:
        survey["path"]       = data.get("path", [])
        if "fp_scale_w" in data: survey["fp_scale_w"] = float(data["fp_scale_w"])
        if "fp_scale_h" in data: survey["fp_scale_h"] = float(data["fp_scale_h"])
    # Persist to disk so path survives dashboard restarts
    try:
        with open(PATH_SAVE_FILE, "w") as f:
            json.dump({"path":       survey["path"],
                       "fp_scale_w": survey["fp_scale_w"],
                       "fp_scale_h": survey["fp_scale_h"]}, f, indent=2)
    except Exception as e:
        print(f"  [WARN] Could not save path: {e}")
    return jsonify({"path": survey["path"]})

@app.route("/api/rooms", methods=["GET"])
def api_rooms_list():
    """List all saved room profiles."""
    os.makedirs(ROOMS_DIR, exist_ok=True)
    rooms = sorted([
        d for d in os.listdir(ROOMS_DIR)
        if os.path.isdir(os.path.join(ROOMS_DIR, d))
    ])
    return jsonify({"rooms": rooms})

@app.route("/api/rooms/save", methods=["POST"])
def api_rooms_save():
    """Save current floor plan + path under a room name."""
    data = request.get_json(force=True) or {}
    name = (data.get("name") or "").strip().replace("/", "_").replace("..", "_")
    if not name:
        return jsonify({"error": "Room name required"}), 400
    room_dir = os.path.join(ROOMS_DIR, name)
    os.makedirs(room_dir, exist_ok=True)
    saved = []
    # Copy floor plan
    if os.path.exists(FLOORPLAN_PATH):
        import shutil
        shutil.copy2(FLOORPLAN_PATH, os.path.join(room_dir, "floorplan.png"))
        saved.append("floorplan")
    # Copy path + scale
    with survey_lock:
        room_path = {
            "path":       survey["path"],
            "fp_scale_w": survey["fp_scale_w"],
            "fp_scale_h": survey["fp_scale_h"],
        }
    with open(os.path.join(room_dir, "path.json"), "w") as f:
        json.dump(room_path, f, indent=2)
    saved.append("path")
    print(f"  Room saved: {name} ({', '.join(saved)})")
    return jsonify({"status": "saved", "room": name, "saved": saved})

@app.route("/api/rooms/load", methods=["POST"])
def api_rooms_load():
    """Load a saved room profile — replaces current floor plan + path."""
    import shutil, base64
    data = request.get_json(force=True) or {}
    name = (data.get("name") or "").strip().replace("/", "_").replace("..", "_")
    room_dir = os.path.join(ROOMS_DIR, name)
    if not os.path.isdir(room_dir):
        return jsonify({"error": f"Room '{name}' not found"}), 404
    loaded = []
    fp_b64 = None
    # Load floor plan
    fp_src = os.path.join(room_dir, "floorplan.png")
    if os.path.exists(fp_src):
        os.makedirs(UPLOAD_DIR, exist_ok=True)
        shutil.copy2(fp_src, FLOORPLAN_PATH)
        try:
            img = Image.open(FLOORPLAN_PATH).convert("RGB")
            buf = io.BytesIO()
            img.save(buf, "PNG")
            with survey_lock:
                survey["floorplan_b64"]  = base64.b64encode(buf.getvalue()).decode()
                survey["floorplan_path"] = FLOORPLAN_PATH
            fp_b64 = survey["floorplan_b64"]
            loaded.append("floorplan")
        except Exception as e:
            print(f"  [WARN] Could not load room floor plan: {e}")
    # Load path + scale
    path_src = os.path.join(room_dir, "path.json")
    if os.path.exists(path_src):
        with open(path_src) as f:
            rp = json.load(f)
        with survey_lock:
            survey["path"]       = rp.get("path", [])
            survey["fp_scale_w"] = rp.get("fp_scale_w", 10.0)
            survey["fp_scale_h"] = rp.get("fp_scale_h",  8.0)
        # Persist as active path
        with open(PATH_SAVE_FILE, "w") as f:
            json.dump(rp, f, indent=2)
        loaded.append("path")
    print(f"  Room loaded: {name} ({', '.join(loaded)})")
    return jsonify({
        "status":       "loaded",
        "room":         name,
        "loaded":       loaded,
        "floorplan_b64": fp_b64,
        "path":          survey["path"],
        "fp_scale_w":    survey["fp_scale_w"],
        "fp_scale_h":    survey["fp_scale_h"],
    })

@app.route("/api/robot/path_status")
def api_robot_path_status():
    with robot_lock:
        return jsonify({
            "running":  robot_state["path_running"],
            "progress": robot_state["path_progress"],
            "done":     robot_state["path_done"],
            "total":    robot_state["path_total"],
        })

def _path_survey_worker(waypoints, scale_w, scale_h, speed_mps, deg_per_sec, init_heading, meas_cfg):
    """Drive the robot along the drawn path, measuring at each red test point."""
    m, err = _get_motor()
    if err:
        with robot_lock:
            robot_state["path_progress"] = f"Motor error: {err}"
            robot_state["path_running"]  = False
        return

    test_points = [w for w in waypoints if w.get("is_test_point")]
    total = len(test_points)
    done  = 0
    cur_heading = float(init_heading)  # set from UI: which way robot faces when placed

    with robot_lock:
        robot_state["path_total"] = total
        robot_state["path_done"]  = 0

    try:
        for i in range(len(waypoints)):
            with robot_lock:
                if robot_state["path_cancel"]: break

            w = waypoints[i]

            # ── At a test point: stop and measure ───────────────────────────
            if w.get("is_test_point"):
                m.stop(); time.sleep(0.5)
                done += 1
                with robot_lock:
                    robot_state["path_progress"] = (
                        f"Measuring test point {done}/{total} "
                        f"({w['px_pct']:.0f}%, {w['py_pct']:.0f}%)")
                    robot_state["path_done"] = done
                _do_grid_measure(w["px_pct"], w["py_pct"], meas_cfg)
                time.sleep(0.3)

            # ── Drive to the next waypoint ───────────────────────────────────
            if i + 1 >= len(waypoints):
                break  # last point — nothing to drive to

            nxt = waypoints[i + 1]
            with robot_lock:
                if robot_state["path_cancel"]: break

            # Real-world delta (metres)
            dx = (nxt["px_pct"] - w["px_pct"]) / 100.0 * scale_w
            dy = (nxt["py_pct"] - w["py_pct"]) / 100.0 * scale_h
            dist = (dx**2 + dy**2) ** 0.5
            if dist < 0.01:
                continue   # coincident points — skip

            # Target heading in degrees (0=right, 90=down, matching canvas coords)
            target_heading = math.degrees(math.atan2(dy, dx))

            # Shortest rotation delta (-180 … +180)
            delta = (target_heading - cur_heading + 540) % 360 - 180
            turn_time = abs(delta) / max(deg_per_sec, 1)

            drive_time = dist / max(speed_mps, 0.01)
            with robot_lock:
                robot_state["path_progress"] = (
                    f"Segment {i+1}/{len(waypoints)-1}: "
                    f"rotate {delta:+.0f}° then drive {dist:.2f}m "
                    f"({drive_time:.1f}s @ {speed_mps}m/s)")

            # Rotate to face next waypoint using in-place turn commands
            if abs(delta) > 15:
                turn_time = abs(delta) / max(deg_per_sec, 1)
                if delta > 0:
                    m.turn_right(0.4)   # delta > 0 = CW in canvas coords (Y-down)
                else:
                    m.turn_left(0.4)    # delta < 0 = CCW
                time.sleep(turn_time)
                m.stop()
                time.sleep(0.3)
            cur_heading = target_heading

            # Drive straight to next waypoint
            # Strategy: if HC-SR04 is live, use it as a ruler (much more
            # accurate than time × speed).  Fall back to timed drive if the
            # sensor is unavailable or the path is not toward a wall.
            m.forward(0.5)
            t_start      = time.time()
            timeout      = drive_time * 2.5   # safety ceiling
            d_before     = _read_distance_cm()
            target_cm    = dist * 100.0        # metres → cm to travel

            if d_before is not None and d_before > target_cm + 10:
                # ── Sensor-distance mode ──────────────────────────────────
                # Drive until the reading drops by target_cm (robot moved
                # the intended distance toward the wall).
                # Hard stop at 25 cm to avoid collisions.
                with robot_lock:
                    robot_state["path_progress"] = (
                        f"Segment {len(waypoints)-1}: "
                        f"sensor-drive {dist:.2f}m "
                        f"({d_before:.0f}cm → {d_before-target_cm:.0f}cm)")
                while True:
                    with robot_lock:
                        if robot_state["path_cancel"]: break
                    d_now = _read_distance_cm()
                    if d_now is None:
                        # sensor lost mid-move — coast to time limit
                        if time.time() - t_start >= drive_time:
                            break
                    else:
                        travelled = d_before - d_now
                        if travelled >= target_cm:
                            break          # target reached ✓
                        if d_now < 25:
                            with robot_lock:
                                robot_state["path_progress"] = (
                                    f"Wall at {d_now:.0f}cm — stopped early")
                            break
                    if time.time() - t_start >= timeout:
                        break              # safety timeout
                    time.sleep(0.05)
            else:
                # ── Time-based fallback ───────────────────────────────────
                # Sensor not available or path not toward a detectable wall.
                with robot_lock:
                    robot_state["path_progress"] = (
                        f"Segment: time-drive {dist:.2f}m "
                        f"({drive_time:.1f}s @ {speed_mps}m/s)")
                while time.time() - t_start < drive_time:
                    with robot_lock:
                        if robot_state["path_cancel"]: break
                    wall_dist = _read_distance_cm()
                    if wall_dist is not None and wall_dist < 25:
                        with robot_lock:
                            robot_state["path_progress"] = (
                                f"Wall at {wall_dist:.0f}cm — stopped early")
                        break
                    time.sleep(0.05)

            m.stop()
            time.sleep(0.3)

    except Exception as e:
        with robot_lock:
            robot_state["path_progress"] = f"Error: {e}"
    finally:
        try: m.stop()
        except Exception: pass
        with robot_lock:
            cancelled = robot_state["path_cancel"]
            robot_state["path_running"] = False
            robot_state["path_cancel"]  = False
            if "Error" not in robot_state["path_progress"]:
                robot_state["path_progress"] = (
                    "Cancelled." if cancelled
                    else f"Path complete — {done}/{total} test points measured.")

@app.route("/api/robot/run_path", methods=["POST"])
def api_robot_run_path():
    with robot_lock:
        if robot_state["path_running"]:
            return jsonify({"error": "Path survey already running"}), 409
    data = request.get_json(force=True) or {}
    waypoints   = data.get("path", [])
    if not waypoints:
        return jsonify({"error": "No waypoints provided"}), 400
    test_pts = [w for w in waypoints if w.get("is_test_point")]
    if not test_pts:
        return jsonify({"error": "No test points on path — right-click to mark red test points"}), 400
    scale_w      = float(data.get("scale_w",      10.0))
    scale_h      = float(data.get("scale_h",       8.0))
    speed_mps    = float(data.get("speed_mps",    0.15))
    deg_per_sec  = float(data.get("deg_per_sec",  90.0))
    init_heading = float(data.get("init_heading",  0.0))
    meas_cfg = {
        "server_ip": data.get("server_ip", ""),
        "iperf_dur": int(data.get("iperf_dur", 5)),
        "run_tcpdl": data.get("run_tcpdl", True),
        "run_tcpul": data.get("run_tcpul", True),
        "run_udpdl": data.get("run_udpdl", False),
        "udp_bw":    data.get("udp_bw",    "50M"),
        "run_wifi":  data.get("run_wifi",  True),
    }
    # Save the path to survey state
    with survey_lock:
        survey["path"] = waypoints
    with robot_lock:
        robot_state["path_running"]  = True
        robot_state["path_cancel"]   = False
        robot_state["path_progress"] = "Starting..."
        robot_state["path_done"]     = 0
        robot_state["path_total"]    = len(test_pts)
    threading.Thread(target=_path_survey_worker,
                     args=(waypoints, scale_w, scale_h, speed_mps, deg_per_sec, init_heading, meas_cfg),
                     daemon=True).start()
    return jsonify({"status": "started", "waypoints": len(waypoints),
                    "test_points": len(test_pts)})

@app.route("/api/robot/stop_path", methods=["POST"])
def api_robot_stop_path():
    with robot_lock:
        robot_state["path_cancel"] = True
    return jsonify({"status": "stopping"})

# ── Flask routes — Robot Control ────────────────────────────────────────────────
@app.route("/api/robot/mode", methods=["GET", "POST"])
def api_robot_mode():
    if request.method == "GET":
        with robot_lock:
            return jsonify({"mode": robot_state["mode"], "auto_pos": robot_state["auto_pos"]})
    data = request.get_json(force=True) or {}
    with robot_lock:
        if "mode"     in data: robot_state["mode"]     = data["mode"]
        if "auto_pos" in data: robot_state["auto_pos"] = bool(data["auto_pos"])
    with robot_lock:
        return jsonify({"mode": robot_state["mode"], "auto_pos": robot_state["auto_pos"]})

@app.route("/api/robot/command", methods=["POST"])
def api_robot_command():
    data  = request.get_json(force=True) or {}
    cmd   = data.get("cmd", "stop")
    speed = float(data.get("speed", 0.6))
    speed = max(0.1, min(1.0, speed))
    m, err = _get_motor()
    if err:
        return jsonify({"error": f"Motor not available: {err}"}), 503
    fn = _MOTOR_CMDS.get(cmd)
    if not fn:
        return jsonify({"error": f"Unknown command: {cmd}"}), 400
    try:
        fn(m, speed)
        return jsonify({"ok": True, "cmd": cmd})
    except Exception as e:
        return jsonify({"error": str(e)}), 500

@app.route("/api/robot/position", methods=["GET", "POST"])
def api_robot_position():
    if request.method == "POST":
        data = request.get_json(force=True) or {}
        with robot_lock:
            for k in ("x", "y", "heading"):
                if k in data:
                    robot_state["position"][k] = float(data[k])
        with robot_lock:
            return jsonify(dict(robot_state["position"]))
    with robot_lock:
        return jsonify(dict(robot_state["position"]))

@app.route("/api/robot/grid_status")
def api_robot_grid_status():
    with robot_lock:
        return jsonify({"running":  robot_state["grid_running"],
                        "progress": robot_state["grid_progress"]})

def _do_grid_measure(px_pct, py_pct, cfg):
    """Take a survey measurement at (px_pct, py_pct) and append to survey.points."""
    server_ip = cfg.get("server_ip", "").strip()
    iperf_dur = int(cfg.get("iperf_dur", 5))
    udp_bw    = cfg.get("udp_bw", "50M")
    pt = {"px_pct": round(px_pct, 2), "py_pct": round(py_pct, 2),
          "timestamp": datetime.datetime.now().isoformat(timespec='seconds'),
          "udp_target_bw": udp_bw}
    if cfg.get("run_wifi", True):
        wifi, cell = get_wifi_dut()
        pt.update({k: wifi.get(k) for k in ['bssid','ssid','rssi_dbm','tx_mbps','rx_mbps','band','wifi_std']})
        pt.update({k: cell.get(k) for k in ['nr_rsrp','nr_rsrq','nr_sinr','lte_rsrp','lte_snr']})
        if wifi.get('error'): pt['wifi_error'] = wifi['error']
    if server_ip:
        if cfg.get("run_tcpdl", True):
            r = run_iperf_dut(server_ip, iperf_dur, 'tcp', reverse=True)
            pt['tcp_dl_mbps'] = r.get('mbps')
        if cfg.get("run_tcpul", True):
            r = run_iperf_dut(server_ip, iperf_dur, 'tcp', reverse=False)
            pt['tcp_ul_mbps'] = r.get('mbps')
        if cfg.get("run_udpdl", False):
            r = run_iperf_dut(server_ip, iperf_dur, 'udp', reverse=True, udp_bw=udp_bw)
            pt['udp_dl_mbps'] = r.get('mbps')
            pt['jitter_ms']   = r.get('jitter_ms')
            pt['lost_percent']= r.get('lost_percent')
    with survey_lock:
        survey["points"].append(pt)
        pts = list(survey["points"])
    csv_path = os.path.join(LOG_DIR, "survey_points.csv")
    fields   = ['timestamp','px_pct','py_pct','bssid','ssid','rssi_dbm','tx_mbps','rx_mbps',
                'tcp_dl_mbps','tcp_ul_mbps','udp_dl_mbps','udp_ul_mbps',
                'jitter_ms','lost_packets','lost_percent','nr_rsrp','lte_rsrp']
    with open(csv_path, 'w', newline='') as cf:
        w = csv.DictWriter(cf, fieldnames=fields, extrasaction='ignore')
        w.writeheader(); w.writerows(pts)

def _grid_survey_worker(cols, rows, step_dur, meas_cfg):
    """Autonomous snake-pattern grid survey (runs in a background thread)."""
    m, err = _get_motor()
    if err:
        with robot_lock:
            robot_state["grid_progress"] = f"Motor error: {err}"
            robot_state["grid_running"]  = False
        return
    total = cols * rows; done = 0
    try:
        for row in range(rows):
            with robot_lock:
                if robot_state["grid_cancel"]: break
            col_range = range(cols) if row % 2 == 0 else range(cols-1, -1, -1)
            for ci, col in enumerate(col_range):
                with robot_lock:
                    if robot_state["grid_cancel"]: break
                    robot_state["grid_progress"] = f"Point {done+1}/{total} — row {row+1}, col {col+1}"
                # Map grid (col, row) to floor-plan percentages
                px_pct = (col / max(cols-1, 1)) * 100
                py_pct = (row / max(rows-1, 1)) * 100
                _do_grid_measure(px_pct, py_pct, meas_cfg)
                done += 1
                # Drive to next column unless we're at the end of this row
                if ci < cols - 1:
                    (m.strafe_right if row % 2 == 0 else m.strafe_left)(0.5)
                    time.sleep(step_dur); m.stop(); time.sleep(0.3)
            # Drive to next row
            if row < rows - 1:
                m.forward(0.5); time.sleep(step_dur); m.stop(); time.sleep(0.3)
    except Exception as e:
        with robot_lock:
            robot_state["grid_progress"] = f"Error: {e}"
    finally:
        try: m.stop()
        except Exception: pass
        with robot_lock:
            cancelled = robot_state["grid_cancel"]
            robot_state["grid_running"] = False
            robot_state["grid_cancel"]  = False
            if "Error" not in robot_state["grid_progress"]:
                robot_state["grid_progress"] = (
                    "Cancelled." if cancelled
                    else f"Complete — {done}/{total} points measured.")

@app.route("/api/robot/start_grid", methods=["POST"])
def api_robot_start_grid():
    with robot_lock:
        if robot_state["grid_running"]:
            return jsonify({"error": "Grid survey already running"}), 409
    data      = request.get_json(force=True) or {}
    cols      = max(1, int(data.get("cols",  3)))
    rows      = max(1, int(data.get("rows",  3)))
    step_dur  = float(data.get("step_dur", 0.8))
    meas_cfg  = {
        "server_ip": data.get("server_ip", ""),
        "iperf_dur": int(data.get("iperf_dur", 5)),
        "run_tcpdl": data.get("run_tcpdl", True),
        "run_tcpul": data.get("run_tcpul", True),
        "run_udpdl": data.get("run_udpdl", False),
        "udp_bw":    data.get("udp_bw",    "50M"),
        "run_wifi":  data.get("run_wifi",  True),
    }
    with robot_lock:
        robot_state["grid_running"]  = True
        robot_state["grid_cancel"]   = False
        robot_state["grid_progress"] = "Starting..."
    threading.Thread(target=_grid_survey_worker,
                     args=(cols, rows, step_dur, meas_cfg), daemon=True).start()
    return jsonify({"status": "started", "cols": cols, "rows": rows})

@app.route("/api/robot/stop_grid", methods=["POST"])
def api_robot_stop_grid():
    with robot_lock:
        robot_state["grid_cancel"] = True
    return jsonify({"status": "stopping"})

# ── Camera & head-servo routes ──────────────────────────────────────────────────
from flask import Response as _Response

@app.route("/video_feed")
def video_feed():
    return _Response(_gen_camera_frames(),
                     mimetype="multipart/x-mixed-replace; boundary=frame")

@app.route("/api/head", methods=["POST"])
def api_head():
    data = request.get_json(silent=True) or {}
    direction = data.get("dir", "")  # "up", "down", "centre"
    global _HEAD_TILT_ANGLE
    if direction == "up":
        target = _HEAD_TILT_ANGLE + _HEAD_TILT_STEP
    elif direction == "down":
        target = _HEAD_TILT_ANGLE - _HEAD_TILT_STEP
    elif direction == "centre":
        target = 90
    else:
        return jsonify({"error": "unknown direction"}), 400
    err = _set_head_tilt(target)
    if err:
        return jsonify({"error": err}), 500
    return jsonify({"angle": _HEAD_TILT_ANGLE})

# ── Entry point ─────────────────────────────────────────────────────────────────
if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="Robomap Dashboard")
    ap.add_argument("--port",   type=int, default=5001)
    ap.add_argument("--host",   default="0.0.0.0")
    ap.add_argument("--logdir", default=LOG_DIR)
    args = ap.parse_args()
    LOG_DIR    = args.logdir
    UPLOAD_DIR = os.path.join(LOG_DIR, "uploads/")
    os.makedirs(LOG_DIR, exist_ok=True)
    os.makedirs(UPLOAD_DIR, exist_ok=True)
    _load_survey_from_disk()   # restore floor plan + path from last session
    print(f"  Robomap Dashboard  -->  http://{args.host}:{args.port}")
    print(f"  Logs: {LOG_DIR}")
    app.run(host=args.host, port=args.port, debug=False, threaded=True)
