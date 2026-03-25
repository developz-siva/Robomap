# Robomap — WiFi/5G Survey Robot

A Raspberry Pi 4B + Adeept 4WD Mecanum Wheel robot that carries an Android phone as a Device Under Test (DUT) to map WiFi and 5G signal coverage across a floor plan.

---

## Hardware

| Component | Details |
|---|---|
| Controller | Raspberry Pi 4B 2 GB |
| Robot chassis | Adeept 4WD Mecanum Wheel Smart Car Kit |
| DUT | Android phone (USB-connected to Pi via ADB) |
| Control | Bluetooth (Dabble app) |

---

## Files

```
Robomap/
├── scripts/
│   ├── motor_ctrl.py         # PCA9685 Mecanum motor control (forward/strafe/turn)
│   ├── bt_controller.py      # Bluetooth SPP server — receives Dabble app commands
│   ├── position_logger.py    # Dead-reckoning (x,y) position tracker
│   ├── adb_collector.py      # ADB signal collector with live terminal dashboard
│   └── dashboard_app.py      # Flask web dashboard (browser UI)
├── docs/
│   ├── WiFi_5G_Survey_Robot_Guide.docx
│   ├── WiFi_Survey_Robot_Setup_Guide.docx
│   └── WiFi_Roaming_Heatmapper_Guide.docx
├── logs/                     # Runtime output (CSV, JSON) — git-ignored
├── README.md
└── .gitignore
```

| File | Purpose |
|---|---|
| `scripts/motor_ctrl.py` | Controls all four Mecanum motors via the PCA9685 PWM chip over I2C. Provides `forward()`, `backward()`, `turn_left/right()`, `strafe_left/right()`, `stop()`. |
| `scripts/bt_controller.py` | Bluetooth RFCOMM server. Accepts commands from the Dabble app and calls the matching `motor_ctrl` function. |
| `scripts/position_logger.py` | Dead-reckoning position tracker — estimates (x, y, heading) from move duration × speed constant. Includes interactive speed calibration mode. |
| `scripts/adb_collector.py` | Polls WiFi (BSSID, RSSI, TX/RX, band) and 5G/LTE (RSRP, RSRQ, SINR) from the phone via ADB. Configurable duration and interval. Live terminal dashboard + session averages. |
| `scripts/dashboard_app.py` | Flask web dashboard — start/stop collection from browser, live signal metrics, session averages, roaming event table. |
| `docs/WiFi_5G_Survey_Robot_Guide.docx` | Architecture overview, CSV schemas, heatmap generation with RBFInterpolator. |
| `docs/WiFi_Survey_Robot_Setup_Guide.docx` | 12-step hardware and software build guide for the Pi + Adeept kit. |
| `docs/WiFi_Roaming_Heatmapper_Guide.docx` | ADB roaming detection, heatmapper Flask app with floor plan calibration and roaming event markers. |

---

## Quick Start

### 1 — Install dependencies on Pi

```bash
sudo apt install adb python3-pip -y
pip install flask scipy pandas --break-system-packages
```

### 2 — Connect phone

- Enable **USB Debugging** on the phone (Settings → Developer Options)
- Connect phone to Pi via USB
- Accept the ADB authorisation prompt on the phone
- Verify: `adb devices`

### 3 — Run the terminal collector

```bash
# 30-second run, every 5 seconds (default)
python3 scripts/adb_collector.py

# Custom duration / interval
python3 scripts/adb_collector.py --duration 60 --interval 2

# Run indefinitely
python3 scripts/adb_collector.py --continuous
```

Outputs saved to `logs/` (or `/home/admin/survey_logs/` if using `--output`):
- `survey_YYYYMMDD_HHMMSS.csv` — per-sample WiFi + cellular metrics
- `roaming_YYYYMMDD_HHMMSS.csv` — BSSID handoff events
- `summary_YYYYMMDD_HHMMSS.json` — session averages

### 4 — Run the web dashboard

```bash
python3 scripts/dashboard_app.py
# Open: http://<pi-ip>:5001
```

Set duration and interval in the browser, press **Start**, and watch live metrics update. Session averages appear after the second sample.

### 5 — Generate heatmaps

Use `dashboard_app.py` or the separate heatmapper described in `WiFi_Roaming_Heatmapper_Guide.docx`:
- Upload floor plan PNG
- Set 3 calibration points (pixel ↔ metres)
- Select metric (RSSI, TX speed, RSRP, SINR …)
- Generate — roaming events appear as orange stars

---

## Roaming / Mesh Detection

`adb_collector.py` compares the BSSID on every poll. When it changes it logs:

| Field | Description |
|---|---|
| `from_bssid` | Previous AP MAC address |
| `to_bssid` | New AP MAC address |
| `rssi_at_roam` | RSSI at the moment of handoff |
| `roam_latency_ms` | Time since last poll (ms) |

---

## Motor Control (Adeept HAT)

See `WiFi_Survey_Robot_Setup_Guide.docx` for `motor_ctrl.py` (PCA9685 via I2C) and `bt_controller.py` (Bluetooth SPP / Dabble).

```
FL ←→ FR
RL ←→ RR
```

Mecanum wheel orientation: front-left and rear-right rollers slant the same way; front-right and rear-left slant the opposite way.

---

## License

MIT
