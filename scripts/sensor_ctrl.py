#!/usr/bin/env python3
"""
sensor_ctrl.py — Robot Position Tracker (MPU-6050 IMU + HC-SR04 Ultrasonic)
============================================================================
Reads the Adeept HAT's onboard sensors to estimate the robot's 2-D position
(X, Y in metres) and heading (degrees) using dead-reckoning from the gyroscope.

Posts the estimated pose to the Robomap dashboard every REPORT_INTERVAL seconds:
  POST http://localhost:5001/api/robot/position  {"x":..., "y":..., "heading":...}

Usage:
  sudo ~/.venv/bin/python3 sensor_ctrl.py [--host 127.0.0.1] [--port 5001]

Hardware:
  • MPU-6050 — I2C gyroscope + accelerometer (addr 0x68)
  • HC-SR04  — GPIO ultrasonic distance sensor (TRIG=11, ECHO=8)

Install:
  pip install smbus2 RPi.GPIO requests --break-system-packages

Notes:
  • Heading is integrated from the gyro Z-axis (yaw).
    Gyro drift will accumulate over time — re-zero with --reset or pressing the
    reset endpoint: POST /api/robot/position {"x":0,"y":0,"heading":0}
  • Forward velocity is estimated from the motor command state; without wheel
    encoders, distance is approximated by speed × time using a configurable
    SPEED_MPS value.
  • Ultrasonic distance is logged but not currently fused into position.
    It can be used to detect walls for basic obstacle awareness.
"""

import time, math, argparse, threading, requests, sys

# ── Configuration ─────────────────────────────────────────────────────────────
MPU_ADDR      = 0x68          # I2C address of MPU-6050
GYRO_SCALE    = 131.0         # LSB/(deg/s) at ±250 deg/s range
ACCEL_SCALE   = 16384.0       # LSB/g at ±2g range
TRIG_PIN      = 11            # GPIO BCM pin for HC-SR04 trigger
ECHO_PIN      = 8             # GPIO BCM pin for HC-SR04 echo
REPORT_INTERVAL = 0.5         # Seconds between dashboard position updates
GYRO_DEADBAND   = 0.5         # deg/s — below this threshold gyro is treated as 0
SPEED_MPS       = 0.15        # Estimated robot speed in m/s at throttle=0.6


# ── MPU-6050 helpers ──────────────────────────────────────────────────────────
def _mpu_init(bus):
    bus.write_byte_data(MPU_ADDR, 0x6B, 0)   # Wake from sleep
    bus.write_byte_data(MPU_ADDR, 0x1B, 0)   # Gyro ±250 deg/s
    bus.write_byte_data(MPU_ADDR, 0x1C, 0)   # Accel ±2g
    time.sleep(0.1)

def _read_word(bus, reg):
    high = bus.read_byte_data(MPU_ADDR, reg)
    low  = bus.read_byte_data(MPU_ADDR, reg + 1)
    val  = (high << 8) | low
    return val - 65536 if val > 32767 else val

def _read_gyro(bus):
    """Return gyro (gx, gy, gz) in deg/s."""
    gx = _read_word(bus, 0x43) / GYRO_SCALE
    gy = _read_word(bus, 0x45) / GYRO_SCALE
    gz = _read_word(bus, 0x47) / GYRO_SCALE
    return gx, gy, gz

def _read_accel(bus):
    """Return accelerometer (ax, ay, az) in g."""
    ax = _read_word(bus, 0x3B) / ACCEL_SCALE
    ay = _read_word(bus, 0x3D) / ACCEL_SCALE
    az = _read_word(bus, 0x3F) / ACCEL_SCALE
    return ax, ay, az

def _calibrate_gyro(bus, samples=200):
    """Collect gyro bias offsets while robot is stationary."""
    print(f"  Calibrating gyro ({samples} samples) — keep robot still...")
    sx = sy = sz = 0.0
    for _ in range(samples):
        gx, gy, gz = _read_gyro(bus)
        sx += gx; sy += gy; sz += gz
        time.sleep(0.01)
    return sx/samples, sy/samples, sz/samples


# ── HC-SR04 helpers ───────────────────────────────────────────────────────────
def _us_distance_cm(GPIO):
    """Trigger HC-SR04 and return distance in cm (or None on timeout)."""
    import RPi.GPIO as GPIO_mod
    GPIO_mod.output(TRIG_PIN, True)
    time.sleep(0.00001)
    GPIO_mod.output(TRIG_PIN, False)

    start = time.time()
    pulse_start = pulse_end = start
    timeout = 0.04  # 40 ms

    while GPIO_mod.input(ECHO_PIN) == 0:
        pulse_start = time.time()
        if pulse_start - start > timeout:
            return None
    while GPIO_mod.input(ECHO_PIN) == 1:
        pulse_end = time.time()
        if pulse_end - start > timeout:
            return None

    duration = pulse_end - pulse_start
    distance = (duration * 34300) / 2   # speed of sound ÷ 2 (round-trip)
    return round(distance, 1)


# ── Main loop ─────────────────────────────────────────────────────────────────
def main():
    ap = argparse.ArgumentParser(description="Robomap Sensor Controller")
    ap.add_argument("--host",  default="127.0.0.1")
    ap.add_argument("--port",  type=int, default=5001)
    ap.add_argument("--no-gpio", action="store_true",
                    help="Disable HC-SR04 (run without ultrasonic sensor)")
    args = ap.parse_args()

    dashboard_url = f"http://{args.host}:{args.port}/api/robot/position"

    # --- Init I2C / MPU-6050 ---
    try:
        import smbus2
        bus = smbus2.SMBus(1)
        _mpu_init(bus)
        bias_x, bias_y, bias_z = _calibrate_gyro(bus)
        print(f"  Gyro bias: gx={bias_x:.3f}, gy={bias_y:.3f}, gz={bias_z:.3f} deg/s")
        mpu_ok = True
    except Exception as e:
        print(f"  [WARN] MPU-6050 not available: {e}")
        print("  Heading will remain 0.0 deg. Is smbus2 installed? sudo apt install python3-smbus")
        mpu_ok = False
        bias_x = bias_y = bias_z = 0.0

    # --- Init GPIO / HC-SR04 ---
    gpio_ok = False
    if not args.no_gpio:
        try:
            import RPi.GPIO as GPIO
            GPIO.setmode(GPIO.BCM)
            GPIO.setup(TRIG_PIN, GPIO.OUT)
            GPIO.setup(ECHO_PIN, GPIO.IN)
            GPIO.output(TRIG_PIN, False)
            time.sleep(0.5)
            gpio_ok = True
            print(f"  HC-SR04 ready (TRIG={TRIG_PIN}, ECHO={ECHO_PIN})")
        except Exception as e:
            print(f"  [WARN] HC-SR04 GPIO not available: {e}")

    # --- Pose state ---
    x = y = heading = 0.0
    last_time = time.time()
    last_report = 0.0

    print(f"  sensor_ctrl running — posting to {dashboard_url}")
    print("  Ctrl+C to stop.\n")

    try:
        while True:
            now = time.time()
            dt  = now - last_time
            last_time = now

            # --- Gyro integration ---
            if mpu_ok:
                try:
                    gx, gy, gz = _read_gyro(bus)
                    gz -= bias_z
                    if abs(gz) < GYRO_DEADBAND:
                        gz = 0.0
                    heading += gz * dt
                    heading  = heading % 360.0
                except Exception as e:
                    print(f"  [WARN] MPU read error: {e}")

            # --- Dead-reckoning (heading-based forward motion) ---
            # NOTE: Without wheel encoders the robot's actual movement is unknown.
            # This approximates position only when the robot is moving forward.
            # The Dashboard /api/robot/command endpoint could write motor state
            # to a shared file; for now we read from a simple state file if present.
            vel = 0.0
            state_file = "/tmp/robomap_motor_cmd.txt"
            try:
                with open(state_file) as f:
                    cmd = f.read().strip()
                if cmd == "fwd":
                    vel =  SPEED_MPS
                elif cmd == "back":
                    vel = -SPEED_MPS
            except FileNotFoundError:
                pass

            if vel != 0.0:
                rad = math.radians(heading)
                x  += vel * math.cos(rad) * dt
                y  += vel * math.sin(rad) * dt

            # --- HC-SR04 distance ---
            dist_cm = None
            if gpio_ok:
                try:
                    import RPi.GPIO as GPIO
                    dist_cm = _us_distance_cm(GPIO)
                    if dist_cm is not None:
                        # Write to shared file so dashboard path worker can read it
                        with open("/tmp/robomap_distance.txt", "w") as _f:
                            _f.write(str(dist_cm))
                except Exception:
                    pass

            # --- Report to dashboard ---
            if now - last_report >= REPORT_INTERVAL:
                last_report = now
                payload = {"x": round(x, 3), "y": round(y, 3),
                           "heading": round(heading, 1)}
                if dist_cm is not None:
                    payload["dist_cm"] = dist_cm
                try:
                    requests.post(dashboard_url, json=payload, timeout=1)
                except Exception:
                    pass  # Dashboard may not be running

                print(f"  X={x:6.2f}m  Y={y:6.2f}m  HDG={heading:6.1f}°"
                      + (f"  DIST={dist_cm:.0f}cm" if dist_cm else ""), end="\r")

            time.sleep(0.02)  # ~50 Hz loop

    except KeyboardInterrupt:
        print("\n  Stopping sensor_ctrl.")
    finally:
        if gpio_ok:
            try:
                import RPi.GPIO as GPIO
                GPIO.cleanup()
            except Exception:
                pass


if __name__ == "__main__":
    main()
