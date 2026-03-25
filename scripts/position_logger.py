#!/usr/bin/env python3
"""
position_logger.py — Dead-Reckoning Position Tracker
=====================================================
Estimates (x, y) position in metres using time × speed dead reckoning.
No wheel encoders are needed — uses elapsed time and a calibrated speed
constant for the Adeept TT motors at a given PWM duty level.

How it works:
  distance = speed_m_per_s × elapsed_seconds
  (x, y) updated based on current heading

Limitations:
  - Drift accumulates over time (no feedback/correction)
  - Strafe speed constant may differ from forward speed constant
  - Turning uses an angular velocity constant (needs calibration)

Calibration:
  Run 'python3 position_logger.py --calibrate' to measure actual speed.

Usage (from bt_controller or adb_collector):
  from position_logger import PositionTracker
  tracker = PositionTracker()
  tracker.start_move('forward')
  time.sleep(1)
  tracker.stop_move()
  x, y, heading = tracker.get_pose()
"""

import time
import math
import csv
import os
import argparse
import datetime

# ── Calibration constants ─────────────────────────────────────────────────────
# Measured at PWM speed=0.6 on a flat surface — adjust after calibration run
FORWARD_SPEED_M_S  = 0.25   # metres per second at speed=0.6
STRAFE_SPEED_M_S   = 0.20   # slightly slower due to Mecanum slip
TURN_RATE_DEG_S    = 90.0   # degrees per second at speed=0.5

# ── Tracker class ─────────────────────────────────────────────────────────────
class PositionTracker:
    def __init__(self, log_dir="/home/admin/survey_logs"):
        self.x        = 0.0   # metres from origin
        self.y        = 0.0
        self.heading  = 0.0   # degrees, 0 = initial facing direction
        self._move    = None  # current move name
        self._t_start = None  # time current move started
        self._log_dir = log_dir
        self._rows    = []    # in-memory log

        os.makedirs(log_dir, exist_ok=True)

    def start_move(self, move: str):
        """Call when a movement command begins."""
        self._flush_current()   # close out any previous move
        self._move    = move
        self._t_start = time.time()

    def stop_move(self):
        """Call when movement stops."""
        self._flush_current()
        self._move    = None
        self._t_start = None

    def _flush_current(self):
        """Apply accumulated movement since _t_start to pose."""
        if self._move is None or self._t_start is None:
            return

        dt = time.time() - self._t_start
        move = self._move

        if move == 'forward':
            d = FORWARD_SPEED_M_S * dt
            self.x += d * math.cos(math.radians(self.heading))
            self.y += d * math.sin(math.radians(self.heading))
        elif move == 'backward':
            d = FORWARD_SPEED_M_S * dt
            self.x -= d * math.cos(math.radians(self.heading))
            self.y -= d * math.sin(math.radians(self.heading))
        elif move == 'strafe_l':
            d = STRAFE_SPEED_M_S * dt
            perp = self.heading - 90
            self.x += d * math.cos(math.radians(perp))
            self.y += d * math.sin(math.radians(perp))
        elif move == 'strafe_r':
            d = STRAFE_SPEED_M_S * dt
            perp = self.heading + 90
            self.x += d * math.cos(math.radians(perp))
            self.y += d * math.sin(math.radians(perp))
        elif move == 'left':
            self.heading = (self.heading - TURN_RATE_DEG_S * dt) % 360
        elif move == 'right':
            self.heading = (self.heading + TURN_RATE_DEG_S * dt) % 360

        self._rows.append({
            'timestamp': datetime.datetime.now().isoformat(timespec='seconds'),
            'move':      move,
            'duration_s': round(dt, 3),
            'x_m':       round(self.x, 3),
            'y_m':       round(self.y, 3),
            'heading_deg': round(self.heading, 1),
        })

    def get_pose(self):
        """Return current (x, y, heading_degrees)."""
        return round(self.x, 3), round(self.y, 3), round(self.heading, 1)

    def reset(self):
        """Reset to origin."""
        self._flush_current()
        self.x = self.y = self.heading = 0.0

    def save_log(self, tag=None):
        """Write position log to CSV."""
        ts  = tag or datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        path = os.path.join(self._log_dir, f"position_{ts}.csv")
        fields = ['timestamp','move','duration_s','x_m','y_m','heading_deg']
        with open(path, 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=fields)
            w.writeheader()
            w.writerows(self._rows)
        print(f"Position log saved: {path}")
        return path


# ── Calibration helper ────────────────────────────────────────────────────────
def calibrate():
    """
    Interactive calibration: drives forward for 2 seconds, asks user
    to measure actual distance, then prints the corrected speed constant.
    """
    try:
        import motor_ctrl
    except ImportError:
        print("motor_ctrl.py not found — cannot run motors for calibration.")
        return

    print("Calibration: robot will drive forward for 2 seconds.")
    input("Place robot at a marked start position, then press Enter…")
    motor_ctrl.forward(0.6)
    time.sleep(2)
    motor_ctrl.stop()

    dist_str = input("Measure distance travelled (cm): ")
    try:
        dist_m = float(dist_str) / 100.0
        speed  = dist_m / 2.0
        print(f"\n  Measured distance : {dist_m:.3f} m")
        print(f"  Calibrated speed  : {speed:.4f} m/s  (at PWM speed=0.6)")
        print(f"\n  Update FORWARD_SPEED_M_S = {speed:.4f} in position_logger.py")
    except ValueError:
        print("Invalid input.")


# ── Entry point ───────────────────────────────────────────────────────────────
if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="Dead-reckoning position tracker")
    ap.add_argument("--calibrate", action="store_true",
                    help="Run interactive speed calibration")
    ap.add_argument("--demo",      action="store_true",
                    help="Run a simple movement demo and print pose")
    args = ap.parse_args()

    if args.calibrate:
        calibrate()

    elif args.demo:
        tracker = PositionTracker()
        moves = [
            ('forward',  1.0),
            ('strafe_r', 0.5),
            ('backward', 1.0),
            ('strafe_l', 0.5),
        ]
        for move, dur in moves:
            print(f"  {move} for {dur}s")
            tracker.start_move(move)
            time.sleep(dur)
            tracker.stop_move()
            x, y, h = tracker.get_pose()
            print(f"    pose → x={x}m  y={y}m  heading={h}°")

        tracker.save_log("demo")
    else:
        print("Use --calibrate or --demo. Import PositionTracker for use in other scripts.")
