#!/usr/bin/env python3
"""
motor_ctrl.py — Mecanum Wheel Motor Controller
===============================================
Controls the Adeept 4WD Mecanum robot via the PCA9685 PWM chip on the
Robot HAT V3.2 (I2C address 0x40).

Motor → PCA9685 channel mapping (Adeept wiring):
  FL (Front-Left)  → channels 0, 1
  FR (Front-Right) → channels 2, 3
  RL (Rear-Left)   → channels 4, 5
  RR (Rear-Right)  → channels 6, 7

Each motor uses two channels: one for forward, one for reverse.
Speed is 0.0–1.0 (mapped to 0–4095 PWM duty cycle).

Requirements:
  pip install adafruit-circuitpython-pca9685 adafruit-circuitpython-motor --break-system-packages
  (I2C must be enabled: sudo raspi-config → Interface Options → I2C)
"""

import board
import busio
from adafruit_pca9685 import PCA9685

# ── PCA9685 init ──────────────────────────────────────────────────────────────
i2c = busio.I2C(board.SCL, board.SDA)
pca = PCA9685(i2c, address=0x40)
pca.frequency = 60   # Hz — standard for DC motors on Adeept HAT

# Motor → (forward_ch, reverse_ch)
MOTORS = {
    'FL': (0, 1),
    'FR': (2, 3),
    'RL': (4, 5),
    'RR': (6, 7),
}

MAX_DUTY = 0xFFFF   # 16-bit: 65535

# ── Low-level helpers ─────────────────────────────────────────────────────────
def _duty(speed: float) -> int:
    """Convert 0.0–1.0 speed to PCA9685 16-bit duty cycle."""
    return int(min(1.0, abs(speed)) * MAX_DUTY)

def _set_motor(name: str, speed: float):
    """
    Set a single motor.
      speed > 0 → forward
      speed < 0 → reverse
      speed = 0 → stop (coast)
    """
    fwd_ch, rev_ch = MOTORS[name]
    duty = _duty(speed)
    if speed > 0:
        pca.channels[fwd_ch].duty_cycle = duty
        pca.channels[rev_ch].duty_cycle = 0
    elif speed < 0:
        pca.channels[fwd_ch].duty_cycle = 0
        pca.channels[rev_ch].duty_cycle = duty
    else:
        pca.channels[fwd_ch].duty_cycle = 0
        pca.channels[rev_ch].duty_cycle = 0

# ── Movement commands ─────────────────────────────────────────────────────────
def forward(speed: float = 0.6):
    """Drive straight forward."""
    _set_motor('FL',  speed)
    _set_motor('FR',  speed)
    _set_motor('RL',  speed)
    _set_motor('RR',  speed)

def backward(speed: float = 0.6):
    """Drive straight backward."""
    _set_motor('FL', -speed)
    _set_motor('FR', -speed)
    _set_motor('RL', -speed)
    _set_motor('RR', -speed)

def turn_left(speed: float = 0.5):
    """Rotate left in place (counter-clockwise)."""
    _set_motor('FL', -speed)
    _set_motor('FR',  speed)
    _set_motor('RL', -speed)
    _set_motor('RR',  speed)

def turn_right(speed: float = 0.5):
    """Rotate right in place (clockwise)."""
    _set_motor('FL',  speed)
    _set_motor('FR', -speed)
    _set_motor('RL',  speed)
    _set_motor('RR', -speed)

def strafe_left(speed: float = 0.6):
    """Strafe sideways to the left (Mecanum-only move)."""
    _set_motor('FL', -speed)
    _set_motor('FR',  speed)
    _set_motor('RL',  speed)
    _set_motor('RR', -speed)

def strafe_right(speed: float = 0.6):
    """Strafe sideways to the right (Mecanum-only move)."""
    _set_motor('FL',  speed)
    _set_motor('FR', -speed)
    _set_motor('RL', -speed)
    _set_motor('RR',  speed)

def diagonal_fl(speed: float = 0.6):
    """Move diagonally toward front-left."""
    _set_motor('FL',  0)
    _set_motor('FR',  speed)
    _set_motor('RL',  speed)
    _set_motor('RR',  0)

def diagonal_fr(speed: float = 0.6):
    """Move diagonally toward front-right."""
    _set_motor('FL',  speed)
    _set_motor('FR',  0)
    _set_motor('RL',  0)
    _set_motor('RR',  speed)

def stop():
    """Stop all motors (coast)."""
    for name in MOTORS:
        _set_motor(name, 0)

def brake():
    """Active brake — set all channels high to lock motors."""
    for fwd_ch, rev_ch in MOTORS.values():
        pca.channels[fwd_ch].duty_cycle = MAX_DUTY
        pca.channels[rev_ch].duty_cycle = MAX_DUTY

# ── Quick self-test ───────────────────────────────────────────────────────────
if __name__ == "__main__":
    import time
    print("Motor self-test — each move for 1 second")
    for fn, label in [
        (forward,      "Forward"),
        (backward,     "Backward"),
        (turn_left,    "Turn left"),
        (turn_right,   "Turn right"),
        (strafe_left,  "Strafe left"),
        (strafe_right, "Strafe right"),
    ]:
        print(f"  {label}...")
        fn(0.5)
        time.sleep(1)
        stop()
        time.sleep(0.3)
    print("Self-test complete.")
