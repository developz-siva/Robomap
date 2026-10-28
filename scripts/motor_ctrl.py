#!/usr/bin/env python3
"""
motor_ctrl.py — Mecanum Motor Control (Adeept HAT, PCA9685 @ 0x5f)

Physical wiring on this unit:
  FL (m1): negative = forward
  FR (m2): positive = forward
  RL (m3): negative = forward   ← rear motors wired in reverse vs front
  RR (m4): positive = forward   ← rear motors wired in reverse vs front

Mecanum wheel pattern (X-config, rollers at 45°):
  FL(\\) FR(/)
  RL(\\) RR(/)
"""
import time
import busio
from board import SCL, SDA
from adafruit_pca9685 import PCA9685
from adafruit_motor import motor

i2c = busio.I2C(SCL, SDA)
pwm = PCA9685(i2c, address=0x5f)
pwm.frequency = 50

m1 = motor.DCMotor(pwm.channels[15], pwm.channels[14])  # Front-Left
m2 = motor.DCMotor(pwm.channels[12], pwm.channels[13])  # Front-Right
m3 = motor.DCMotor(pwm.channels[11], pwm.channels[10])  # Rear-Left
m4 = motor.DCMotor(pwm.channels[8],  pwm.channels[9])   # Rear-Right

def forward(speed=0.6):
    """All 4 wheels forward — robot drives straight ahead."""
    m1.throttle = -speed   # FL forward
    m2.throttle =  speed   # FR forward
    m3.throttle = -speed   # RL forward (inverted wiring)
    m4.throttle =  speed   # RR forward (inverted wiring)

def backward(speed=0.6):
    """All 4 wheels backward — robot drives straight back."""
    m1.throttle =  speed
    m2.throttle = -speed
    m3.throttle =  speed
    m4.throttle = -speed

def turn_left(speed=0.5):
    """Spin CCW in place — left side back, right side forward."""
    m1.throttle =  speed   # FL backward
    m2.throttle =  speed   # FR forward
    m3.throttle =  speed   # RL backward (inverted: + = backward)
    m4.throttle =  speed   # RR forward  (inverted: + = forward)

def turn_right(speed=0.5):
    """Spin CW in place — left side forward, right side back."""
    m1.throttle = -speed   # FL forward
    m2.throttle = -speed   # FR backward
    m3.throttle = -speed   # RL forward  (inverted: - = forward)
    m4.throttle = -speed   # RR backward (inverted: - = backward)

def strafe_left(speed=0.6):
    """Slide left — FL fwd, FR bwd, RL bwd, RR fwd (diagonal pairs)."""
    m1.throttle = -speed   # FL forward
    m2.throttle = -speed   # FR backward
    m3.throttle =  speed   # RL backward (inverted: + = backward)
    m4.throttle =  speed   # RR forward  (inverted: + = forward)

def strafe_right(speed=0.6):
    """Slide right — FL bwd, FR fwd, RL fwd, RR bwd (diagonal pairs)."""
    m1.throttle =  speed   # FL backward
    m2.throttle =  speed   # FR forward
    m3.throttle = -speed   # RL forward  (inverted: - = forward)
    m4.throttle = -speed   # RR backward (inverted: - = backward)

def stop():
    for mx in (m1, m2, m3, m4):
        mx.throttle = 0

if __name__ == '__main__':
    tests = [
        (forward,      "forward      — should go STRAIGHT FORWARD"),
        (backward,     "backward     — should go STRAIGHT BACKWARD"),
        (turn_left,    "turn_left    — should SPIN LEFT (CCW, no drift)"),
        (turn_right,   "turn_right   — should SPIN RIGHT (CW, no drift)"),
        (strafe_left,  "strafe_left  — should SLIDE LEFT (no rotation)"),
        (strafe_right, "strafe_right — should SLIDE RIGHT (no rotation)"),
    ]
    print("Place robot on floor with room to move.")
    for fn, label in tests:
        input(f"\n[NEXT] {label}\n       Press Enter to run 1 second...")
        fn(0.5); time.sleep(1); stop(); time.sleep(0.3)
        result = input("       What happened? ")
        print(f"       -> {result}")
    print("\nDone.")
