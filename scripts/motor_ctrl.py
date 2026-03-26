#!/usr/bin/env python3
"""
motor_ctrl.py — Mecanum Motor Control (Adeept HAT, PCA9685 @ 0x5f)
Channel map from Adeept Move.py:
  M1 (Front-Left)  IN1=15 IN2=14
  M2 (Front-Right) IN1=12 IN2=13
  M3 (Rear-Left)   IN1=11 IN2=10
  M4 (Rear-Right)  IN1=8  IN2=9
"""
import time
import busio
from board import SCL, SDA
from adafruit_pca9685 import PCA9685
from adafruit_motor import motor

# ── Init ──────────────────────────────────────────────────────────────────────
i2c = busio.I2C(SCL, SDA)
pwm = PCA9685(i2c, address=0x5f)
pwm.frequency = 50

m1 = motor.DCMotor(pwm.channels[15], pwm.channels[14])  # Front-Left
m2 = motor.DCMotor(pwm.channels[12], pwm.channels[13])  # Front-Right
m3 = motor.DCMotor(pwm.channels[11], pwm.channels[10])  # Rear-Left
m4 = motor.DCMotor(pwm.channels[8],  pwm.channels[9])   # Rear-Right

# ── Movement commands (throttle: 1.0=forward, -1.0=reverse) ──────────────────
def forward(speed=0.6):
    m1.throttle =  speed
    m2.throttle =  speed
    m3.throttle =  speed
    m4.throttle =  speed

def backward(speed=0.6):
    m1.throttle = -speed
    m2.throttle = -speed
    m3.throttle = -speed
    m4.throttle = -speed

def turn_left(speed=0.5):
    m1.throttle = -speed
    m2.throttle =  speed
    m3.throttle = -speed
    m4.throttle =  speed

def turn_right(speed=0.5):
    m1.throttle =  speed
    m2.throttle = -speed
    m3.throttle =  speed
    m4.throttle = -speed

def strafe_left(speed=0.6):
    m1.throttle = -speed
    m2.throttle =  speed
    m3.throttle =  speed
    m4.throttle = -speed

def strafe_right(speed=0.6):
    m1.throttle =  speed
    m2.throttle = -speed
    m3.throttle = -speed
    m4.throttle =  speed

def stop():
    for mx in (m1, m2, m3, m4):
        mx.throttle = 0

# ── Self-test ─────────────────────────────────────────────────────────────────
if __name__ == '__main__':
    print("Lift robot off the ground!")
    input("Press Enter when ready...")
    for fn, label in [
        (forward,      "Forward"),
        (backward,     "Backward"),
        (turn_left,    "Turn Left"),
        (turn_right,   "Turn Right"),
        (strafe_left,  "Strafe Left"),
        (strafe_right, "Strafe Right"),
    ]:
        print(f"  -> {label}")
        fn(0.5)
        time.sleep(1)
        stop()
        time.sleep(0.3)
    print("Self-test complete.")
