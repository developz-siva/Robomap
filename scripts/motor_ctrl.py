#!/usr/bin/env python3
"""
motor_ctrl.py — Mecanum Motor Control (Adeept HAT, PCA9685 @ 0x5f)
Remapped after physical testing on this robot unit.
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
    m1.throttle =  speed
    m2.throttle = -speed
    m3.throttle = -speed
    m4.throttle =  speed

def backward(speed=0.6):
    m1.throttle = -speed
    m2.throttle =  speed
    m3.throttle =  speed
    m4.throttle = -speed

def turn_left(speed=0.5):
    m1.throttle =  speed
    m2.throttle =  speed
    m3.throttle =  speed
    m4.throttle =  speed

def turn_right(speed=0.5):
    m1.throttle = -speed
    m2.throttle = -speed
    m3.throttle = -speed
    m4.throttle = -speed

def strafe_left(speed=0.6):
    m1.throttle =  speed
    m2.throttle = -speed
    m3.throttle =  speed
    m4.throttle = -speed

def strafe_right(speed=0.6):
    m1.throttle = -speed
    m2.throttle =  speed
    m3.throttle = -speed
    m4.throttle =  speed

def stop():
    for mx in (m1, m2, m3, m4):
        mx.throttle = 0

if __name__ == '__main__':
    print("Lift robot off ground, press Enter...")
    input()
    for fn, label in [(forward,"Fwd"),(backward,"Back"),(turn_left,"Left"),(turn_right,"Right")]:
        print(f" -> {label}"); fn(0.5); time.sleep(1); stop(); time.sleep(0.3)
    print("Done.")
