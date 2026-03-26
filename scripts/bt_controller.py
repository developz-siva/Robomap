#!/usr/bin/env python3
"""
bt_controller.py — Bluetooth RFCOMM Controller
===============================================
Binds to RFCOMM channel 1 and accepts text commands from any paired
Bluetooth device (Serial Bluetooth Terminal app, Dabble, etc.)

Commands (send as plain text, newline-terminated):
  forward, backward, left, right, strafe_l, strafe_r, stop

Recommended control app: "Serial Bluetooth Terminal" (Android / iOS)
  - Pair Pi in phone Bluetooth settings first
  - Open app → Devices → select raspberrypi
  - Send: forward<newline>  backward<newline>  etc.

Run:
  sudo python3 bt_controller.py

No SDP / advertise_service needed — binds directly to RFCOMM channel 1.
"""

import bluetooth
import socket as _socket
import sys
import time
import os

# Add scripts dir to path so motor_ctrl imports correctly
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import motor_ctrl

RFCOMM_CHANNEL = 1

COMMAND_MAP = {
    'forward':   motor_ctrl.forward,
    'backward':  motor_ctrl.backward,
    'left':      motor_ctrl.turn_left,
    'right':     motor_ctrl.turn_right,
    'strafe_l':  motor_ctrl.strafe_left,
    'strafe_r':  motor_ctrl.strafe_right,
    'stop':      motor_ctrl.stop,
    'w':         motor_ctrl.forward,
    's':         motor_ctrl.backward,
    'a':         motor_ctrl.turn_left,
    'd':         motor_ctrl.turn_right,
    'q':         motor_ctrl.strafe_left,
    'e':         motor_ctrl.strafe_right,
    'x':         motor_ctrl.stop,
}

def serve():
    server_sock = bluetooth.BluetoothSocket(bluetooth.RFCOMM)
    server_sock.setsockopt(_socket.SOL_SOCKET, _socket.SO_REUSEADDR, 1)

    try:
        server_sock.bind(("", RFCOMM_CHANNEL))
    except Exception as ex:
        print(f"Failed to bind to RFCOMM channel {RFCOMM_CHANNEL}: {ex}")
        print("Try: sudo rfcomm release all")
        sys.exit(1)

    server_sock.listen(1)
    print(f"✅ Bluetooth RFCOMM listening on channel {RFCOMM_CHANNEL}")
    print("   Pair phone with Pi, then connect via 'Serial Bluetooth Terminal' app")
    print("   Commands: forward / backward / left / right / strafe_l / strafe_r / stop")
    print("   Single-key: w=forward  s=backward  a=left  d=right  q=strafe_l  e=strafe_r  x=stop")
    print()

    while True:
        try:
            print("Waiting for connection...")
            client_sock, client_info = server_sock.accept()
            print(f"Connected: {client_info[0]}")
            motor_ctrl.stop()

            buf = ""
            try:
                while True:
                    data = client_sock.recv(64)
                    if not data:
                        break
                    buf += data.decode('utf-8', errors='ignore')

                    # Process all complete lines
                    while '\n' in buf:
                        line, buf = buf.split('\n', 1)
                        cmd = line.strip().lower()
                        if not cmd:
                            continue
                        if cmd in COMMAND_MAP:
                            print(f"  CMD: {cmd}")
                            COMMAND_MAP[cmd]()
                        else:
                            print(f"  Unknown: {cmd!r}")

            except OSError as e:
                print(f"Connection lost: {e}")
            finally:
                motor_ctrl.stop()
                client_sock.close()
                print("Client disconnected.\n")

        except KeyboardInterrupt:
            print("\nShutting down.")
            motor_ctrl.stop()
            server_sock.close()
            sys.exit(0)
        except Exception as e:
            print(f"Error: {e}")
            time.sleep(2)

if __name__ == "__main__":
    serve()
