#!/usr/bin/env python3
"""
bt_controller.py — Bluetooth SPP Controller (Dabble app)
=========================================================
Opens a Bluetooth RFCOMM server on the Raspberry Pi and accepts
commands from the Dabble mobile app (GamePad module).

Dabble command strings received over BT:
  'forward', 'backward', 'left', 'right',
  'strafe_l', 'strafe_r', 'stop'

Requirements:
  sudo apt install bluetooth bluez python3-bluetooth -y
  pip install pybluez --break-system-packages

Pairing:
  sudo bluetoothctl
  > power on
  > discoverable on
  > pairable on
  > agent on
  > default-agent
  (pair from Dabble app, then 'trust <MAC>')

Run:
  python3 bt_controller.py

Systemd service: see docs/WiFi_Survey_Robot_Setup_Guide.docx
"""

import bluetooth
import motor_ctrl
import sys
import time

SERVICE_NAME = "SurveyBot"
SERVICE_UUID = "94f39d29-7d6d-437d-973b-fba39e49d4ee"

COMMAND_MAP = {
    'forward':   motor_ctrl.forward,
    'backward':  motor_ctrl.backward,
    'left':      motor_ctrl.turn_left,
    'right':     motor_ctrl.turn_right,
    'strafe_l':  motor_ctrl.strafe_left,
    'strafe_r':  motor_ctrl.strafe_right,
    'stop':      motor_ctrl.stop,
}

def serve():
    server_sock = bluetooth.BluetoothSocket(bluetooth.RFCOMM)
    server_sock.bind(("", bluetooth.PORT_ANY))
    server_sock.listen(1)
    port = server_sock.getsockname()[1]

    bluetooth.advertise_service(
        server_sock, SERVICE_NAME,
        service_id=SERVICE_UUID,
        service_classes=[SERVICE_UUID, bluetooth.SERIAL_PORT_CLASS],
        profiles=[bluetooth.SERIAL_PORT_PROFILE],
    )

    print(f"Waiting for Dabble connection on RFCOMM port {port}…")

    while True:
        try:
            client_sock, client_info = server_sock.accept()
            print(f"Connected: {client_info}")
            motor_ctrl.stop()

            buf = ""
            try:
                while True:
                    data = client_sock.recv(64)
                    if not data:
                        break
                    buf += data.decode('utf-8', errors='ignore')
                    # Commands are newline-terminated
                    while '\n' in buf:
                        line, buf = buf.split('\n', 1)
                        cmd = line.strip().lower()
                        if cmd in COMMAND_MAP:
                            print(f"  CMD: {cmd}")
                            COMMAND_MAP[cmd]()
                        elif cmd:
                            print(f"  Unknown cmd: {cmd!r}")
            except OSError:
                pass
            finally:
                motor_ctrl.stop()
                client_sock.close()
                print("Client disconnected.")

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
