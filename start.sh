#!/bin/bash
# Robomap startup script
# Run from the Robomap directory: bash start.sh

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
VENV="$HOME/.venv"

echo "=== Robomap Startup ==="

# 1. Activate venv
if [ -f "$VENV/bin/activate" ]; then
    source "$VENV/bin/activate"
    echo "[OK] venv activated: $VENV"
else
    echo "[WARN] No .venv found at $VENV — using system Python"
fi

# 2. Quick motor sanity check
echo "[CHECK] Testing motor_ctrl import..."
python3 - <<'EOF'
import sys, os
sys.path.insert(0, os.path.expanduser("~/Robomap/scripts"))
try:
    import motor_ctrl as m
    m.stop()
    print("[OK] motor_ctrl loaded — motors ready")
except Exception as e:
    print(f"[WARN] motor_ctrl failed: {e}")
    print("       Controls will show in dashboard but motors won't move.")
    print("       Check: i2c enabled? PCA9685 connected? adafruit libs installed?")
EOF

# 3. Start sensor_ctrl in background (HC-SR04 distance writer)
echo "[START] sensor_ctrl.py (HC-SR04 distance sensor)..."
python3 "$SCRIPT_DIR/scripts/sensor_ctrl.py" &
SENSOR_PID=$!
echo "        PID $SENSOR_PID"
sleep 1

# 4. Start dashboard
echo "[START] dashboard_app.py on port 5000..."
echo "        Open: http://$(hostname -I | awk '{print $1}'):5000"
echo "        Press Ctrl+C to stop all"
echo ""

cleanup() {
    echo ""
    echo "Stopping..."
    kill $SENSOR_PID 2>/dev/null
    exit 0
}
trap cleanup INT TERM

python3 "$SCRIPT_DIR/scripts/dashboard_app.py"

# On dashboard exit, also kill sensor
kill $SENSOR_PID 2>/dev/null
