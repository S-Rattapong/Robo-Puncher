import time
import sys
import os

# Add parent directory to path so it can find plc_modbus
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from plc_modbus.servo import mj4r_servo

servo = mj4r_servo.ServoController(ip="192.168.3.250", port=502)
servo.start()

print(">> [Test] Starting sequence.")
def punch(side="right"):
    target_deg = 30 if side == "right" else -30
    servo.ddrva(ENO=True, MODE="deg", TARGET=target_deg, SPEED=3600, PPR=3600, AXIS=1, REPORT=False)
    time.sleep(0.5)
    servo.ddrva(ENO=True, MODE="deg", TARGET=0, SPEED=360, PPR=3600, AXIS=1, REPORT=False)
    time.sleep(0.5)

# Sequence steps
servo.ddrva(ENO=True, MODE="deg", TARGET=0, SPEED=360, PPR=36000, AXIS=2, REPORT=False)
time.sleep(0.5)
punch(side="right")

servo.ddrva(ENO=True, MODE="deg", TARGET=60, SPEED=360, PPR=36000, AXIS=2, REPORT=False)
time.sleep(0.5)
punch(side="right")

servo.ddrva(ENO=True, MODE="deg", TARGET=120, SPEED=360, PPR=36000, AXIS=2, REPORT=False)
time.sleep(0.5)
punch(side="right")

servo.ddrva(ENO=True, MODE="deg", TARGET=120, SPEED=360, PPR=36000, AXIS=2, REPORT=False)
time.sleep(0.5)
punch(side="left")

servo.ddrva(ENO=True, MODE="deg", TARGET=60, SPEED=360, PPR=36000, AXIS=2, REPORT=False)
time.sleep(0.5)
punch(side="left")

servo.ddrva(ENO=True, MODE="deg", TARGET=0, SPEED=360, PPR=36000, AXIS=2, REPORT=False)
time.sleep(0.5)
punch(side="left")

print(">> [Test] Sequence done.")

