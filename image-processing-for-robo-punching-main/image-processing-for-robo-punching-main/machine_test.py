from plc_modbus.servo import mj4r_servo

servo = mj4r_servo.ServoController()

servo.ddrva(ENO=True, MODE="deg", TARGET=30, SPEED=360, PPR=36000, AXIS=2, REPORT=False)