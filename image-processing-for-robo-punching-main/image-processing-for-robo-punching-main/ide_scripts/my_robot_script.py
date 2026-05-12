# === MJ4R Robot Script ===
# คำสั่งที่มีให้ใช้: servo.ddrvi(), delay(sec), print()

SPEED_LIMIT = 500
TARGET_POS = 2

print("เริ่มการทำงาน: สั่งแกน 1 ขยับไปข้างหน้า")

if TARGET_POS > 0:
    servo.ddrvi(MODE="rev", TARGET=TARGET_POS, SPEED=SPEED_LIMIT, AXIS=1)
    delay(1) # หน่วงเวลา 1 วินาที
    
    print("สั่งแกน 2 ขยับตาม")
    servo.ddrvi(MODE="rev", TARGET=TARGET_POS, SPEED=SPEED_LIMIT, AXIS=2)
else:
    print("เป้าหมายต้องมากกว่า 0")

print("การทำงานเสร็จสมบูรณ์!")


