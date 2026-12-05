
from machine import Pin, I2C
from micropython_pca9685 import PCA9685
import time

# Khoi tao I2C
i2c = I2C(0, scl=Pin(22), sda=Pin(21), freq=400000)

# Kiem tra PCA9685
print("I2C devices:", i2c.scan())

pca = PCA9685(i2c)
pca.frequency = 50

# Cau hinh servo
CHANNEL = 6

MIN_PULSE = 1000
MAX_PULSE = 2000

PERIOD_US = 20000

# Dieu khien servo
def set_angle(angle):

    if not 0 <= angle <= 180:
        print("Goc khong hop le!")
        return

    # Tinh do rong xung
    pulse = MIN_PULSE + (angle / 180) * (MAX_PULSE - MIN_PULSE)

    # Chuyen sang gia tri 16-bit
    duty = int(pulse * 65535 / PERIOD_US)

    # Xuat PWM
    pca.channels[CHANNEL].duty_cycle = duty

    print("Goc:", angle, "do | Pulse:", int(pulse), "us")

    time.sleep_ms(100)


# Dua servo ve vi tri giua
set_angle(90)

print("\n===== DIEU KHIEN MG90S =====")

while True:
    try:
        angle = int(input("Nhap goc servo (0-180): "))
        set_angle(angle)

    except ValueError:
        print("Vui long nhap so nguyen!")
