import sys
import uselect
import time
from machine import Pin, I2C
from micropython_pca9685 import PCA9685

# 1. Khởi tạo I2C và PCA9685 (SDA: 21, SCL: 22, Freq: 50Hz)
i2c = I2C(0, scl=Pin(22), sda=Pin(21), freq=400000)
pca = PCA9685(i2c)
pca.frequency = 50
time.sleep_ms(10)  # Delay khởi tạo theo lưu ý kỹ thuật

def set_pulse(channel, us):
    duty = int(us * 65535 / 20000)
    pca.channels[channel].duty_cycle = duty

# 2. Khai báo cấu hình riêng và xung độc lập cho 5 servo
# Theo thứ tự: Vàng (Y), Đỏ (R), Xanh lá (G), Cam (O), Nâu (B)
# Lưu ý: Thời gian được quy đổi từ giây sang mili-giây (ms)
servos_config = {
    'Y': {'channel': 0, 'close_us': 850, 'stop_us': 1650, 'open_us': 2500, 'close_time': 2000, 'open_time': 2000},
    'R': {'channel': 1, 'close_us': 2100, 'stop_us': 1600, 'open_us': 1225, 'close_time': 2200,  'open_time':1700},
    'G': {'channel': 2, 'close_us': 1400, 'stop_us': 1600, 'open_us': 2300, 'close_time': 3000, 'open_time': 1000},
    'O': {'channel': 3, 'close_us': 2500, 'stop_us': 1700, 'open_us': 700, 'close_time': 2000,  'open_time': 1500},
    'B': {'channel': 4, 'close_us': 2300, 'stop_us': 1700, 'open_us': 800, 'close_time': 3000, 'open_time': 2000}
}

# 3. Tạo State Machine: IDLE, CLOSING, OPENING cho từng servo
servo_states = {}
for key, cfg in servos_config.items():
    servo_states[key] = {'state': 'IDLE', 'start_time': 0}
    # Khởi tạo tất cả servo phát xung dừng ban đầu
    set_pulse(cfg['channel'], cfg['stop_us'])

def command_servo(key, action):
    cfg = servos_config[key]
    st = servo_states[key]
    
    if action == 'C':  # Close
        st['state'] = 'CLOSING'
        st['start_time'] = time.ticks_ms()
        set_pulse(cfg['channel'], cfg['close_us'])
        print(f"[{key}] CLOSING - Xung: {cfg['close_us']}us, Thoi gian: {cfg['close_time']}ms")
        
    elif action == 'O':  # Open
        st['state'] = 'OPENING'
        st['start_time'] = time.ticks_ms()
        set_pulse(cfg['channel'], cfg['open_us'])
        print(f"[{key}] OPENING - Xung: {cfg['open_us']}us, Thoi gian: {cfg['open_time']}ms")
        
    elif action == 'S':  # Stop
        st['state'] = 'IDLE'
        set_pulse(cfg['channel'], cfg['stop_us'])
        print(f"[{key}] STOP - Xung: {cfg['stop_us']}us")

def process_command(cmd):
    cmd = cmd.strip().upper()
    if not cmd: return
    
    # Điều khiển nhóm và truy vấn trạng thái
    if cmd == 'ALLC':
        for k in servos_config: command_servo(k, 'C')
    elif cmd == 'ALLO':
        for k in servos_config: command_servo(k, 'O')
    elif cmd == 'ALLS':
        for k in servos_config: command_servo(k, 'S')
    elif cmd == 'STATUS':
        print("\n--- TRANG THAI SERVO ---")
        for k, st in servo_states.items():
            print(f"Servo {k} (CH{servos_config[k]['channel']}): {st['state']}")
        print("------------------------\n")
        
    # Điều khiển từng servo (VD: YC, RO, GS, ...)
    elif len(cmd) == 2:
        key, action = cmd[0], cmd[1]
        if key in servos_config and action in ('C', 'O', 'S'):
            command_servo(key, action)
        else:
            print("Lenh servo/hanh dong khong hop le.")
    else:
        print("Lenh khong hop le.")

# Cấu hình đọc Serial không chặn
poll_obj = uselect.poll()
poll_obj.register(sys.stdin, uselect.POLLIN)

print("===== FIRMWARE ROBOT HAND 5 SERVO =====")
print("He thong san sang.")

# 4. Vòng lặp chính quản lý thời gian độc lập
while True:
    # 4.1 Đọc lệnh Serial non-blocking
    poll_res = poll_obj.poll(0)
    if poll_res:
        cmd = sys.stdin.readline()
        process_command(cmd)
        
    # 4.2 Cập nhật thời gian và tự động dừng servo
    current_time = time.ticks_ms()
    
    for key, cfg in servos_config.items():
        st = servo_states[key]
        
        if st['state'] == 'CLOSING':
            # Nếu thời gian hiện tại - thời gian bắt đầu >= thời gian đóng cấu hình
            if time.ticks_diff(current_time, st['start_time']) >= cfg['close_time']:
                st['state'] = 'IDLE'
                set_pulse(cfg['channel'], cfg['stop_us'])
                print(f"[{key}] Hoan thanh DONG. Chuyen ve IDLE.")
                
        elif st['state'] == 'OPENING':
            # Nếu thời gian hiện tại - thời gian bắt đầu >= thời gian mở cấu hình
            if time.ticks_diff(current_time, st['start_time']) >= cfg['open_time']:
                st['state'] = 'IDLE'
                set_pulse(cfg['channel'], cfg['stop_us'])
                print(f"[{key}] Hoan thanh MO. Chuyen ve IDLE.")
    
    time.sleep_ms(5)  # Tránh chiếm dụng hoàn toàn CPU nhưng không gây trễ state machine