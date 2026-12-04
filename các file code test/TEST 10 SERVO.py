import sys
import uselect
import time
from machine import Pin, I2C
from micropython_pca9685 import PCA9685

# 1. Khởi tạo I2C và PCA9685
i2c = I2C(0, scl=Pin(22), sda=Pin(21), freq=400000)
pca = PCA9685(i2c)
pca.frequency = 50
time.sleep_ms(10)

def set_pulse(channel, us):
    duty = int(us * 65535 / 20000)
    pca.channels[channel].duty_cycle = duty

# ==========================================
# CẤU HÌNH SERVO MG996R (GỐC NGÓN TAY - 360 ĐỘ)
# ==========================================
servos_config = {
    'Y': {'channel': 0, 'close_us': 850, 'stop_us': 1650, 'open_us': 2500, 'close_time': 2000, 'open_time': 1500},
    'R': {'channel': 1, 'close_us': 2100, 'stop_us': 1700, 'open_us': 1225, 'close_time': 2000,  'open_time':2000},
    'G': {'channel': 2, 'close_us': 1300, 'stop_us': 1700, 'open_us': 2200, 'close_time': 1000, 'open_time': 200},
    'O': {'channel': 3, 'close_us': 2500, 'stop_us': 1700, 'open_us': 700, 'close_time': 2000,  'open_time': 1500},
    'B': {'channel': 4, 'close_us': 2300, 'stop_us': 1700, 'open_us': 800, 'close_time': 3000, 'open_time': 2000}
}

# ==========================================
# CẤU HÌNH SERVO MG90 (ĐẦU NGÓN TAY - 180 ĐỘ)
# ==========================================
mg90_channels = {'Y': 6, 'R': 9, 'G': 10, 'O': 11, 'B': 12}

# --- THÔNG SỐ ĐIỀU CHỈNH ĐỘ MƯỢT ---
MG90_STEP_US = 6
MG90_DELAY_MS = 3

# State Machine cho Gốc
servo_states = {}
for key, cfg in servos_config.items():
    servo_states[key] = {'state': 'IDLE', 'start_time': 0}
    set_pulse(cfg['channel'], cfg['stop_us'])

# State Machine cho Đầu ngón (Nội suy theo US thay vì Góc)
mg90_states = {}
for key, ch in mg90_channels.items():
    start_us = 500 + int((90 / 180.0) * 2000) # Khởi động ở 1500us (90 độ)
    set_pulse(ch, start_us)
    mg90_states[key] = {
        'current_us': start_us, 
        'target_us': start_us, 
        'last_update': 0
    }

# ==========================================
# XỬ LÝ LỆNH TỪ SERIAL
# ==========================================
def command_servo(key, action):
    cfg = servos_config[key]
    st = servo_states[key]
    
    if action == 'C':
        st['state'] = 'CLOSING'
        st['start_time'] = time.ticks_ms()
        set_pulse(cfg['channel'], cfg['close_us'])
    elif action == 'O':
        st['state'] = 'OPENING'
        st['start_time'] = time.ticks_ms()
        set_pulse(cfg['channel'], cfg['open_us'])
    elif action == 'S':
        st['state'] = 'IDLE'
        set_pulse(cfg['channel'], cfg['stop_us'])

def process_command(cmd):
    cmd = cmd.strip().upper()
    if not cmd: return
    
    if cmd == 'ALLC':
        for k in servos_config: command_servo(k, 'C')
    elif cmd == 'ALLO':
        for k in servos_config: command_servo(k, 'O')
    elif cmd == 'ALLS':
        for k in servos_config: command_servo(k, 'S')
        
    elif cmd.startswith('ALLA'):
        try:
            target = int(cmd[4:])
            # Giới hạn góc từ 70 đến 110
            if target < 70: target = 70
            if target > 110: target = 110
            
            # Chuyển đổi Góc mục tiêu thành Xung micro-giây mục tiêu
            target_us = 500 + int((target / 180.0) * 2000)
            for k in mg90_channels:
                mg90_states[k]['target_us'] = target_us
        except ValueError:
            pass
            
    elif cmd == 'STATUS':
        pass
        
    else:
        if len(cmd) >= 3 and cmd[1] == 'A':
            key = cmd[0]
            if key in mg90_channels:
                try:
                    target = int(cmd[2:])
                    # Giới hạn góc từ 70 đến 110
                    if target < 70: target = 70
                    if target > 110: target = 110
                    
                    target_us = 500 + int((target / 180.0) * 2000)
                    mg90_states[key]['target_us'] = target_us
                except ValueError:
                    pass
        elif len(cmd) == 2:
            key, action = cmd[0], cmd[1]
            if key in servos_config and action in ('C', 'O', 'S'):
                command_servo(key, action)

poll_obj = uselect.poll()
poll_obj.register(sys.stdin, uselect.POLLIN)

print("===== FIRMWARE ROBOT HAND (MG90 LIMITED 70-110) =====")
print("Hệ thống sẵn sàng.")

while True:
    current_time = time.ticks_ms()

    # 1. Đọc lệnh
    if poll_obj.poll(0):
        cmd = sys.stdin.readline()
        process_command(cmd)
        
    # 2. Xử lý Gốc ngón (MG996R)
    for key, cfg in servos_config.items():
        st = servo_states[key]
        if st['state'] == 'CLOSING':
            if time.ticks_diff(current_time, st['start_time']) >= cfg['close_time']:
                st['state'] = 'IDLE'
                set_pulse(cfg['channel'], cfg['stop_us'])
        elif st['state'] == 'OPENING':
            if time.ticks_diff(current_time, st['start_time']) >= cfg['open_time']:
                st['state'] = 'IDLE'
                set_pulse(cfg['channel'], cfg['stop_us'])
                
    # 3. Quét cực mịn cho Đầu ngón (Nội suy theo độ phân giải phần cứng ~5us)
    for key, ch in mg90_channels.items():
        st = mg90_states[key]
        if st['current_us'] != st['target_us']:
            if time.ticks_diff(current_time, st['last_update']) >= MG90_DELAY_MS:
                # Tính khoảng cách đến đích
                diff = st['target_us'] - st['current_us']
                
                # Nếu khoảng cách còn lại nhỏ hơn 1 bước nhảy, chốt thẳng vào đích
                if abs(diff) <= MG90_STEP_US:
                    st['current_us'] = st['target_us']
                else:
                    # Nếu chưa tới đích, cộng hoặc trừ theo bước
                    st['current_us'] += MG90_STEP_US if diff > 0 else -MG90_STEP_US
                
                set_pulse(ch, st['current_us'])
                st['last_update'] = current_time
    
    time.sleep_ms(2)