import sys
import uselect
import time
from machine import Pin, I2C, ADC
from micropython_pca9685 import PCA9685

# ==========================================
# HÀM NỘI SUY TÍNH TOÁN NGƯỠNG LỰC
# ==========================================
def map_val(x, in_min, in_max, out_min, out_max):
    # Đảm bảo giá trị x không vượt quá giới hạn thiết lập
    x = max(in_min, min(x, in_max))
    return int((x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min)

# ==========================================
# KHỞI TẠO I2C VÀ PCA9685
# ==========================================
i2c = I2C(0, scl=Pin(22), sda=Pin(21), freq=400000)
pca = PCA9685(i2c)
pca.frequency = 50
time.sleep_ms(10)

def set_pulse(channel, us):
    duty = int(us * 65535 / 20000)
    pca.channels[channel].duty_cycle = duty

# ==========================================
# KHỞI TẠO CẢM BIẾN LỰC FSR402
# ==========================================
# 1. Cảm biến lòng bàn tay (Đánh thức hệ thống)
PALM_FSR_PIN = 39 
palm_adc = ADC(Pin(PALM_FSR_PIN))
palm_adc.atten(ADC.ATTN_11DB)   
palm_adc.width(ADC.WIDTH_12BIT)

# Ngưỡng tối thiểu để bàn tay nhận diện có vật đặt vào
PALM_ACTIVATION_THRESHOLD = 300 

# 2. Cảm biến đầu ngón tay
fsr_pins = {'Y': 33, 'R': 32, 'G': 36, 'O': 34, 'B': 35}
adc_sensors = {}
for key, pin_num in fsr_pins.items():
    adc = ADC(Pin(pin_num))
    adc.atten(ADC.ATTN_11DB)   
    adc.width(ADC.WIDTH_12BIT) 
    adc_sensors[key] = adc

# ==========================================
# KHỞI TẠO CÔNG TẮC HÀNH TRÌNH (MỞ RA)
# ==========================================
limit_pins = {'Y': 25, 'R': 26, 'G': 27, 'O': 14, 'B': 13}
limit_switches = {}
for key, pin_num in limit_pins.items():
    limit_switches[key] = Pin(pin_num, Pin.IN, Pin.PULL_UP)

# ==========================================
# CẤU HÌNH SERVO MG996R (GỐC NGÓN TAY)
# ==========================================
servos_config = {
    'Y': {'channel': 0, 'close_us': 850, 'stop_us': 1650, 'open_us': 2700, 'close_time': 2000, 'open_time': 1500},
    'R': {'channel': 1, 'close_us': 2100, 'stop_us': 1600, 'open_us': 1225, 'close_time': 2200, 'open_time': 1700},
    'G': {'channel': 2, 'close_us': 1400, 'stop_us': 1600, 'open_us': 2300, 'close_time': 3000, 'open_time': 1000},
    'O': {'channel': 3, 'close_us': 2500, 'stop_us': 1700, 'open_us': 700, 'close_time': 2000, 'open_time': 1500},
    'B': {'channel': 4, 'close_us': 2600, 'stop_us': 1700, 'open_us': 600, 'close_time': 2000, 'open_time': 1500}
}

# ==========================================
# CẤU HÌNH SERVO MG90 (ĐẦU NGÓN TAY)
# ==========================================
mg90_channels = {'Y': 6, 'R': 9, 'G': 10, 'O': 11, 'B': 12}
MG90_STEP_US = 6
MG90_DELAY_MS = 3

servo_states = {}
for key, cfg in servos_config.items():
    servo_states[key] = {'state': 'IDLE', 'start_time': 0}
    set_pulse(cfg['channel'], cfg['stop_us'])

mg90_states = {}
for key, ch in mg90_channels.items():
    start_us = 500 + int((90 / 180.0) * 2000)
    set_pulse(ch, start_us)
    mg90_states[key] = {'current_us': start_us, 'target_us': start_us, 'last_update': 0}

# ==========================================
# XỬ LÝ LỆNH TỪ SERIAL
# ==========================================
def command_servo(key, action):
    cfg = servos_config[key]
    st = servo_states[key]
    
    if action == 'C':
        st['state'] = 'GRASPING'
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
            # Giới hạn góc của MG90 từ 70 đến 110
            if target < 70: target = 70
            if target > 110: target = 110
            target_us = 500 + int((target / 180.0) * 2000)
            for k in mg90_channels:
                mg90_states[k]['target_us'] = target_us
        except ValueError: pass
            
    elif cmd == 'STATUS':
        palm_f = palm_adc.read()
        print(f"\n--- Lực Lòng Bàn Tay: {palm_f} (Ngưỡng đánh thức: {PALM_ACTIVATION_THRESHOLD}) ---")
        for k, st in servo_states.items():
            force = adc_sensors[k].read()
            limit = "CHẠM" if limit_switches[k].value() == 0 else "KHÔNG"
            print(f"Gốc {k}: {st['state']} | Lực ngón: {force} | C.Tắc: {limit}")
        print("----------------------------------------------------------\n")
        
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
                except ValueError: pass
        elif len(cmd) == 2:
            key, action = cmd[0], cmd[1]
            if key in servos_config and action in ('C', 'O', 'S'):
                command_servo(key, action)

poll_obj = uselect.poll()
poll_obj.register(sys.stdin, uselect.POLLIN)

print("===== FIRMWARE ROBOT HAND (SMART GRASP V2.0) =====")
print("Hệ thống đang ngủ. Hãy đặt vật lên lòng bàn tay để kích hoạt...")

# Ngưỡng mặc định đề phòng trường hợp bạn gõ lệnh đóng tay thủ công bằng máy tính
dynamic_threshold = 1500 

while True:
    current_time = time.ticks_ms()

    # 1. Đọc lệnh từ Serial
    if poll_obj.poll(0):
        cmd = sys.stdin.readline()
        process_command(cmd)
        
    # 2. KIỂM TRA LỰC LÒNG BÀN TAY (AUTO-WAKEUP & TÍNH TOÁN NGƯỠNG ĐỘNG)
    palm_force = palm_adc.read()
    
    if palm_force > PALM_ACTIVATION_THRESHOLD:
        # Chuyển đổi lực lòng bàn tay sang dải lực bóp mong muốn. 
        # (Vật nhẹ -> bóp ngưỡng 1500. Vật cực nặng (4000) -> bóp ngưỡng 3500)
        dynamic_threshold = map_val(palm_force, PALM_ACTIVATION_THRESHOLD, 4000, 1500, 3500)
        
        # Đánh thức các ngón tay đang ngủ
        for key, cfg in servos_config.items():
            if servo_states[key]['state'] == 'IDLE':
                servo_states[key]['state'] = 'GRASPING'
                servo_states[key]['start_time'] = current_time
                set_pulse(cfg['channel'], cfg['close_us'])
                print(f"[{key}] ĐÃ BỊ ĐÁNH THỨC! Ngưỡng cần đạt: {dynamic_threshold}")
        
    # 3. XỬ LÝ LOGIC GỐC NGÓN TAY (MG996R)
    for key, cfg in servos_config.items():
        st = servo_states[key]
        state = st['state']
        
        if state == 'GRASPING':
            # So sánh lực đầu ngón với ngưỡng bóp thông minh đã tính
            if adc_sensors[key].read() >= dynamic_threshold:
                st['state'] = 'GRASPED'
                set_pulse(cfg['channel'], cfg['stop_us'])
                print(f"[{key}] ĐÃ NẮM CHẶT.")
                
            # Nếu chạy hết thời gian đóng mà lực vẫn chưa đủ -> Hụt vật
            elif time.ticks_diff(current_time, st['start_time']) >= cfg['close_time']:
                st['state'] = 'RETRY_OPENING'
                st['start_time'] = current_time
                set_pulse(cfg['channel'], cfg['open_us'])
                print(f"[{key}] NẮM HỤT. MỞ RA THỬ LẠI...")

        elif state == 'RETRY_OPENING':
            # Chạm công tắc hành trình -> đóng tay thử lại
            if limit_switches[key].value() == 0:
                st['state'] = 'GRASPING'
                st['start_time'] = current_time
                set_pulse(cfg['channel'], cfg['close_us'])
                print(f"[{key}] ĐÃ MỞ HẾT. ĐÓNG LẠI THỬ TIẾP...")
            # Backup: Timeout quá giờ mà công tắc không nhảy
            elif time.ticks_diff(current_time, st['start_time']) >= cfg['open_time'] + 2000:
                st['state'] = 'GRASPING'
                st['start_time'] = current_time
                set_pulse(cfg['channel'], cfg['close_us'])

        elif state == 'OPENING':
            # Lệnh mở tay hoàn toàn -> chạm công tắc thì chìm vào giấc ngủ (IDLE)
            if limit_switches[key].value() == 0:
                st['state'] = 'IDLE' 
                set_pulse(cfg['channel'], cfg['stop_us'])
                print(f"[{key}] ĐÃ MỞ HOÀN TOÀN VÀ ĐANG NGỦ CHỜ VẬT.")
            # Backup: Timeout an toàn
            elif time.ticks_diff(current_time, st['start_time']) >= cfg['open_time'] + 2000:
                st['state'] = 'IDLE'
                set_pulse(cfg['channel'], cfg['stop_us'])
                print(f"[{key}] Dừng an toàn và ngủ (Quá timeout).")
                
    # 4. QUÉT MỊN ĐẦU NGÓN TAY (MG90)
    for key, ch in mg90_channels.items():
        st = mg90_states[key]
        if st['current_us'] != st['target_us']:
            if time.ticks_diff(current_time, st['last_update']) >= MG90_DELAY_MS:
                diff = st['target_us'] - st['current_us']
                if abs(diff) <= MG90_STEP_US:
                    st['current_us'] = st['target_us']
                else:
                    st['current_us'] += MG90_STEP_US if diff > 0 else -MG90_STEP_US
                set_pulse(ch, st['current_us'])
                st['last_update'] = current_time
    
    time.sleep_ms(1)