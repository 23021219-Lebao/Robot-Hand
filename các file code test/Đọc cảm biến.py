from machine import Pin, ADC
import time

fsr = ADC(Pin(32))
fsr.atten(ADC.ATTN_11DB)
fsr.width(ADC.WIDTH_12BIT)

# --- THÔNG SỐ TINH CHỈNH ĐỘ NHẠY ---
# Giá trị ADC tối thiểu để được tính là có lực nhấn (lọc nhiễu)
MIN_THRESHOLD = 150  
# Giá trị ADC tối đa khi ấn mạnh nhất (tùy thuộc vào tay bạn, có thể tự đo để sửa lại)
MAX_ADC = 4000      

def map_value(x, in_min, in_max, out_min, out_max):
    # Hàm ánh xạ giá trị giống hàm map() của Arduino
    result = (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min
    if result < out_min: return out_min
    if result > out_max: return out_max
    return int(result)

while True:
    adc_value = fsr.read()
    
    if adc_value > MIN_THRESHOLD:
        # Quy đổi giá trị ADC sang dải 0-100%
        force_percent = map_value(adc_value, MIN_THRESHOLD, MAX_ADC, 0, 100)
        print("ADC thô:", adc_value, " | Lực nhấn:", force_percent, "%")
    else:
        # Bỏ qua các giá trị rung động nhỏ
        print("Không chạm (ADC:", adc_value, ")")
        
    time.sleep(0.1)