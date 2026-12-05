
from machine import ADC, Pin
from time import sleep

fsr = ADC(Pin(34))
fsr.atten(ADC.ATTN_11DB)
fsr.width(ADC.WIDTH_12BIT)

# He so loc: cang nho, gia tri thay doi cang cham
alpha = 0.05

adc_filtered = 0

while True:
    adc_raw = fsr.read()

    # Loc tin hieu ADC
    adc_filtered = alpha * adc_raw + (1 - alpha) * adc_filtered

    print("ADC goc:", adc_raw,
          "| ADC da loc:", int(adc_filtered))

    sleep(0.1)
