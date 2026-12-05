# Thiết kế bàn tay robot 5 ngón và điều khiển lực nắm thích nghi dựa trên phản hồi lực kết hợp mô phỏng chuyển động, lực cầm nắm

**Lớp học phần:** Đồ án chuyên ngành Cơ điện tử
**Mã lớp học phần:** EMA3148
**Giảng viên:** PGS. TS. Phạm Mạnh Thắng
**Trợ giảng:** KS. Nguyễn Quốc Trưởng
**Trường:** Đại học Công nghệ, ĐHQGHN

## Thành viên nhóm

| STT | Họ và tên | MSSV |
|---|---|---|
| 1 | Phạm Việt Hưng | 23021283 |
| 2 | Lê Quốc Bảo | 23021219 |
| 3 | Phùng Nam Anh | 23021215 |
| 4 | Nguyễn Hoàng Anh | 23021211 |

## 1. Giới thiệu dự án

Dự án xây dựng một **bàn tay robot 5 ngón dẫn động bằng dây kéo**, chi phí thấp, có khả năng **tự nắm vật với lực tỉ lệ theo khối lượng vật**:

1. Vật được đặt lên lòng bàn tay. Cảm biến lực FSR ở lòng bàn tay "cân" vật và chốt giá trị làm mốc `P_ref`.
2. Tổng lực đích `F = K · P_ref` được chia cho từng ngón theo trọng số.
3. Bốn ngón dài nắm trước, ngón cái nắm sau cùng để khóa vật.
4. Một bộ điều khiển PI 50 Hz duy trì lực ở mỗi đầu ngón.
5. Khi mở tay, các ngón được mở **tuần tự từng ngón** để tránh sụt áp nguồn.

Song song với phần cứng, nhóm xây dựng mô hình **Simscape Multibody** từ thiết kế SolidWorks để mô phỏng chuyển động, lực cầm nắm (vật dạng hộp và dạng trụ), và khảo sát, tinh chỉnh các bộ điều khiển lực **On/Off, Discrete PID, Filtered PID** trước khi triển khai lên phần cứng.

![Sơ đồ nguyên lý](Schematic/Schematic.png)

## 2. Các công nghệ và linh kiện sử dụng

### Phần cứng

| Linh kiện | SL | Vai trò |
|---|---|---|
| ESP32-WROOM | 1 | Vi điều khiển chính: ADC 12 bit, I2C, UART |
| PCA9685 (I2C `0x40`) | 1 | Tạo 16 kênh PWM 50 Hz cho servo |
| Servo MG996R quay liên tục | 5 | Kéo dây gập ngón tại gốc |
| Servo MG90 | 5 | Điều chỉnh đốt đầu ngón theo góc |
| Cảm biến lực FSR402 | 6 | 5 đầu ngón (phản hồi lực) + 1 lòng bàn tay (cân vật) |
| Công tắc hành trình | 5 | Phát hiện ngón đã mở hết |
| Nguồn ngoài cho servo | 1 | Tách khỏi nguồn ESP32, nối chung GND |

**Phân bổ chân** (theo firmware):

| Tín hiệu | Cái (G) | Trỏ (Y) | Giữa (R) | Áp út (B) | Út (O) | Lòng bàn tay |
|---|---|---|---|---|---|---|
| PCA9685 – MG996R | CH2 | CH0 | CH1 | CH4 | CH3 | – |
| PCA9685 – MG90 | CH10 | CH6 | CH9 | CH12 | CH11 | – |
| ADC FSR | GPIO36 | GPIO33 | GPIO32 | GPIO35 | GPIO34 | GPIO39 |
| Công tắc hành trình | GPIO13 | GPIO25 | GPIO26 | GPIO27 | GPIO14 | – |
| Điện trở chia áp FSR | 5 kΩ | 10 kΩ | 2 kΩ | 2 kΩ | 2 kΩ | 1 kΩ |

I2C: SDA = GPIO21, SCL = GPIO22.

> ⚠️ **Nguồn:** cấp servo bằng nguồn ngoài đủ dòng qua chân V+ của PCA9685, nối chung GND giữa nguồn servo, PCA9685 và ESP32. Không cấp servo trực tiếp từ ESP32.

### Phần mềm và thuật toán

- **Firmware:** C++ (Arduino) cho ESP32, thư viện *Adafruit PWM Servo Driver*. Firmware không dùng hàm chờ chặn (mọi tác vụ định thời bằng `millis()`). Mỗi ngón là một máy trạng thái `IDLE → GRASPING → GRASPED → OPENING`.
- **Lọc cảm biến:** EMA với α = 0,35.
- **Nắm thích nghi:**
  - Kích hoạt khi lực lòng bàn tay vượt 1000 counts, nhả khi xuống dưới 900 counts (có vùng trễ).
  - Lấy trung bình trong 500 ms để chốt `P_ref`.
  - Lực đích từng ngón: `F_i = clamp(w_i · K · P_ref, 200, 3500)`. Trọng số mặc định: ngón cái 0,12, các ngón còn lại 0,22.
- **Giữ lực:** PI 50 Hz (Kp = 0,25; Ki = 0,6; vùng chết 80 counts). Bộ PI chỉ tác động theo chiều đóng nên ngón không tự nhả vật.
- **Mở tay chống sụt áp:** mở lần lượt G → Y → R → B → O. Mỗi ngón khởi động mềm 150 ms, nghỉ 100 ms giữa hai ngón, lọc công tắc hành trình 30 ms.
- **Phần mềm giám sát `Remote.py`:** Python, Tkinter và pySerial. Dùng để điều khiển, đặt tham số, hiển thị lực theo thời gian thực và ghi CSV ở 10 Hz.
- **Mô phỏng:** MATLAB/Simulink R2025b với Simscape Multibody (25 vật rắn, 19 khớp quay). Mô hình nhập từ SolidWorks qua Simscape Multibody Link.

## 3. Cấu trúc thư mục

```
Robot-Hand/
├── Firmware/
│   └── RobotHand_ESP32_ino/RobotHand_ESP32_ino.ino   # Firmware cuối cùng (ESP32)
├── Softwware/
│   └── Remote.py                                     # Phần mềm điều khiển & ghi dữ liệu
├── Hardware_Robot_Hand_3D/                           # Thiết kế SolidWorks
│   ├── Bàn tay/        # Lòng bàn tay, khớp nối, đuôi ngón, cụm lắp Assem2
│   ├── Ngón chính/     # Ngón thường: Part1 – Part4, Assem1
│   └── Ngón cả/        # Ngón cái: p1 – p3, Assem1
├── Schematic/                                        # Sơ đồ mạch Proteus (.pdsprj, .png)
├── Simulation/
│   ├── robohand.slx, robohand.xml, robohand_DataFile.m   # Mô hình Simscape Multibody
│   ├── setup_robohand.m                              # Script cấu hình lò xo, giảm chấn, tay đòn
│   ├── *.STEP                                        # Hình học xuất từ SolidWorks
│   └── simulate algo & pid/
│       ├── +robot_hand/                              # Package MATLAB: FSR, motor, controller, benchmark PID
│       └── balanced_palm_grasp/                      # Mô hình cân rồi nắm (hộp/trụ) + kết quả CSV, hình
├── Test/
│   ├── Các file code test/      # Code thử nghiệm servo, cảm biến (giai đoạn phát triển)
│   ├── DATA/                    # Dữ liệu khảo sát lực trên bàn tay thật, ảnh giao diện
│   ├── FSR402_ERROR/            # Khảo sát cảm biến FSR402 ở hai mức tải 98 g và 250 g
│   └── ...                      # Firmware thử nghiệm các phiên bản trước
├── Video mô phỏng và thực nghiệm/   # Video chạy thực tế và mô phỏng
└── Bản kế hoạch Nhóm 1.docx
```

## 4. Hướng dẫn sử dụng

### 4.1. Nạp firmware

1. Mở [`Firmware/RobotHand_ESP32_ino/RobotHand_ESP32_ino.ino`](Firmware/RobotHand_ESP32_ino/RobotHand_ESP32_ino.ino) bằng Arduino IDE.
2. Cài board **ESP32** (Espressif) và thư viện **Adafruit PWM Servo Driver Library**.
3. Chọn board *ESP32 Dev Module* và đúng cổng COM, rồi nạp.
4. Có thể thử nhanh bằng Serial Monitor ở **115200 baud**, line ending `Newline`.

### 4.2. Chạy phần mềm giám sát

```bash
pip install pyserial
python Softwware/Remote.py
```

Chọn cổng COM, bấm **Kết nối**, sau đó điều khiển từng ngón hoặc bật chế độ tự động. Bật **ghi CSV** để lưu dữ liệu. File CSV gồm các cột: thời gian, lực lòng bàn tay, mốc, tổng lực, 5 lực đầu ngón, 5 lực đích, 5 trạng thái công tắc.

### 4.3. Bộ lệnh nối tiếp

| Lệnh | Chức năng |
|---|---|
| `GC` `YC` `RC` `BC` `OC` | Gập ngón tương ứng tới lực đích / ngưỡng thủ công |
| `GO` … / `GS` … | Mở / dừng ngón tương ứng |
| `ALLC` / `ALLO` / `ALLS` | Gập cả bàn tay / mở tuần tự / dừng khẩn cấp |
| `AUTO 1` / `AUTO 0` | Bật / tắt nắm tự động theo lực lòng bàn tay |
| `FSRSTOP 1` / `FSRSTOP 0` | Bật / tắt dừng và giữ lực theo FSR |
| `K x` | Đặt hệ số khuếch đại K |
| `THR n` | Đặt ngưỡng dừng thủ công (mặc định 1500 counts) |
| `W wG wY wR wB wO` | Đặt 5 trọng số lực (tự chuẩn hóa tổng = 1) |
| `GA90`, `ALLA90` | Đặt góc servo đầu ngón cho một ngón / cả bàn tay |

Firmware gửi gói `DATA,...` gồm 24 trường mỗi 100 ms, còn thông báo sự kiện có tiền tố `MSG:`.

### 4.4. Chạy mô phỏng

1. Mở MATLAB (khuyến nghị R2025b, cần Simscape và Simscape Multibody), chuyển thư mục làm việc tới `Simulation/`.
2. Chạy `setup_robohand` để mở `robohand.slx` và áp tham số khớp (K = 0,003 N·m/°, c = 0,001 N·m/(°/s)).
3. Chỉnh lực kéo `DayKeo_Ngon_X` / `Keo_Ca_Ban_Tay` để quan sát ngón gập trong Mechanics Explorer.
4. Mô hình cân vật rồi cầm nắm nằm trong `Simulation/simulate algo & pid/balanced_palm_grasp/`, gồm `balanced_palm_box.slx` và `balanced_palm_cylinder.slx`. Kết quả đã chạy sẵn ở các file `*.csv` và `*.png` cùng thư mục.

> Lưu ý: các hàm benchmark PID trong `+robot_hand/` cần các mô hình gốc trong thư mục `simulation_results/`. Thư mục này được sinh ra trong quá trình chạy và chưa được đưa lên repo.

## 5. Kết quả chính

**Thực nghiệm trên bàn tay thật** ([dữ liệu](Test/DATA/Kh%E1%BA%A3o%20s%C3%A1t%20l%E1%BB%B1c.csv)):
- Firmware hoàn thành chuỗi cân, chốt mốc, nắm và giữ vật. Bàn tay giữ vật ổn định trong 22,4 s với hệ số biến thiên tổng lực **2,6%**.
- Lực giữ vượt tổng lực đích khoảng **3,8 lần**, vì bộ PI một chiều không nhả được lực thừa. Ngón giữa dao động với chu kỳ khoảng 0,57 s.

**Khảo sát FSR402** ([chi tiết](Test/FSR402_ERROR/README.md)): hai mức tải 98 g và 250 g cho hai vùng ADC tách biệt hoàn toàn.

**Mô phỏng:**
- Góc khớp Simscape khớp nghiệm giải tích với sai số dưới **0,02°**.
- Mô hình cân rồi nắm ước lượng khối lượng vật 200 g với sai số dưới 0,05 g.
- Filtered PID `[Kp; Ki; Kd] = [12; 12; 0,1]` giảm **25 – 45%** sai số tích phân so với On/Off và bám lực đích 1,80 – 2,02 N.
- Khi xoay cổ tay, bàn tay giữ được vật hộp ở ±35°. Vật trụ ở ±45° vẫn còn trượt 24,7 mm.

| Vật hộp | Vật trụ |
|---|---|
| ![box](Simulation/simulate%20algo%20%26%20pid/balanced_palm_grasp/box_balanced_grasp.png) | ![cyl](Simulation/simulate%20algo%20%26%20pid/balanced_palm_grasp/cylinder_balanced_grasp.png) |

## 6. Video

- [Chạy thực tế](Video%20m%C3%B4%20ph%E1%BB%8Fng%20v%C3%A0%20th%E1%BB%B1c%20nghi%E1%BB%87m/Chay%20thuc%20te.mp4)
- [Mô phỏng nắm vật hộp](Video%20m%C3%B4%20ph%E1%BB%8Fng%20v%C3%A0%20th%E1%BB%B1c%20nghi%E1%BB%87m/chay%20mo%20phong%20hop.mp4)
- [Mô phỏng nắm vật trụ](Video%20m%C3%B4%20ph%E1%BB%8Fng%20v%C3%A0%20th%E1%BB%B1c%20nghi%E1%BB%87m/chay%20mo%20phong%20tru.mp4)

## 7. Hạn chế và hướng phát triển

- Servo MG996R quay liên tục chưa có phản hồi góc. Cần thêm encoder hoặc biến trở để chạy bộ Filtered PID đã tinh chỉnh trên phần cứng và điều khiển lực hai chiều.
- Cần hiệu chuẩn FSR theo từng kênh với nhiều mức tải, có chu trình tăng và giảm tải.
- Cần tăng trọng số lực của ngón cái: cả mô phỏng và thực nghiệm đều cho thấy ngón cái chịu phần lực lớn nhất.
- Trạng thái `GRASPING` chưa có giới hạn thời gian.
