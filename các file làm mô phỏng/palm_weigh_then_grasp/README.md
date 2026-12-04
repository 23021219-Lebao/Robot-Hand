# Mô phỏng Cân lòng bàn tay trước khi Cầm nắm (`palm_weigh_then_grasp`)

Thư mục này chứa kết quả mô phỏng kịch bản **đặt vật lên cảm biến FSR lòng bàn tay để cân khối lượng trước, sau đó mới đóng ngón tay cầm nắm** (tạo bởi `run_palm_weigh_grasp.m`, `+robot_hand/palm_weighing.m` và `+robot_hand/grasp_palm_report.m`).

## 1. Cấu hình & Mốc thời gian mô phỏng
- **Khối lượng vật mẫu (`g.mass`):** `200 g` (`0.200 kg`, trọng lượng chuẩn `1.962 N` với `g = 9.81 m/s²`), hướng trọng lực `up = [0 0 -1]` ép vật lên mặt cảm biến lòng bàn tay (`155 × 160 × 4 mm`).
- **Chu kỳ lấy mẫu FSR (`cfg.fsrPeriod`):** `0.01 s` (`100 Hz`).
- **Mốc thời gian:**
  - `0.05 s` (`unlockTime`): Thả vật lên lòng bàn tay.
  - `0.30 – 1.25 s`: Cửa sổ cân ổn định trên lòng bàn tay (`palm_weighing.m` kiểm tra lực lọc IIR hệ số `0.15` nằm trong ±25% giá trị kỳ vọng trong ≥ `0.20 s`).
  - `1.25 s` (`closeTime`): Kích hoạt đóng các ngón tay (sau khi đã đo trung bình trên cửa sổ `[1.00, 1.24] s`).
  - `3.00 – 4.00 s` (`holdTime` → `openTime`): Giai đoạn giữ vật ổn định (`1.0 s`).
  - `4.00 – 4.40 s` (`openTime` → `stopTime`): Mở tay thả vật.

## 2. Tóm tắt kết quả kiểm tra tính toán

| Chỉ số | Box (Hộp) | Cylinder (Trụ) | Ghi chú |
|---|---:|---:|---|
| Lực lòng bàn tay trước khi đóng `[1.00, 1.24] s` | `1.9620 N` | `1.9620 N` | Khớp trọng lượng `0.200 × 9.81 = 1.962 N` |
| Khối lượng ước lượng (`1000 × F / 9.81`) | `200.00 g` | `200.00 g` | Sai số `< 0.001 g` |
| ADC lòng bàn tay trước khi đóng | `1647` | `1647` | ADC 12-bit (`0–4095`) |
| Lực đầu ngón tay lớn nhất trước khi đóng | `0 N` | `0 N` | Cân hoàn toàn độc lập trên lòng bàn tay |
| Lực lòng bàn tay tại `t = 3.0 s` | `1.4066 N` (`19.54%`) | `2.2514 N` (`27.37%`) | `PalmAtHoldStart_N` |
| Lực lòng bàn tay TB khi giữ `[3.0, 4.0] s` | `1.3494 N` (`19.99%`) | `2.0710 N` (`27.17%`) | Tích phân `trapz` trên `[3.0, 4.0] s` |
| Tổng lực 5 đầu ngón tay TB khi giữ | `5.4022 N` (`80.01%`) | `5.5509 N` (`72.83%`) | Ngón cái đóng góp lớn nhất (`35.26%` / `27.16%`) |
| Số đầu ngón tiếp xúc (`> 0.3 N` tại `3.0 s`) | `4` | `4` | Ngón út (`Little`) tiếp xúc rất nhỏ (`< 0.08 N`) |
| Độ trượt trong giai đoạn giữ (`HoldSlip_mm`) | `3.41 mm` | `4.63 mm` | Chênh lệch vị trí lớn nhất so với `t = 3.0 s` |

> **Lưu ý về giá trị đỉnh (`PeakGraspForce_N`):** Trong `grasp_force_distribution.csv`, giá trị đỉnh được lấy trên lưới thời gian gốc của solver Simulink (`g.step = 0.002 s`), nên có thể cao hơn nhẹ so với giá trị lấy mẫu lại mỗi `0.01 s` trong `*_six_sensor_timeseries.csv` (ví dụ đỉnh xung va chạm thoáng qua của `Index` hoặc `Palm` trong giai đoạn đóng tay `1.25–3.00 s`).

## 3. Danh sách tệp trong thư mục
- `robot_can_hop.slx`, `robot_can_tru.slx`: Mô hình Simulink cho vật hộp và vật trụ.
- `box_run.mat`, `cylinder_run.mat`: Dữ liệu mô phỏng đầy đủ (`graspRun`, `g`).
- `box_six_sensor_timeseries.csv`, `cylinder_six_sensor_timeseries.csv`: Chuỗi thời gian lực 5 ngón + lòng bàn tay và `Palm_ADC` ở chu kỳ `0.01 s` (`0.00–4.40 s`, 441 mẫu).
- `palm_weigh_grasp_summary.csv`: Bảng tổng hợp pha cân trước khi nắm và thông số giữ vật.
- `grasp_palm_summary.csv`: Bảng tóm tắt lực và ADC lòng bàn tay so với tổng 5 đầu ngón.
- `grasp_force_distribution.csv`: Phân bố lực và tỷ lệ phần trăm đóng góp của từng cảm biến (`Thumb`, `Index`, `Middle`, `Ring`, `Little`, `Palm`).
- `grasp_force_with_palm.png`: Đồ thị lực 6 cảm biến và tín hiệu ADC lòng bàn tay theo thời gian.
