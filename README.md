# Three-Phase Variable Frequency Drive (VFD) 

### 1. Giới thiệu
Đề tài tập trung vào **thiết kế và nghiên cứu biến tần điều khiển động cơ không đồng bộ ba pha** dựa trên nền tảng vi điều khiển **dsPIC30F4011**.  
Hệ thống sử dụng **thuật toán điều khiển V/F kết hợp bộ điều khiển PI**, nhằm nghiên cứu khả năng điều khiển tốc độ động cơ trong các điều kiện tải (đặc biệt là tải có quán tính) và đánh giá đáp ứng theo thời gian thực.

Khác với các biến tần thương mại hoàn chỉnh, đề tài được xây dựng theo hướng **nghiên cứu – phát triển**, cho phép tiếp cận sâu vào cả ba khía cạnh:
- Thiết kế phần cứng công suất (chỉnh lưu → DC-link → nghịch lưu 3 pha)
- Lập trình điều khiển nhúng (SPWM, V/F, PI, phản hồi encoder)
- Phân tích và đánh giá thuật toán điều khiển dựa trên dữ liệu thực nghiệm

Mục tiêu của đề tài không nhằm thay thế sản phẩm thương mại, mà hướng tới xây dựng một nền tảng biến tần linh hoạt, phục vụ **học tập – nghiên cứu – mở rộng thuật toán** trong tương lai.

---

### 2. Mục tiêu nghiên cứu
Đề tài được thực hiện với các mục tiêu chính:

- Xây dựng mô hình biến tần điều khiển động cơ KĐB 3 pha theo cấu trúc phần cứng rời: chỉnh lưu, DC-link và nghịch lưu sử dụng IPM (Intelligent Power Module).
- Triển khai thuật toán **V/F + PI** trên **dsPIC30F4011** để đánh giá khả năng điều khiển tốc độ trong nhiều chế độ vận hành.
- Nghiên cứu giải pháp **cách ly điều khiển – công suất** (cách ly tín hiệu và cách ly nguồn) nhằm tăng an toàn và độ ổn định.
- Xây dựng giao diện **HMI và SCADA** cho phép:
  - Thiết lập nhiều cấp tốc độ (có cả chiều thuận/nghịch)
  - Điều chỉnh thời gian giữ mỗi cấp tốc độ
  - Chọn chế độ chạy đơn lẻ / lặp lại
  - Giám sát và ghi nhận dữ liệu vận hành theo thời gian thực
- Thu thập – phân tích dữ liệu thực nghiệm (tốc độ, đáp ứng, tín hiệu điều khiển) làm cơ sở đánh giá thuật toán và đề xuất hướng phát triển.

---

### 3. Tổng quan hệ thống
#### 3.1 Sơ đồ khối
<img width="926" height="517" alt="vfd_block_diagram" src="https://github.com/user-attachments/assets/5c043be6-bcf9-467e-8480-a9913354a39c" />

#### 3.2 Luồng hoạt động 
- AC 220V → chỉnh lưu cầu diode → DC-link (tụ lọc) → IPM nghịch lưu 3 pha
- dsPIC30F4011 tạo SPWM theo luật V/F
- Encoder cung cấp phản hồi tốc độ → PI hiệu chỉnh để bám tốc độ đặt
- UART giao tiếp HMI/SCADA: đặt tốc độ, đặt thời gian, giám sát waveform và log dữ liệu
#### 3.3 Lưu đồ giải thuật 
![98c601c1552eda70833f](https://github.com/user-attachments/assets/0744072a-4822-49f6-b0f5-48a26af3941f)

---

### 4. Tính năng
- Điều khiển tốc độ động cơ KĐB 3 pha theo **V/F kết hợp PI**
- Hỗ trợ chiều thuận / nghịch (setpoint có dấu, hiển thị được ±rpm)
- Nhận lệnh chuỗi tốc độ nhiều cấp từ HMI (tối đa 6 cấp)
- (Đang hoàn thiện) nhận thời gian giữ mỗi cấp từ HMI
- Hiển thị/giám sát:
  - HMI: gauge, waveform, giá trị set/actual
  - SCADA: waveform + datalog lưu file (Excel/CSV)

---

### 5. Thuật toán điều khiển 
- **V/F control:** giữ tỉ số điện áp/tần số gần hằng số để đảm bảo từ thông
- **PI control:** bù sai số tốc độ dựa trên phản hồi encoder  
- Cơ chế PI hiện tại sử dụng **2 vùng tham số (FAR/NEAR)** với mục tiêu :
  - tăng tốc nhanh khi sai số lớn
  - giảm overshoot/dao động khi gần setpoint

> Chi tiết triển khai nằm trong `firmware/.../MAIN.c` (Timer, PWM, QEI, PI).

---

### 6. Demo & kết quả
- HMI: xem trong `hmi/`
- SCADA: xem trong `scada/`
- Waveform và ảnh thực nghiệm: xem trong `results/`


