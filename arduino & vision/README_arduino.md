# Robot Arm 4 DOF – Arduino + Camera (chạy trên robot thật)

Hệ thống chia việc như sau:
- **Laptop:** chạy `camera_detect_color_code_robot.py`, tức file nhận diện màu gốc `camera_detect_color_code.py` giữ nguyên, chỉ thêm phần gửi lệnh. File này tìm tâm khối màu (pixel) rồi gửi `V <MÀU> <cx> <cy>` qua cáp USB.
- **Arduino Mega 2560:** đổi pixel sang tọa độ robot bằng homography, tự giải IK atan2, kiểm tra giới hạn, nội suy quintic và đoạn thẳng Descartes, rồi điều khiển 5 servo MG996R qua mạch PCA9685.

```
arduino/
├── robot_arm_arduino/robot_arm_arduino.ino   firmware nạp vào Mega 2560
├── vision/camera_detect_color_code_robot.py  file nhận diện màu của bạn + phần gửi lệnh cho Arduino
├── vision/vision_pick_place.py               (tùy chọn) bản nhận diện đầy đủ hơn, có kiểm tra góc xoay khối
└── README_arduino.md                         hướng dẫn này
```

Firmware là bản port C++ của các file MATLAB trong `kinematics`:
- `robot_arm_fk_fast` → `fk()`
- `robot_arm_ik` → `ik()`
- `robot_arm_q_ok` → `qOk()`
- logic quỹ đạo của `robot_arm_pick_place_demo`

Mình đã kiểm tra: quỹ đạo firmware trùng bản MATLAB tới 0.0001°.

## 1. Đấu dây (theo sơ đồ `RobotArm_4DOF.SchDoc`)

| Từ | Đến |
|---|---|
| Mega D20 (SDA) | PCA9685 SDA |
| Mega D21 (SCL) | PCA9685 SCL |
| Mega D8 | PCA9685 OE (LOW = có xung, HIGH = tắt toàn bộ servo) |
| Mega 5V | PCA9685 VCC (nguồn logic) |
| Mega GND | PCA9685 GND, và GND (COM) của nguồn tổ ong |
| Nguồn tổ ong +V → cầu chì 10 A | PCA9685 V+ (cầu đấu xanh) |
| PCA CH0 / CH1 / CH2 / CH3 / CH4 | M1 đế (q1) / M2 vai chính (q2) / M3 vai phụ, kéo khuỷu (q3) / M4 cổ tay (q4) / M5 kẹp (g) |
| Laptop USB | Mega USB |
| Webcam USB | Laptop |

**Nguồn:**
- Chỉnh V-ADJ của nguồn tổ ong về **5.0–5.5 V** bằng đồng hồ VOM trước khi cắm servo.
- **Không** nối +5V_SERVO vào chân 5V của Mega.
- **Bắt buộc** nối chung GND giữa nguồn servo và Mega.

## 2. Nạp firmware

1. Mở `robot_arm_arduino.ino` bằng Arduino IDE. Không cần cài thư viện nào: firmware chỉ dùng Wire và EEPROM có sẵn.
2. Chọn **Tools → Board → Arduino Mega or Mega 2560** và chọn đúng cổng COM, rồi bấm **Upload**.
3. Mở **Serial Monitor**, đặt **115200 baud**, chọn **Newline**. Màn hình sẽ hiện `ROBOT ARM 4 DOF READY`.

Khi vừa bật nguồn, servo **chưa chạy** (chân OE = HIGH). Lệnh `A` mới bật servo. Trước khi gửi `A`, đặt tay robot gần tư thế home.

## 3. Hiệu chuẩn servo (bắt buộc, làm một lần)

Tư thế home (q = 0):
- **Đế:** tay gắp chĩa thẳng ra trước.
- **Cánh tay trên:** nâng **49.77°** so với phương ngang.
- **Cẳng tay:** chúi xuống **45.51°** so với phương ngang.
- **Tay gắp:** nằm ngang, hai ngón **mở hết**.

Với mỗi servo k = 1..5:
1. **Tìm xung ở home:** gửi `U k 1500`, rồi tăng/giảm từng 10–20 µs (ví dụ `U k 1520`) cho đến khi khớp đó đúng tư thế home. Ghi lại giá trị, gọi là **center**.
2. **Tìm tỉ lệ:** gửi `U k center+200`, đo góc khớp quay được (Δ°) bằng thước đo góc hoặc app đo nghiêng. Khi đó **usPerDeg = 200 / Δ**.
3. **Tìm chiều:** khớp quay đúng chiều dương thì **dir = +1**, ngược lại **dir = −1**. Chiều dương của từng khớp:
   - q1: ngược chiều kim đồng hồ khi nhìn từ trên xuống (tay gắp quay sang **trái** robot)
   - q2: cánh tay trên **nâng lên**
   - q3: cẳng tay **nâng lên**
   - q4: theo chiều kim đồng hồ khi nhìn từ cổ tay ra đầu ngón
   - g: hai ngón **khép lại**
4. **Ghi vào firmware:** gửi `C k center usPerDeg dir`, ví dụ `C 2 1532 10.8 -1`.

Cuối cùng gửi `K` để xem lại toàn bộ, rồi `W` để lưu vào EEPROM (mất điện không mất).

**Thử robot:**
1. Gửi `A` rồi `H` (về home).
2. Thử từng khớp một góc nhỏ, ví dụ `J 10 0 0 0 0` rồi `J 0 0 0 0 0`.
3. Gửi `F 2` để mọi chuyển động chậm gấp đôi.
4. Chạy `P` (chương trình mẫu 4 vật) khi chưa đặt vật nào, để xem đường đi.

## 4. Các lệnh Serial

| Lệnh | Ý nghĩa |
|---|---|
| `A` / `D` | bật / tắt toàn bộ servo |
| `H [T]` | về home |
| `J q1 q2 q3 q4 g [T]` | đi tới góc khớp (deg), nội suy quintic |
| `X x y z psi g [T]` | đi tới điểm TCP (mm, khung đế {0}) bằng IK atan2 |
| `L x y z psi g [T]` | đi **thẳng** tới điểm TCP |
| `G g [T]` | khép / mở tay gắp, TCP đứng yên |
| `O px py pz psP lx ly lz psL gc` | gắp 1 vật rồi đặt (chương trình camera gửi lệnh này) |
| `P` | chạy chương trình mẫu (danh sách vật `T`) |
| `S` | dừng khẩn cấp |
| `?` | trạng thái: góc khớp, TCP |
| `F f` | hệ số thời gian (2 = chậm gấp đôi) |
| `U k us` / `C k center usPerDeg dir` / `K` / `W` / `R` | hiệu chuẩn |
| `T k ...` / `N n` / `Q` | sửa / đặt số lượng / xem danh sách vật cho lệnh `P` |
| `V MÀU cx cy` | gắp vật camera thấy tại pixel (cx, cy), đặt vào ô của màu đó |
| `CP i u v x y` / `CH` / `CV` / `PX u v` | hiệu chuẩn camera (4 cặp pixel ↔ mm) / tính / xem / thử đổi |
| `B MÀU x y z g [dx dy]` / `ZP z` / `ZB` | ô đặt theo màu / độ cao gắp / xóa bộ đếm ô đặt |

Firmware trả lời `OK` khi nhận lệnh, `DONE` khi chuyển động xong, `ERR <lý do>` khi lệnh không an toàn (ngoài tầm với, cổ tay chạm bàn, vượt giới hạn khớp…). Toàn bộ quỹ đạo được kiểm tra **trước** khi robot chạy.

## 5. Camera và xử lý ảnh (laptop)

Cài đặt một lần:
```
pip install opencv-python numpy pyserial
```
`findcam.py` dùng để tìm số index của webcam, rồi điền vào `CAMERA_INDEX`.

**Bệ đặt vật:** tay gắp luôn nằm ngang, và TCP phải cao **≥ 65 mm** so với mặt bàn. Vì vậy các khối phải đặt trên một bệ, sao cho **tâm khối cao khoảng 80 mm**. Ví dụ bệ 60 mm và khối 40 mm. Nếu khác, đặt lại bằng lệnh `ZP <z>`.

Gốc tọa độ robot {0} là điểm trên mặt bàn ngay dưới trục đế J1:
- x0 hướng theo tay gắp ở home,
- y0 hướng sang trái robot,
- z0 hướng lên.

**Bước 1 – Hiệu chuẩn camera** (làm một lần; nếu di chuyển camera thì làm lại):
1. Đặt 4 khối màu lên bệ tại 4 điểm đã đo tọa độ robot, ví dụ (190, −170), (320, −170), (320, 170), (190, 170) mm. 4 điểm phải tạo thành một tứ giác, không được thẳng hàng.
2. Mở `camera_detect_color_code_robot.py`, sửa dòng `SERIAL_PORT = None`, rồi chạy. Ghi lại tọa độ pixel (X, Y) của tâm 4 khối mà chương trình in ra.
3. Đóng chương trình, mở Serial Monitor của Arduino IDE và gõ:
   ```
   CP 1 <X1> <Y1> 190 -170
   CP 2 <X2> <Y2> 320 -170
   CP 3 <X3> <Y3> 320 170
   CP 4 <X4> <Y4> 190 170
   CH
   W
   ```
   Lệnh `CH` báo sai số tại 4 điểm (phải gần 0). Thử kiểm tra một điểm bất kỳ bằng `PX <X> <Y>`: lệnh này đổi pixel sang mm và cho biết robot có với tới không.

**Bước 2 – Ô đặt cho từng màu** (mặc định đã có; muốn đổi thì dùng lệnh `B`, rồi `W`):

| Màu | Ô đặt (x, y, z) mm | g kẹp | Vật sau dịch thêm |
|---|---|---|---|
| RED | (230, 120, 80) | 16° | +30 mm theo x |
| GREEN | (200, 160, 80) | 16° | +30 mm theo x |
| BLUE | (270, 90, 80) | 16° | +30 mm theo x |
| YELLOW | (170, 190, 80) | 16° | +30 mm theo x |

Ví dụ: `B RED 230 120 80 16 30 0`.

g = 16° hợp với khối rộng khoảng 40 mm. Góc kẹp theo bề rộng khối, ước tính từ hình học ngón tay: khối 30 mm cần g ≈ 26°, khối 20 mm cần g ≈ 37°. Nên khép thêm vài độ để kẹp chặt, nhưng đừng để servo bị kẹt.

**Bước 3 – Chạy:**
1. **Đóng Serial Monitor**, vì nó đang giữ cổng COM.
2. Trong `camera_detect_color_code_robot.py`, đặt `SERIAL_PORT = "COM5"` (thay bằng cổng của Mega), rồi chạy.
3. Phím: **P** gắp 1 vật | **A** tự động gắp hết | **H** về home | **S** dừng khẩn cấp | **Q** thoát.

Chương trình sẽ:
- **Chọn vật:** gửi vật có diện tích lớn nhất trước.
- **Chờ ổn định:** chờ 1 s sau mỗi lần robot xong việc, cho ảnh ổn định rồi mới nhận diện lại.
- **Bỏ qua vật bị từ chối:** những vật Arduino báo lỗi sẽ không gửi lại, ví dụ:
  - nằm ngoài tầm với,
  - đã nằm trong ô đặt (`IN_BIN`).

**Giới hạn của file nhận diện gốc:** file chỉ tìm tâm và màu, không đo góc xoay của khối. Robot 4 bậc không xoay được quanh trục đứng ở cổ tay, nên các khối cần đặt có cạnh gần vuông góc với hướng từ đế robot nhìn ra. Nếu cần tự kiểm tra góc xoay, dùng `vision_pick_place.py` (có `minAreaRect` và hiệu chuẩn bằng cách click chuột).
