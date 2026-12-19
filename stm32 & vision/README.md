# Robot Arm 4 DOF – STM32 + Camera (pick and place trên robot thật)

```
Webcam ──USB──> Laptop (Python OpenCV) ──USB-C, cổng COM ảo──> STM32F411 BlackPill ──PWM 50 Hz──> 5 servo MG996R
              nhận diện khối màu           "V MAU cx cy"         pixel → mm, IK atan2, quintic
```

- **Laptop:** tìm tâm và màu của từng khối, rồi gửi tọa độ pixel cho STM32.
- **STM32:** đổi pixel sang mm (homography 4 điểm), giải IK, nội suy quỹ đạo, rồi gắp khối và đặt vào ô của màu đó. Xong thì trả về `DONE`.

| Thư mục / file | Nội dung |
|---|---|
| `robot_arm_stm32/robot_kin.c`, `robot_kin.h` | Code động học chính chạy trên STM32: FK, IK atan2, kiểm tra giới hạn |
| `vision/camera_detect_color_code_robot.py` | Nhận diện khối màu (RED, GREEN, BLUE, YELLOW) + phần `[ROBOT]` gửi lệnh cho STM32 |
| `vision/findcam.py` | Tìm số index của webcam |

Project STM32CubeIDE đầy đủ nằm ở thư mục `stm32 cubeide`. Ngoài động học, project còn có: quỹ đạo quintic, PWM servo, USB CDC, homography, lưu Flash.

## 1. Động học trên STM32 (`robot_arm_stm32`)

Port sang C từ các file MATLAB trong `kinematics`, dùng cùng bảng DH:

| i | θᵢ | dᵢ (mm) | aᵢ (mm) | αᵢ |
|---|---|---|---|---|
| 1 | q1 | 100.3867 | 0 | −90° |
| 2 | −q2 − 49.770° | 2.5 | 125 | 0 |
| 3 | q2 − q3 + 95.2821° | 0 | 125 | 0 |
| 4 | q3 + 44.488° (bị động) | 0 | 0 | +90° |
| 5 | q4 | d5(g) | 0 | 0 |

d5(g) = 140.9718 + 30·(sin(30° + g) − 0.5). Ở home (q = 0, g = 0), TCP nằm tại (309.3, 2.5, 106.6) mm.

| Hàm C | File MATLAB | Chức năng |
|---|---|---|
| `rk_fk(q, g, p)` | `robot_arm_fk_fast.m` | Góc khớp → vị trí TCP (mm) |
| `rk_ik(p, psi, g, q)` | `robot_arm_ik.m` | Vị trí TCP → góc khớp, khuỷu lên, mọi bước dùng `atan2f` |
| `rk_qok(q)` | `robot_arm_q_ok.m` | Giới hạn khớp, \|q3 − q2\| ≤ 60°, cổ tay ≥ 65 mm, 0 ≤ g ≤ 56° |

**Cách giải IK:**
1. q1 = atan2(y, x) − atan2(d2, r), với r = √(x² + y² − d2²).
2. Tâm cổ tay: rw = r − d5(g), hw = z − d1.
3. c = (rw² + hw² − a2² − a3²)/(2·a2·a3), s = −√(1 − c²).
4. e2 = atan2(hw, rw) − atan2(a3·s, a2 + a3·c), e3 = e2 + atan2(s, c).
5. q2 = e2 − 49.770°, q3 = e3 + 45.5121°, q4 = psi.

**Mã lỗi:**
- 0: hợp lệ.
- 1–4: q1–q4 vượt giới hạn.
- 5: \|q3 − q2\| > 60°.
- 6: cổ tay thấp hơn 65 mm.
- 7: g ngoài [0, 56].
- 10: TCP quá gần trục đế.
- 11: ngoài tầm với.

```c
float q[4] = {20, 10, -10, -30}, p[3], qi[4];
rk_fk(q, 0, p);                    // p = (257.264, 96.297, 105.357) mm – giống MATLAB
uint8_t e = rk_ik(p, -30, 0, qi);  // e = 0, qi = (20, 10, -10, -30)
```

## 2. Camera và xử lý ảnh (`vision`)

**Cài một lần:**
```
pip install opencv-python numpy pyserial
```
Chạy `findcam.py` để biết số index của webcam, rồi điền vào `CAMERA_INDEX`. Camera đặt cố định phía trên bàn.

**Bệ đặt vật:** tay gắp luôn nằm ngang, và cổ tay phải cao ≥ 65 mm so với mặt bàn. Vì vậy các khối đặt trên bệ sao cho **tâm khối cao khoảng 80 mm**. Muốn đổi độ cao này thì dùng lệnh `ZP <z>`.

**Hiệu chuẩn camera** (làm một lần; di chuyển camera thì làm lại):
1. Đặt 4 khối tại 4 điểm đã biết tọa độ robot, ví dụ (190, −170), (320, −170), (320, 170), (190, 170) mm. 4 điểm phải tạo thành tứ giác, không thẳng hàng.
2. Đặt `SERIAL_PORT = None`, chạy script, ghi lại pixel tâm của 4 khối.
3. Mở terminal tới cổng COM của BlackPill và gõ:
   ```
   CP 1 <X1> <Y1> 190 -170
   CP 2 <X2> <Y2> 320 -170
   CP 3 <X3> <Y3> 320 170
   CP 4 <X4> <Y4> 190 170
   CH
   W
   ```
   `CH` in ra sai số tại 4 điểm (phải gần 0). Lệnh `PX <X> <Y>` thử đổi một pixel bất kỳ sang mm.

**Chạy:**
1. Đóng terminal, vì nó đang giữ cổng COM.
2. Đặt `SERIAL_PORT = "COMx"`, cổng **USB Serial Device** của BlackPill trong Device Manager.
3. Chạy `camera_detect_color_code_robot.py`. Script tự gửi `A` (bật servo) và `H` (về home).
4. Phím:
   - **p:** gắp 1 vật.
   - **a:** tự động gắp hết.
   - **h:** về home.
   - **s:** dừng khẩn cấp.
   - **q:** thoát.

**Script tự xử lý:**
- Chọn vật có diện tích lớn nhất trước.
- Chờ 1 s sau mỗi `DONE` để ảnh ổn định.
- Bỏ qua vật bị từ chối: ngoài tầm với, hoặc đã nằm trong ô đặt (`IN_BIN`).

**Ô đặt mặc định cho từng màu** (đổi bằng lệnh `B MAU x y z g dx dy`, rồi `W`):

| Màu | Ô đặt (x, y, z) mm | Góc kẹp g | Vật sau dịch thêm |
|---|---|---|---|
| RED | (230, 120, 80) | 16° | +30 mm theo x |
| GREEN | (200, 160, 80) | 16° | +30 mm theo x |
| BLUE | (270, 90, 80) | 16° | +30 mm theo x |
| YELLOW | (170, 190, 80) | 16° | +30 mm theo x |

g = 16° hợp với khối rộng khoảng 40 mm. Khối 30 mm cần g ≈ 26°, khối 20 mm cần g ≈ 37°.

**Giới hạn:** script chỉ tìm tâm và màu, không đo góc xoay của khối. Robot 4 bậc không xoay được quanh trục đứng ở cổ tay. Vì vậy các khối nên đặt với cạnh gần vuông góc với hướng nhìn từ đế robot ra.

## 3. Kiểm chứng

- **IK bằng C** trùng `robot_arm_ik.m` trên 2000 điểm (sai số 0.00003°). FK(IK) sai lệch 0.00008 mm.
- **Quỹ đạo pick and place** trên STM32 trùng mô phỏng MATLAB `robot_arm_pick_place_demo.m` tới 0.00007°.
- **Chạy cả hệ thống** với script camera và camera giả: STM32 gắp 6 khối vào đúng ô màu, bỏ qua khối đã nằm trong ô, và kết thúc bằng "het vat co the gap".
