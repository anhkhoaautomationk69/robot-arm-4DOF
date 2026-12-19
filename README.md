# Robot Arm 4 DOF – Động học (MATLAB + STM32)

Bộ thuật toán động học cho cánh tay robot 4 bậc tự do có tay gắp. Robot dùng servo MG995, cẳng tay được giữ nằm ngang nhờ cơ cấu hình bình hành.
Thiết kế bằng SolidWorks; bảng DH đã được kiểm chứng với CAD và với mô phỏng Simscape Multibody.

## Bảng DH (DH chuẩn, đơn vị mm, độ)

| i | θᵢ | dᵢ | aᵢ | αᵢ |
|---|---|---|---|---|
| 1 | q1 | 100.387 | 0 | −90° |
| 2 | −q2 − 49.770° | 2.5 | 125 | 0 |
| 3 | q2 − q3 + 95.282° | 0 | 125 | 0 |
| 4 | q3 + 44.488° (bị động) | 0 | 0 | +90° |
| 5 | q4 | d5(g) | 0 | 0 |

- **Góc khớp:** q = [q1 q2 q3 q4] tính bằng độ, q = 0 là tư thế home.
- **g:** góc bánh răng tay gắp, 0 là mở hết, 56° là khép kín.
- **d5:** d5(g) = 140.9718 + 30·(sin(30° + g) − 0.5).
- **Khung đế {0}:** gốc nằm trên trục J1 tại mặt bàn; x0 chỉ theo hướng tay gắp ở home, z0 hướng lên.
- **Giới hạn:** |q1| ≤ 90°, |q2| ≤ 60°, |q3| ≤ 60°, |q3 − q2| ≤ 60°, |q4| ≤ 90°, 0 ≤ g ≤ 56°. Cổ tay phải cao ít nhất 65 mm so với mặt bàn.

## Ma trận biến đổi

```
⁰T₅ = A1·A2·A3·A4·A5 =
  -s1·s5   -s1·c5   c1   c1(a2c2 + a3c23 + d5) - d2·s1
   c1·s5    c1·c5   s1   s1(a2c2 + a3c23 + d5) + d2·c1
  -c5       s5      0    d1 - a2s2 - a3s23
   0        0       0    1
```

Trong đó c_i = cos θ_i, s_i = sin θ_i và c23 = cos(θ2 + θ3). Ma trận quay ⁰R₅ = Rz(q1)·Ry(90°)·Rz(q4), tức tay gắp luôn nằm ngang.

## Vị trí TCP theo góc khớp q

Đặt e2 = q2 + 49.770° (góc nâng cánh tay trên) và e3 = q3 − 45.5121° (góc cẳng tay). Khi đó:

```
r = a2·cos(e2) + a3·cos(e3) + d5(g)
x = r·cos(q1) − d2·sin(q1)
y = r·sin(q1) + d2·cos(q1)
z = d1 + a2·sin(e2) + a3·sin(e3)
```

Kết quả này trùng với cột 4 của ⁰T₅.

## Jacobian tổng quát (dùng cho mọi tư thế)

```
J =
  -(r·s1 + d2·c1)   a2·s2·c1   a3·s23·c1   0
  r·c1 - d2·s1      a2·s2·s1   a3·s23·s1   0
  0                 a2·c2      a3·c23      0
  0                 0          0           c1
  0                 0          0           s1
  1                 0          0           0
```

- **r** = a2·c2 + a3·c23 + d5; các ký hiệu c_i, s_i, c23, s23 giống trong ⁰T₅.
- **[v; ω] = J · dq**, trong đó:
  - v là tốc độ TCP (mm/s),
  - ω là tốc độ xoay của tay gắp (rad/s),
  - dq = [dq1 dq2 dq3 dq4] là tốc độ 4 servo (rad/s).
- **Cột 1..4** ứng với servo đế, vai, khuỷu, cổ tay. **Hàng 1–3** là v, **hàng 4–6** là ω.
- **Tính ngược tốc độ servo:** muốn TCP chạy với tốc độ v cho trước thì dq = Jt⁻¹·[v; dq4]. Jt là Jacobian nhiệm vụ 4×4, gồm 3 hàng v của J và thêm hàng [0 0 0 1].

## Các file

| File | Chức năng |
|---|---|
| `robot_arm_dh.m` | Động học thuận theo bảng DH: tính A1..A5 và nhân ra ⁰T₅ |
| `robot_arm_fk_fast.m` | Động học thuận dạng công thức đóng; cùng kết quả với `robot_arm_dh`, nhanh hơn khoảng 2.7 lần |
| `robot_arm_ik.m` | Động học ngược giải tích, dùng atan2 ở mọi bước; kiểm tra tầm với và giới hạn khớp |
| `robot_arm_jacobian.m` | Jacobian hình học 6×4, Jacobian nhiệm vụ 4×4, định thức và số điều kiện |
| `robot_arm_q_ok.m` | Kiểm tra giới hạn khớp và độ cao cổ tay so với mặt bàn |

`robot_arm_ik` gọi `robot_arm_fk_fast` và `robot_arm_q_ok`; `robot_arm_jacobian` gọi `robot_arm_dh`. Vì vậy cần để cả 5 file chung một thư mục.

## Firmware STM32 (robot thật)

Các thuật toán trên được port sang C để chạy trên **STM32F411CEU6 BlackPill** (STM32CubeIDE). Firmware điều khiển 5 servo MG996R bằng PWM 50 Hz, nội suy quintic, và nhận lệnh pick and place từ camera qua USB.

| Thư mục | Nội dung |
|---|---|
| `stm32 & vision` | `robot_arm_stm32`: code động học chính bằng C, `robot_kin.c/.h` (FK, IK atan2, kiểm tra giới hạn), tương ứng `robot_arm_fk_fast`, `robot_arm_ik`, `robot_arm_q_ok`. `vision`: nhận diện khối màu bằng webcam (Python OpenCV), gửi tọa độ cho STM32 |
| `stm32 cubeide` | Project STM32CubeIDE đầy đủ và file `.bin` để nạp thẳng |
| `wiring diagram` | Sơ đồ mạch STM32 và sơ đồ khối PC – camera – STM32 |

IK bản C trùng `robot_arm_ik.m` trên 2000 điểm (sai số 0.00003°). Quỹ đạo pick and place trên STM32 trùng mô phỏng MATLAB tới 0.00007°.

## Cách dùng

```matlab
% Động học thuận: vị trí và hướng tay gắp
[T, Ti] = robot_arm_dh([20 10 -10 -30], 0);    % T = ⁰T₅, Ti{i} = ⁰Tᵢ
T(1:3,4)                                       % -> [257.264; 96.297; 105.357] mm

% Động học ngược: vị trí TCP + góc xoay cổ tay q4 (+ góc tay gắp g)
[q, ok, info] = robot_arm_ik([257.264 96.297 105.357], -30)   % -> q ≈ [20 10 -10 -30]

% Jacobian
[J, Jt, info] = robot_arm_jacobian([20 10 -10 -30], 0);   % [v; w] = J * dq (dq tính bằng rad/s)

% Kiểm tra giới hạn
[ok, why] = robot_arm_q_ok([0 -60 -60 0 0])   % -> ok = 0, cổ tay chạm mặt bàn
```

**Cách giải IK (hình học, atan2):**
1. Góc đế: q1 = atan2(y, x) − atan2(d2, r), với r = √(x² + y² − d2²).
2. Tâm cổ tay: rw = r − d5(g), hw = z − d1.
3. Hai khâu phẳng:
   - c = (rw² + hw² − a2² − a3²)/(2·a2·a3), s = −√(1 − c²).
   - e2 = atan2(hw, rw) − atan2(a3·s, a2 + a3·c), e3 = e2 + atan2(s, c).
   - q2 = e2 − 49.770°, q3 = e3 + 45.5121°.

## Kết quả kiểm chứng

- **FK so với CAD SolidWorks:** sai lệch 0.004 mm; so với mô phỏng Simscape: ≤ 0.005 mm.
- **IK:** vòng FK → IK → FK trên 5000 tư thế ngẫu nhiên cho sai lệch 3e-13 mm.
- **Jacobian:** so với sai phân hữu hạn, sai lệch 5e-8.

## Tài liệu tham khảo

- M. W. Spong, S. Hutchinson, M. Vidyasagar, *Robot Modeling and Control*.
- P. Corke, *Robotics Toolbox for MATLAB*: https://github.com/petercorke/robotics-toolbox-matlab
