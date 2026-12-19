# Robot Arm 4 DOF – Động học trên STM32 (C)

Code động học chính của firmware STM32F411 BlackPill, lấy từ project STM32CubeIDE `RobotArm_4DOF`. Đây là bản port sang C của 5 file MATLAB trong thư mục `kinematics`, cùng bảng DH và cùng cách giải IK bằng atan2. Firmware dùng các hàm này mỗi 20 ms để điều khiển robot thật (không cần MATLAB).

Project CubeIDE đầy đủ (quỹ đạo quintic, servo PWM, USB CDC, camera) nằm ở thư mục `stm32 cubeide`.

| File | Nội dung |
|---|---|
| `robot_arm_stm32/robot_kin.h` | Hằng số bảng DH, mã lỗi, khai báo hàm |
| `robot_arm_stm32/robot_kin.c` | FK, IK atan2, kiểm tra giới hạn |

## Bảng DH (mm, độ)

| i | θᵢ | dᵢ | aᵢ | αᵢ |
|---|---|---|---|---|
| 1 | q1 | 100.3867 | 0 | −90° |
| 2 | −q2 − 49.770° | 2.5 | 125 | 0 |
| 3 | q2 − q3 + 95.2821° | 0 | 125 | 0 |
| 4 | q3 + 44.488° (bị động) | 0 | 0 | +90° |
| 5 | q4 | d5(g) | 0 | 0 |

- d5(g) = 140.9718 + 30·(sin(30° + g) − 0.5).
- Home q = 0, g = 0: TCP tại (309.3, 2.5, 106.6) mm trong khung đế {0}.

## Các hàm (tương ứng file MATLAB)

| Hàm C | File MATLAB | Chức năng |
|---|---|---|
| `rk_fk(q, g, p)` | `robot_arm_fk_fast.m` | Động học thuận dạng công thức đóng: góc khớp → vị trí TCP (mm) |
| `rk_ik(p, psi, g, q)` | `robot_arm_ik.m` | Động học ngược giải tích, khuỷu lên, mọi bước dùng `atan2f` |
| `rk_qok(q)` | `robot_arm_q_ok.m` | Kiểm tra giới hạn khớp, \|q3 − q2\|, độ cao cổ tay ≥ 65 mm, g |
| `rk_d5(g)` | – | Khoảng cách chốt cổ tay → TCP theo góc kẹp |

Cách giải IK:
1. **Góc đế:** q1 = atan2(y, x) − atan2(d2, r), với r = √(x² + y² − d2²).
2. **Tâm cổ tay:** rw = r − d5(g), hw = z − d1.
3. **Hai khâu phẳng:**
   - c = (rw² + hw² − a2² − a3²)/(2·a2·a3), s = −√(1 − c²).
   - e2 = atan2(hw, rw) − atan2(a3·s, a2 + a3·c), e3 = e2 + atan2(s, c).
   - q2 = e2 − 49.770°, q3 = e3 + 45.5121°.
4. **Xoay cổ tay:** q4 = psi.

**Mã lỗi trả về:**
- **0:** hợp lệ.
- **1–4:** q1–q4 vượt giới hạn.
- **5:** \|q3 − q2\| > 60°.
- **6:** cổ tay thấp hơn 65 mm.
- **7:** g ngoài [0, 56].
- **10:** TCP quá gần trục đế.
- **11:** ngoài tầm với.

## Ví dụ

```c
#include "robot_kin.h"

float q[4] = {20, 10, -10, -30}, p[3], qi[4];
rk_fk(q, 0, p);                    // p = (257.264, 96.297, 105.357) mm  – giống MATLAB
uint8_t e = rk_ik(p, -30, 0, qi);  // e = 0, qi = (20, 10, -10, -30)
float q5[5] = {0, -60, -60, 0, 0};
rk_qok(q5);                        // = 6: cổ tay chạm mặt bàn
```

## Kiểm chứng

- **FK** cho đúng kết quả của MATLAB: home (309.299, 2.500, 106.644) mm; với q = [20 10 −10 −30] ra (257.264, 96.297, 105.357) mm.
- **IK** trùng `robot_arm_ik.m` trên 2000 điểm, sai số 0.00003°. FK(IK) sai lệch 0.00008 mm.
- **Quỹ đạo pick and place** của firmware dùng các hàm này trùng mô phỏng MATLAB tới 0.00007°.
