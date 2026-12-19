# Robot Arm 4 DOF – Firmware STM32F411 (STM32CubeIDE)

Firmware nhúng cho robot arm 4 DOF chạy trên **STM32F411CEU6 BlackPill**, bo mạch `RobotArm_STM32_Servo_V2_3`. Firmware dùng lại đúng các thuật toán đã kiểm chứng bằng MATLAB:
- **Bảng DH và FK**, **IK giải tích bằng atan2** (khuỷu lên), kiểm tra giới hạn khớp và độ cao cổ tay.
- **Nội suy quintic** cho từng khớp, và quintic theo **đường thẳng** của TCP (giải IK mỗi 20 ms) khi hạ, nhấc, kẹp.
- **Pick and place bằng camera:** laptop nhận diện khối màu, gửi tọa độ pixel; STM32 đổi pixel sang mm bằng homography 4 điểm, rồi tự gắp và đặt vào ô theo màu.

```
stm32 cubeide/
├── RobotArm_4DOF/                project STM32CubeIDE
│   ├── RobotArm_4DOF.ioc         cấu hình CubeMX (clock 96 MHz, USB CDC)
│   ├── .project  .cproject  .mxproject
│   ├── STM32F411CEUX_FLASH.ld    linker script
│   ├── Core/Inc  Core/Src        code: main.c + 7 file robot_*
│   ├── Core/Startup              startup_stm32f411ceux.s
│   └── USB_DEVICE/               USB CDC (cổng COM ảo)
└── firmware/RobotArm_4DOF.bin    bản build sẵn, nạp thẳng vào 0x08000000
```

## Phần cứng

| Servo MG996R | Khớp | Chân STM32 | Timer |
|---|---|---|---|
| M1 | q1 – đế xoay | PB5 | TIM3_CH2 |
| M2 | q2 – vai chính | PB6 | TIM4_CH1 |
| M3 | q3 – vai phụ (kéo khuỷu) | PB7 | TIM4_CH2 |
| M4 | q4 – cổ tay | PB8 | TIM4_CH3 |
| M5 | g – kẹp gắp | PB9 | TIM4_CH4 |

- **Nguồn:** tổ ong 5 V 10 A → cầu chì 10 A → J1 (+5V_SERVO). Diode D1 1N5819 cấp sang chân 5V của BlackPill.
- **Giao tiếp với laptop:** qua cổng **USB-C của BlackPill**, ở chế độ USB CDC (cổng COM ảo).
- **PWM:** 50 Hz, phân giải 1 µs, `robot_hw.c` tự cấu hình TIM3 và TIM4.

## Cấu trúc code

| File | Nội dung |
|---|---|
| `robot_kin.c/.h` | Bảng DH, `rk_fk`, `rk_ik` (atan2), `rk_qok` (giới hạn khớp, cổ tay ≥ 65 mm) |
| `robot_app.c/.h` | Quỹ đạo quintic, chương trình pick and place, camera, toàn bộ lệnh Serial |
| `robot_hw.c/.h` | Phần cứng: PWM TIM3/TIM4, USB CDC, lưu Flash, LED PC13, nút KEY PA0 |
| `robot_config.h` | Thông số: chu kỳ 20 ms, thời gian các đoạn, bật lệch servo |
| `main.c` | Do CubeIDE sinh ra, thêm `Robot_Init()` và `Robot_Loop()` |
| `usbd_cdc_if.c` | Do CubeIDE sinh ra, thêm `Robot_UsbRx(Buf, *Len)` trong `CDC_Receive_FS` |

## Mở và build

1. Mở STM32CubeIDE, chọn **File → Import → General → Existing Projects into Workspace**, rồi trỏ tới thư mục `RobotArm_4DOF`.
2. Mở `RobotArm_4DOF.ioc` và bấm **Generate Code** (Ctrl+S). CubeIDE sẽ tự tạo lại thư mục `Drivers` và `Middlewares` (thư viện HAL và USB của ST, không đưa lên repo). Code robot nằm trong các khối `USER CODE`, nên sinh lại không bị mất.
3. Bấm **Build** (Ctrl+B). Bản Debug dùng khoảng 70 KB Flash và 13 KB RAM.

Cấu hình clock: thạch anh HSE 25 MHz, PLL M=25 N=192 P=2 Q=4, ra **HCLK 96 MHz** và **USB 48 MHz**. APB1 /2.

## Nạp firmware

- **ST-Link:** nối SWDIO, SWCLK, GND (thêm 3V3 nếu bo chưa có nguồn), rồi bấm **Run** trong CubeIDE.
- **Không cần build:** nạp `firmware/RobotArm_4DOF.bin` bằng STM32CubeProgrammer, địa chỉ **0x08000000**.

## Sử dụng

Cắm USB-C, mở cổng **USB Serial Device (COMx)**. Mỗi lệnh một dòng, kết thúc bằng Newline.

| Lệnh | Ý nghĩa |
|---|---|
| `Z` | Lắp tay đòn: 5 servo giữ 1500 µs = tư thế home DH (q = 0, g = 0) |
| `I` | Tự kiểm tra chiều: lần lượt quay từng khớp +20° rồi về home |
| `Y k` / `E k d` | Đảo chiều khớp k / dịch home khớp k thêm d độ (tự lưu Flash) |
| `A` / `D` | Bật / thả servo |
| `H` | Về home |
| `J q1 q2 q3 q4 g` | Đi tới góc khớp (độ), nội suy quintic |
| `X x y z psi g` | Đi tới điểm TCP (mm) bằng IK atan2 |
| `L x y z psi g` | Đi **thẳng** tới điểm TCP |
| `O px py pz psP lx ly lz psL gc` | Gắp một vật rồi đặt |
| `P` | Chạy chương trình pick and place mẫu |
| `V MAU cx cy` | Gắp vật camera nhìn thấy (script Python gửi lệnh này) |
| `CP i u v x y` / `CH` / `W` | Hiệu chuẩn camera 4 điểm / tính homography / lưu |
| `S` / `?` / `M` | Dừng khẩn cấp / trạng thái / danh sách lệnh |

Tư thế home: TCP tại (309.3, 2.5, 106.6) mm trong khung đế {0}.

Pick and place bằng camera: chạy `camera_detect_color_code_robot.py` trên laptop, đặt `SERIAL_PORT = "COMx"` là cổng của BlackPill.

## Kiểm chứng

- **Quỹ đạo:** chương trình `P` trùng mô phỏng MATLAB `robot_arm_pick_place_demo.m` tới 0.00007°.
- **IK:** trùng `robot_arm_ik.m` trên 2000 điểm, sai số 0.00003°.
- **Camera:** chạy với script camera trên camera giả, robot gắp 6 vật vào đúng ô màu.
- **Biên dịch:** không có cảnh báo, với thư viện HAL và USB của ST.
