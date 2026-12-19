/*
 * robot_config.h - CAU HINH ROBOT ARM 4 DOF tren STM32F411 BlackPill
 * ---------------------------------------------------------------------------
 * Phan cung theo so do RobotArm_STM32_Servo_V2_3 (SchDoc / PcbDoc):
 *   M1 de xoay   (q1) : PB5 - TIM3_CH2  -> J2 chan 1
 *   M2 vai chinh (q2) : PB6 - TIM4_CH1  -> J2 chan 4
 *   M3 vai phu   (q3) : PB7 - TIM4_CH2  -> J2 chan 7   (keo khuyu qua thanh noi 1:1)
 *   M4 co tay    (q4) : PB8 - TIM4_CH3  -> J2 chan 10
 *   M5 kep gap   (g)  : PB9 - TIM4_CH4  -> J2 chan 13
 *   Nguon: to ong 5V 10A -> cau chi 10A -> J1 (+5V_SERVO); D1 1N5819 -> +5V_STM (chan 5V BlackPill).
 *   Giao tiep laptop: cong USB-C cua BlackPill (USB CDC = cong COM ao), khong can mach USB-TTL.
 *
 * Firmware tu cau hinh TIM3/TIM4 + chan PB5..PB9 (xem robot_hw.c), nen chi can bat USB CDC trong CubeMX.
 */
#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

#define ROBOT_FW_NAME        "ROBOT ARM 4 DOF - STM32F411 (DH + IK atan2 + quintic + camera)"

/* ---- chu ky dieu khien ---- */
#define ROBOT_TICK_MS        20u      /* 50 Hz = tan so xung servo */

/* ---- an toan khi bat nguon ---- */
#define ROBOT_AUTO_ATTACH    0        /* 0 = servo TAT khi bat nguon (gui A / Z de bat). 1 = ve home ngay */
#define ROBOT_ATTACH_STAGGER_MS 150u  /* bat lech tung servo -> 5 MG996R khong keo dong cung luc (> 10 A) */

/* ---- ngoai vi tren BlackPill ---- */
#define ROBOT_USE_LED        1        /* LED xanh PC13 (muc thap = sang): sang = servo bat, nhay = dang chay */
#define ROBOT_USE_KEY        1        /* nut KEY PA0: nhan = chay chuong trinh P, nhan khi dang chay = dung */

/* ---- servo MG996R ---- */
#define SERVO_US_MIN         500
#define SERVO_US_MAX         2500
#define SERVO_PERIOD_US      20000u   /* 50 Hz */

/* ---- quy dao pick and place (giong robot_arm_pick_place_demo.m) ---- */
#define HAPP        50.0f             /* do cao tiep can / nhac (mm) */
#define G_OPEN      0.0f              /* tay gap mo */
#define T_MOVE      1.5f              /* s */
#define T_LINE      1.0f
#define T_GRIP      0.6f
#define T_TRANSFER  2.0f

#endif
