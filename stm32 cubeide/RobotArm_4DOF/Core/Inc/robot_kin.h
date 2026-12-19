/*
 * robot_kin.h - DONG HOC ROBOT ARM 4 DOF (port tu 5 file MATLAB trong thu muc kinematics)
 *   robot_arm_fk_fast.m -> rk_fk()    robot_arm_ik.m -> rk_ik()    robot_arm_q_ok.m -> rk_qok()
 *
 * Bang DH (Front view, mm / deg), khung {0}: goc tai mat ban duoi truc J1, x0 ra truoc, y0 sang trai, z0 len
 *   hang | theta              | d          | a   | alpha
 *    1   | q1                 | 100.3867   | 0   | -90
 *    2   | -q2 - 49.770       | 2.5        | 125 |   0
 *    3   | q2 - q3 + 95.2821  | 0          | 125 |   0
 *    4   | q3 + 44.488 (bi dong, hinh binh hanh giu co tay nam ngang) | 0 | 0 | +90
 *    5   | q4                 | d5(g)      | 0   |   0
 *   d5(g) = 140.9718 + 30 (sin(30 + g) - 0.5)        home: q = 0, g = 0 -> TCP (309.3, 2.5, 106.6) mm
 */
#ifndef ROBOT_KIN_H
#define ROBOT_KIN_H
#include <stdint.h>

#define LD1   100.3867f     /* mat ban -> truc vai */
#define LD2   2.5f          /* lech ngang canh tay so voi truc de */
#define LA2   125.0f        /* vai -> khuyu */
#define LA3   125.0f        /* khuyu -> chot co tay */
#define E2H   49.77f        /* goc nang canh tay tren o home (deg) */
#define E3H   (-45.5121f)   /* goc cang tay o home (deg) */
#define R2D   57.29577951f
#define D2R   0.01745329252f

/* ma loi (giong ban Arduino) */
enum {
  RK_OK = 0,
  RK_E_Q1 = 1, RK_E_Q2 = 2, RK_E_Q3 = 3, RK_E_Q4 = 4,  /* vuot gioi han khop */
  RK_E_ELBOW = 5,      /* |q3 - q2| > 60 */
  RK_E_WRIST = 6,      /* co tay thap hon 65 mm */
  RK_E_GRIP = 7,       /* g ngoai [0, 56] */
  RK_E_NEAR = 10,      /* TCP qua gan truc de */
  RK_E_REACH = 11      /* ngoai tam voi */
};

float   rk_d5(float g);                                         /* chot co tay -> TCP (mm) */
float   rk_wrap180(float a);
void    rk_fk(const float q[4], float g, float p[3]);           /* q (deg), g -> TCP (mm) */
uint8_t rk_ik(const float p[3], float psi, float g, float q[4]);/* TCP -> q (khuyu len, atan2) */
uint8_t rk_qok(const float q[5]);                               /* q1..q4, g -> 0 = hop le */

#endif
