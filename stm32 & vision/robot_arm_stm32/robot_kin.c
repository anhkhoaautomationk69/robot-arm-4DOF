/*
 * robot_kin.c - FK / IK atan2 / kiem tra gioi han (port 1:1 tu MATLAB, da kiem chung voi robot_arm_ik.m)
 */
#include "robot_kin.h"
#include <math.h>

static const float LIM[4] = {90.0f, 60.0f, 60.0f, 90.0f};   /* |q1..q4| (deg) */
#define EPS 1e-3f

float rk_d5(float g)
{
  if (g < 0.0f)  g = 0.0f;
  if (g > 56.0f) g = 56.0f;
  return 140.9718f + 30.0f * (sinf((30.0f + g) * D2R) - 0.5f);
}

float rk_wrap180(float a)
{
  while (a > 180.0f)   a -= 360.0f;
  while (a <= -180.0f) a += 360.0f;
  return a;
}

/* robot_arm_fk_fast: dong cong thuc dong */
void rk_fk(const float q[4], float g, float p[3])
{
  float e2 = (E2H + q[1]) * D2R, e3 = (E3H + q[2]) * D2R;
  float c1 = cosf(q[0] * D2R), s1 = sinf(q[0] * D2R);
  float r  = LA2 * cosf(e2) + LA3 * cosf(e3) + rk_d5(g);
  p[0] = r * c1 - LD2 * s1;
  p[1] = r * s1 + LD2 * c1;
  p[2] = LD1 + LA2 * sinf(e2) + LA3 * sinf(e3);
}

/* robot_arm_q_ok */
uint8_t rk_qok(const float q[5])
{
  for (uint8_t k = 0; k < 4; k++) if (fabsf(q[k]) > LIM[k] + EPS) return (uint8_t)(k + 1);
  if (fabsf(q[2] - q[1]) > 60.0f + EPS) return RK_E_ELBOW;
  float hW = LD1 + LA2 * sinf((49.770f + q[1]) * D2R) + LA3 * sinf((-45.512f + q[2]) * D2R);
  if (hW < 65.0f - EPS) return RK_E_WRIST;
  if (q[4] < -EPS || q[4] > 56.0f + EPS) return RK_E_GRIP;
  return RK_OK;
}

/* robot_arm_ik: khuyu LEN, toan bo bang atan2. psi = q4 (xoay co tay) */
uint8_t rk_ik(const float p[3], float psi, float g, float q[4])
{
  float rho2 = p[0] * p[0] + p[1] * p[1];
  if (rho2 <= LD2 * LD2) return RK_E_NEAR;
  float r  = sqrtf(rho2 - LD2 * LD2);
  float q1 = atan2f(p[1], p[0]) - atan2f(LD2, r);                 /* 1) goc de */
  float rw = r - rk_d5(g), hw = p[2] - LD1;                        /* 2) tam co tay */
  float c  = (rw * rw + hw * hw - LA2 * LA2 - LA3 * LA3) / (2.0f * LA2 * LA3);
  if (c > 1.0f + 1e-6f || c < -1.0f - 1e-6f) return RK_E_REACH;
  if (c > 1.0f)  c = 1.0f;
  if (c < -1.0f) c = -1.0f;
  float s  = -sqrtf(1.0f - c * c);                                 /* 3) khuyu LEN */
  float e2 = atan2f(hw, rw) - atan2f(LA3 * s, LA2 + LA3 * c);
  float e3 = e2 + atan2f(s, c);
  q[0] = rk_wrap180(q1 * R2D);
  q[1] = rk_wrap180(e2 * R2D - E2H);
  q[2] = rk_wrap180(e3 * R2D - E3H);
  q[3] = rk_wrap180(psi);                                          /* 4) xoay co tay */
  return RK_OK;
}
