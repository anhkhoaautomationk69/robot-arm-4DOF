/*
 * robot_app.c - ROBOT ARM 4 DOF tren STM32 (port tu robot_arm_arduino.ino, cung thuat toan + cung lenh)
 * ---------------------------------------------------------------------------
 *  - Dong hoc: robot_kin.c (bang DH, FK, IK atan2, gioi han) - giong 5 file MATLAB trong kinematics.
 *  - Quy dao: noi suy QUINTIC tung khop (doan di chuyen tu do) va QUINTIC theo DUONG THANG cua TCP
 *    (IK moi chu ky 20 ms) cho doan ha / nhac / khep / mo - giong robot_arm_pick_place_demo.m.
 *  - Camera: laptop chay camera_detect_color_code_robot.py, gui "V MAU cx cy" -> homography pixel -> mm
 *    -> gap tai z = pickZ, dat vao o cua mau do.
 *  - Hieu chuan servo tu dong theo bang DH / CAD: Z (lap tay don o home), I (kiem tra chieu), Y, E.
 *
 * GIAO TIEP: cong COM ao (USB-C BlackPill), moi lenh 1 dong ket thuc bang '\n'.
 *    M                          danh sach lenh
 *    A / D                      bat / tha servo
 *    H [T]                      ve home trong T giay (mac dinh 2)
 *    J q1 q2 q3 q4 g [T]        di den goc khop (deg), noi suy quintic
 *    X x y z psi g [T]          di den diem TCP (mm, khung {0}) bang IK atan2
 *    L x y z psi g [T]          di THANG den diem TCP (IK moi chu ky)
 *    G g [T]                    chi khep / mo tay gap (TCP dung yen)
 *    O px py pz psP lx ly lz psL gc   gap 1 vat roi dat
 *    P                          chay chuong trinh pick and place (danh sach vat T)
 *    S                          dung khan cap      ?  trang thai
 *    F f                        he so thoi gian (2 = cham gap doi)
 *  HIEU CHUAN THEO BANG DH / CAD (khong can do goc):
 *    Z                          lap tay don: 5 servo giu 1500 us = tu the home DH (q = 0, g = 0)
 *    I                          tu kiem tra chieu: tung khop +20 do roi ve home
 *    Y k                        dao chieu khop k (tu luu)      E k d   dich home khop k them d do (tu luu)
 *  THU CONG: U k us (xuat thang xung) | C k center usPerDeg dir | K (xem) | W (luu Flash) | R (mac dinh)
 *  DANH SACH VAT: T k px py pz psP lx ly lz psL gc | N n | Q
 *  CAMERA: V MAU cx cy | CP i u v x y | CH | CV | PX u v | ZP z | ZB | B MAU x y z g [dx dy]
 *  Tra loi: "OK ..." khi nhan lenh, "DONE" khi xong chuyen dong, "ERR ..." khi loi, "STOP ..." khi dung.
 */
#include "robot_app.h"
#include "robot_kin.h"
#include "robot_hw.h"
#include "robot_config.h"
#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include <math.h>

#ifdef ROBOT_HOST_TEST                                /* chi dung khi kiem tra tren PC */
void robot_test_hook(const float q[5]);
#define TEST_HOOK(q) robot_test_hook(q)
#else
#define TEST_HOOK(q)
#endif

/* ============================== IN RA ============================== */
static void P(const char *s)  { hw_write(s, (uint32_t)strlen(s)); }
static void PL(const char *s) { P(s); P("\r\n"); }
static void PC(char c)        { hw_write(&c, 1); }
static void PI(long v)
{
  char b[12]; int n = 0; unsigned long u = v < 0 ? (unsigned long)(-v) : (unsigned long)v;
  do { b[n++] = (char)('0' + u % 10u); u /= 10u; } while (u && n < 11);
  if (v < 0) PC('-');
  while (n) PC(b[--n]);
}
static void PF(float v, int d)                       /* in so thuc d chu so thap phan */
{
  long sc = 1; for (int i = 0; i < d; i++) sc *= 10;
  float a = fabsf(v);
  long iv = (long)(a * (float)sc + 0.5f);
  if (v < 0 && iv) PC('-');
  PI(iv / sc);
  if (d) { PC('.'); long f = iv % sc; for (long m = sc / 10; m; m /= 10) { PC((char)('0' + (f / m) % 10)); } }
}

/* ============================== LUU TRU ============================== */
typedef struct { float pick[3]; float psiPick; float place[3]; float psiPlace; float gClose; } Task;
#define MAXT 6
typedef struct {
  uint16_t magic;
  float  center[5];     /* xung (us) khi khop o home (q = 0) */
  float  usPerDeg[5];   /* us / do */
  int8_t dir[5];        /* +1 / -1 */
  uint8_t nTasks;
  Task   task[MAXT];
  uint8_t hOk;          /* 1 = da hieu chuan camera */
  float  Hn[8];         /* homography pixel -> mm (chuan hoa u,v / 1000 ; x,y / 100) */
  float  cp[4][4];      /* 4 cap diem: u v (pixel)  x y (mm) */
  float  pickZ;         /* do cao TCP khi gap (mm) */
  float  bin[4][6];     /* o dat moi mau: x y z gKep dx dy */
} Store;
#define MAGIC 0xB10Eu
static Store st;

/* HIEU CHUAN MAC DINH SUY RA TU BANG DH + MO HINH SOLIDWORKS (giong ban Arduino):
 *  center = 1500 us (lap tay don o tu the home DH bang lenh Z), usPerDeg = 2000/180,
 *  dir: huong truc servo trong CAD so voi chieu duong khop DH (quy uoc: tang xung = quay theo chieu
 *  kim dong ho khi nhin vao mat horn):  M1 -1 | M2 -1 | M3 +1 | M4 -1 | M5 -1.  Sai chieu -> lenh Y k. */
static const int8_t DIR_CAD[5] = {-1, -1, +1, -1, -1};

static void setDefaults(void)
{
  memset(&st, 0, sizeof st);
  st.magic = MAGIC;
  for (int k = 0; k < 5; k++) { st.center[k] = 1500.0f; st.usPerDeg[k] = 2000.0f / 180.0f; st.dir[k] = DIR_CAD[k]; }
  static const Task def[4] = {                        /* 4 vat mau giong robot_arm_pick_place_demo.m */
    {{240, -110,  85},   0, {220,  120,  90},   0, 40},
    {{280,  -40, 110},  30, {200,  150,  80}, -45, 35},
    {{210, -150,  90}, -30, {270,   80, 130},  60, 45},
    {{300,   30, 100},  90, {200, -130,  75},   0, 30}};
  st.nTasks = 4;
  for (int i = 0; i < 4; i++) st.task[i] = def[i];
  st.hOk = 0; st.pickZ = 80.0f;
  static const float b[4][6] = {{230, 120, 80, 16, 30, 0}, {200, 160, 80, 16, 30, 0},
                                {270,  90, 80, 16, 30, 0}, {170, 190, 80, 16, 30, 0}};
  memcpy(st.bin, b, sizeof b);
}
static uint8_t saveStore(void) { return hw_store_save(&st, sizeof st); }

/* ============================== LOI ============================== */
static void printErr(uint8_t code)
{
  P("ERR ");
  switch (code) {
    case 1: case 2: case 3: case 4: P("q"); PI(code); PL(" vuot gioi han"); break;
    case 5:  PL("|q3 - q2| > 60 (khuyu gap/duoi qua muc)"); break;
    case 6:  PL("co tay thap hon 65 mm (cham mat ban)"); break;
    case 7:  PL("g ngoai [0, 56]"); break;
    case 10: PL("TCP qua gan truc de"); break;
    case 11: PL("ngoai tam voi"); break;
    case 20: PL("servo chua bat (gui A)"); break;
    case 21: PL("dang chuyen dong (gui S de dung)"); break;
    case 22: PL("lenh sai / thieu tham so"); break;
    case 23: PL("mau khong co (RED GREEN BLUE YELLOW)"); break;
    case 24: PL("chua hieu chuan camera (CP x4 roi CH)"); break;
    case 25: PL("IN_BIN vat nam trong o dat"); break;
    case 26: PL("khong ghi duoc Flash"); break;
    default: PI(code); PL("");
  }
}

/* ============================== SERVO ============================== */
static uint8_t attached = 0;
static float   qCur[5] = {0, 0, 0, 0, 0};             /* q1..q4, g (deg, 0 = home) */
static uint16_t usOut[5];

static uint16_t toMicros(int k, float qk)
{
  float us = st.center[k] + (float)st.dir[k] * st.usPerDeg[k] * qk;
  if (us < SERVO_US_MIN) us = SERVO_US_MIN;
  if (us > SERVO_US_MAX) us = SERVO_US_MAX;
  return (uint16_t)(us + 0.5f);
}
static void setUs(int k, uint16_t us) { usOut[k] = us; hw_servo_us((uint8_t)k, us); }
static void writeServos(void)
{
  if (!attached) return;
  for (int k = 0; k < 5; k++) setUs(k, toMicros(k, qCur[k]));
}
static void attachAll(void)                           /* bat lech tung servo -> khong keo dong qua 10 A */
{
  if (attached) { writeServos(); return; }
  attached = 1;
  for (int k = 0; k < 5; k++) {
    setUs(k, toMicros(k, qCur[k]));
    if (k < 4) hw_delay(ROBOT_ATTACH_STAGGER_MS);
  }
}
static void detachAll(void) { for (int k = 0; k < 5; k++) setUs(k, 0); attached = 0; }

/* ============================== QUY DAO QUINTIC ============================== */
enum { SEG_NONE, SEG_JOINT, SEG_LINE };
typedef struct { uint8_t type; float T; float qA[5], qB[5]; float pA[3], pB[3]; float psiA, psiB, gA, gB; } Seg;
static Seg seg;
static uint32_t segT0 = 0, lastTick = 0, lastKey = 0;
static uint8_t keyPrev = 0;
static float timeScale = 1.0f;

static uint8_t progRun = 0, progMode = 0;              /* 0 = chuong trinh P, 1 = 1 vat (O / V) */
static Task single;
static uint8_t progTask = 0, progStep = 0;
static uint8_t testRun = 0, testIdx = 0;
static int8_t  pendingBin = -1;
static uint8_t binCount[4] = {0, 0, 0, 0};

static float quintic(float t) { return t * t * t * (10.0f + t * (-15.0f + 6.0f * t)); }

static void lineSeg(Seg *s, const float pA[3], const float pB[3], float psiA, float psiB, float gA, float gB, float T)
{
  s->type = SEG_LINE; s->T = T;
  for (int k = 0; k < 3; k++) { s->pA[k] = pA[k]; s->pB[k] = pB[k]; }
  s->psiA = psiA; s->psiB = psiB; s->gA = gA; s->gB = gB;
}
static void homeSeg(Seg *s, const float qS[5], float T)
{
  s->type = SEG_JOINT; s->T = T;
  for (int k = 0; k < 5; k++) { s->qA[k] = qS[k]; s->qB[k] = 0.0f; }
}

/* doan thu 'step' (0..7) cua vat tk, bat dau tu qS */
static uint8_t makeStep(const Task *tk, uint8_t step, const float qS[5], Seg *s)
{
  float up[3] = {tk->pick[0], tk->pick[1], tk->pick[2] + HAPP};
  float lp[3] = {tk->place[0], tk->place[1], tk->place[2] + HAPP};
  float q[4]; uint8_t e;
  for (int k = 0; k < 5; k++) s->qA[k] = qS[k];
  switch (step) {
    case 0:                                           /* toi tren diem gap (noi suy khop) */
      if ((e = rk_ik(up, tk->psiPick, G_OPEN, q))) return e;
      s->type = SEG_JOINT; s->T = T_MOVE;
      for (int k = 0; k < 4; k++) s->qB[k] = q[k];
      s->qB[4] = G_OPEN; return 0;
    case 1: lineSeg(s, up, tk->pick, tk->psiPick, tk->psiPick, G_OPEN, G_OPEN, T_LINE); return 0;          /* ha */
    case 2: lineSeg(s, tk->pick, tk->pick, tk->psiPick, tk->psiPick, G_OPEN, tk->gClose, T_GRIP); return 0; /* khep */
    case 3: lineSeg(s, tk->pick, up, tk->psiPick, tk->psiPick, tk->gClose, tk->gClose, T_LINE); return 0;   /* nhac */
    case 4:                                           /* chuyen sang tren diem dat */
      if ((e = rk_ik(lp, tk->psiPlace, tk->gClose, q))) return e;
      s->type = SEG_JOINT; s->T = T_TRANSFER;
      for (int k = 0; k < 4; k++) s->qB[k] = q[k];
      s->qB[4] = tk->gClose; return 0;
    case 5: lineSeg(s, lp, tk->place, tk->psiPlace, tk->psiPlace, tk->gClose, tk->gClose, T_LINE); return 0; /* ha */
    case 6: lineSeg(s, tk->place, tk->place, tk->psiPlace, tk->psiPlace, tk->gClose, G_OPEN, T_GRIP); return 0; /* mo */
    case 7: lineSeg(s, tk->place, lp, tk->psiPlace, tk->psiPlace, G_OPEN, G_OPEN, T_LINE); return 0;      /* nhac */
  }
  return 22;
}

static uint8_t evalSeg(const Seg *s, float tau, float q[5])
{
  float u = quintic(tau);
  if (s->type == SEG_JOINT) {
    for (int k = 0; k < 5; k++) q[k] = s->qA[k] + (s->qB[k] - s->qA[k]) * u;
  } else {
    float p[3];
    for (int k = 0; k < 3; k++) p[k] = s->pA[k] + (s->pB[k] - s->pA[k]) * u;
    float g = s->gA + (s->gB - s->gA) * u;
    uint8_t e = rk_ik(p, s->psiA + (s->psiB - s->psiA) * u, g, q);
    if (e) return e;
    q[4] = g;
  }
  return rk_qok(q);
}
static uint8_t checkSeg(const Seg *s)                 /* kiem tra ca doan (17 mau) truoc khi chay */
{
  float q[5];
  for (int i = 0; i <= 16; i++) { uint8_t e = evalSeg(s, (float)i / 16.0f, q); if (e) return e; }
  return 0;
}

static const Task *curTask(void) { return progMode ? &single : &st.task[progTask]; }
static uint8_t nTaskRun(void)    { return progMode ? 1 : st.nTasks; }

static uint8_t checkProgram(uint8_t *badTask, uint8_t *badStep)   /* kiem tra TOAN BO truoc khi chay */
{
  float qS[5]; memcpy(qS, qCur, sizeof qS);
  Seg s;
  for (uint8_t t = 0; t < nTaskRun(); t++) {
    const Task *tk = progMode ? &single : &st.task[t];
    for (uint8_t i = 0; i < 8; i++) {
      *badTask = (uint8_t)(t + 1); *badStep = (uint8_t)(i + 1);
      uint8_t e = makeStep(tk, i, qS, &s); if (e) return e;
      e = checkSeg(&s); if (e) return e;
      evalSeg(&s, 1.0f, qS);
    }
  }
  homeSeg(&s, qS, T_MOVE); *badStep = 9;
  return checkSeg(&s);
}

static void startSeg(const Seg *s) { seg = *s; seg.T *= timeScale; segT0 = lastTick; }  /* dung luoi 20 ms */

static void stopAll(const char *why)
{
  seg.type = SEG_NONE; progRun = 0; testRun = 0; pendingBin = -1;
  P("STOP "); PL(why);
}

/* ---- lenh I: kiem tra chieu tung khop ---- */
static void printTestMsg(int k)
{
  switch (k) {
    case 0: PL("KHOP 1 (de, M1) +20 do: tay gap phai quay sang TRAI robot (nguoc kim dong ho nhin tu tren)"); break;
    case 1: PL("KHOP 2 (vai, M2) +20 do: canh tay tren phai NANG LEN"); break;
    case 2: PL("KHOP 3 (khuyu, M3) +20 do: cang tay phai NANG LEN"); break;
    case 3: PL("KHOP 4 (co tay, M4) +20 do: tay gap xoay THEO kim dong ho khi nhin tu co tay ra dau ngon"); break;
    default: PL("KHOP 5 (kep, M5) +20 do: hai ngon phai KHEP LAI"); break;
  }
}
static uint8_t testNext(void)
{
  if (testIdx > 10) return 0;
  Seg s; memset(&s, 0, sizeof s);
  s.type = SEG_JOINT; s.T = (testIdx == 0) ? 2.0f : 1.5f;
  for (int j = 0; j < 5; j++) { s.qA[j] = qCur[j]; s.qB[j] = 0.0f; }
  if (testIdx > 0 && (testIdx % 2) == 1) { int k = (testIdx - 1) / 2; s.qB[k] = 20.0f; printTestMsg(k); }
  uint8_t e = checkSeg(&s);
  if (e) { printErr(e); return 0; }
  startSeg(&s); testIdx++;
  return 1;
}

/* goi moi 20 ms */
static void tick(void)
{
  if (seg.type == SEG_NONE) return;
  float tau = (float)(hw_millis() - segT0) / (seg.T * 1000.0f);
  if (tau > 1.0f) tau = 1.0f;
  float q[5];
  uint8_t e = evalSeg(&seg, tau, q);
  if (e) { printErr(e); stopAll("loi quy dao"); return; }
  memcpy(qCur, q, sizeof q);
  writeServos();
  TEST_HOOK(qCur);
  if (tau < 1.0f) return;
  /* het doan */
  if (testRun) {
    if (!testNext()) {
      testRun = 0; seg.type = SEG_NONE;
      PL("Xong kiem tra. Khop nao quay NGUOC mo ta -> gui Y k (k = so khop). Lech home vai do -> E k d.");
      PL("DONE");
    }
    return;
  }
  if (!progRun) { seg.type = SEG_NONE; PL("DONE"); return; }
  Seg s; float qS[5]; memcpy(qS, qCur, sizeof qS);
  progStep++;
  if (progStep >= 8) { progStep = 0; progTask++; }
  if (progTask < nTaskRun()) {
    if (progStep == 0) { P("VAT "); PI(progTask + 1); PL(""); }
    if ((e = makeStep(curTask(), progStep, qS, &s))) { printErr(e); stopAll("loi IK"); return; }
    startSeg(&s);
  } else if (progTask == nTaskRun()) {
    homeSeg(&s, qS, T_MOVE); startSeg(&s); progTask++;                 /* ve home */
  } else {
    seg.type = SEG_NONE; progRun = 0;
    if (pendingBin >= 0) { binCount[pendingBin]++; pendingBin = -1; }
    PL("DONE");
  }
}

static uint8_t runProgram(uint8_t mode)
{
  if (!attached) { printErr(20); return 0; }
  if (seg.type != SEG_NONE) { printErr(21); return 0; }
  progMode = mode;
  if (nTaskRun() == 0) { printErr(22); return 0; }
  uint8_t bt = 0, bs = 0, e = checkProgram(&bt, &bs);
  if (e) { P("Vat "); PI(bt); P(", buoc "); PI(bs); P(": "); printErr(e); return 0; }
  progTask = 0; progStep = 0; progRun = 1;
  Seg s; e = makeStep(curTask(), 0, qCur, &s);
  if (e) { printErr(e); progRun = 0; return 0; }
  PL("OK"); PL("VAT 1");
  startSeg(&s);
  return 1;
}

static void runSingle(Seg *s)                         /* 1 doan don (J X L G H) */
{
  if (!attached) { printErr(20); return; }
  if (seg.type != SEG_NONE) { printErr(21); return; }
  uint8_t e = checkSeg(s);
  if (e) { printErr(e); return; }
  progRun = 0; PL("OK"); startSeg(s);
}

/* ============================== CAMERA ============================== */
static const char *const COLOR_NAME[4] = {"RED", "GREEN", "BLUE", "YELLOW"};

static int colorIndex(const char *t)
{
  for (int i = 0; i < 4; i++) {
    const char *a = COLOR_NAME[i], *b = t; int same = 1;
    while (*a || *b) { if (toupper((unsigned char)*a) != toupper((unsigned char)*b)) { same = 0; break; } a++; b++; }
    if (same) return i;
  }
  return -1;
}

static uint8_t solveH(void)                           /* homography tu 4 cap diem (DLT 8x8, Gauss chon tru) */
{
  float A[8][9];
  for (int i = 0; i < 4; i++) {
    float u = st.cp[i][0] / 1000.0f, v = st.cp[i][1] / 1000.0f, x = st.cp[i][2] / 100.0f, y = st.cp[i][3] / 100.0f;
    float r1[9] = {u, v, 1, 0, 0, 0, -u * x, -v * x, x};
    float r2[9] = {0, 0, 0, u, v, 1, -u * y, -v * y, y};
    for (int j = 0; j < 9; j++) { A[2 * i][j] = r1[j]; A[2 * i + 1][j] = r2[j]; }
  }
  for (int c = 0; c < 8; c++) {
    int piv = c;
    for (int r = c + 1; r < 8; r++) if (fabsf(A[r][c]) > fabsf(A[piv][c])) piv = r;
    if (fabsf(A[piv][c]) < 1e-7f) return 0;
    if (piv != c) for (int j = 0; j < 9; j++) { float t = A[c][j]; A[c][j] = A[piv][j]; A[piv][j] = t; }
    for (int r = 0; r < 8; r++) {
      if (r == c) continue;
      float f = A[r][c] / A[c][c];
      for (int j = c; j < 9; j++) A[r][j] -= f * A[c][j];
    }
  }
  for (int i = 0; i < 8; i++) st.Hn[i] = A[i][8] / A[i][i];
  return 1;
}

static void pxToMm(float u, float v, float *x, float *y)
{
  const float *h = st.Hn; u /= 1000.0f; v /= 1000.0f;
  float w = h[6] * u + h[7] * v + 1.0f;
  *x = 100.0f * (h[0] * u + h[1] * v + h[2]) / w;
  *y = 100.0f * (h[3] * u + h[4] * v + h[5]) / w;
}

static void printCam(void)
{
  P("Camera: "); PL(st.hOk ? "DA hieu chuan" : "CHUA hieu chuan (CP x4 roi CH)");
  for (int i = 0; i < 4; i++) {
    P("CP "); PI(i + 1);
    for (int j = 0; j < 4; j++) { PC(' '); PF(st.cp[i][j], 1); }
    PL("");
  }
  P("ZP "); PF(st.pickZ, 1); PL("");
  for (int i = 0; i < 4; i++) {
    P("B "); P(COLOR_NAME[i]);
    for (int j = 0; j < 6; j++) { PC(' '); PF(st.bin[i][j], 1); }
    P("  da dat "); PI(binCount[i]); PL("");
  }
}

static uint8_t visionPick(const char *col, float u, float v)
{
  int ci = colorIndex(col);
  if (ci < 0) { printErr(23); return 0; }
  if (!st.hOk) { printErr(24); return 0; }
  float x, y; pxToMm(u, v, &x, &y);
  for (int b = 0; b < 4; b++)                         /* vat dang nam trong o dat -> bo qua */
    for (int j = 0; j <= binCount[b]; j++) {
      float bx = st.bin[b][0] + j * st.bin[b][4], by = st.bin[b][1] + j * st.bin[b][5];
      if (hypotf(x - bx, y - by) < 35.0f) { printErr(25); return 0; }
    }
  single.pick[0] = x; single.pick[1] = y; single.pick[2] = st.pickZ; single.psiPick = 0;
  single.place[0] = st.bin[ci][0] + binCount[ci] * st.bin[ci][4];
  single.place[1] = st.bin[ci][1] + binCount[ci] * st.bin[ci][5];
  single.place[2] = st.bin[ci][2]; single.psiPlace = 0; single.gClose = st.bin[ci][3];
  P("VAT "); P(COLOR_NAME[ci]);
  P(" pixel ("); PF(u, 0); PC(','); PF(v, 0);
  P(") -> robot ("); PF(x, 1); PC(','); PF(y, 1);
  P(") -> dat ("); PF(single.place[0], 1); PC(','); PF(single.place[1], 1); PL(")");
  if (!runProgram(1)) return 0;
  pendingBin = (int8_t)ci;
  return 1;
}

/* ============================== LENH ============================== */
static char  lineBuf[128]; static uint16_t lineLen = 0;
static float arg[12]; static uint8_t nArg = 0;

static void parseArgs(char *s)
{
  nArg = 0;
  char *tk = strtok(s, " ,\t");
  while (tk && nArg < 12) { arg[nArg++] = strtof(tk, NULL); tk = strtok(NULL, " ,\t"); }
}

static void printQ(void)
{
  float p[3]; rk_fk(qCur, qCur[4], p);
  P("q = "); for (int k = 0; k < 4; k++) { PF(qCur[k], 2); PC(' '); }
  P("| g = "); PF(qCur[4], 1);
  P(" | TCP = "); for (int k = 0; k < 3; k++) { PF(p[k], 1); PC(' '); }
  P("| servo "); P(attached ? "BAT" : "TAT");
  PL(seg.type == SEG_NONE ? " | dung" : " | dang chay");
}

static void printTask(int i)
{
  const Task *t = &st.task[i];
  P("T "); PI(i + 1);
  for (int k = 0; k < 3; k++) { PC(' '); PF(t->pick[k], 1); }
  PC(' '); PF(t->psiPick, 1);
  for (int k = 0; k < 3; k++) { PC(' '); PF(t->place[k], 1); }
  PC(' '); PF(t->psiPlace, 1); PC(' '); PF(t->gClose, 1); PL("");
}

static void printHelp(void)
{
  PL("Lenh: M A D H J X L G O P S ? F | hieu chuan DH: Z I Y E | thu cong: U C K W R | T N Q | camera: V B CP CH CV PX ZP ZB");
  PL("Lan dau: Z (lap tay don o home) -> I (kiem tra chieu) -> H -> P");
  PL("Vi du: A | H | J 20 10 -10 -30 0 | X 240 -110 135 0 0 | O 240 -110 85 0 220 120 90 0 40 | P");
}

static void handleCam(const char *w, char *rest)      /* V, B, CP, CH, CV, PX, ZP, ZB */
{
  if (!strcmp(w, "V") || !strcmp(w, "B")) {
    char *col = strtok(rest, " ,\t");
    if (!col) { printErr(22); return; }
    char *r = strtok(NULL, "");
    char empty[1] = {0};
    parseArgs(r ? r : empty);
    if (w[0] == 'V') {
      if (nArg < 2) { printErr(22); return; }
      if (!attached) { printErr(20); return; }
      visionPick(col, arg[0], arg[1]);
    } else {
      int ci = colorIndex(col);
      if (ci < 0 || nArg < 4) { printErr(ci < 0 ? 23 : 22); return; }
      for (int j = 0; j < 6 && j < nArg; j++) st.bin[ci][j] = arg[j];
      PL("OK (gui W de luu)");
    }
    return;
  }
  parseArgs(rest);
  if (!strcmp(w, "CP")) {
    if (nArg < 5 || arg[0] < 1 || arg[0] > 4) { printErr(22); return; }
    for (int j = 0; j < 4; j++) st.cp[(int)arg[0] - 1][j] = arg[1 + j];
    PL("OK");
  } else if (!strcmp(w, "CH")) {
    if (!solveH()) { st.hOk = 0; PL("ERR 4 diem bi thang hang / trung nhau"); return; }
    st.hOk = 1;
    float e = 0;
    for (int i = 0; i < 4; i++) {
      float x, y; pxToMm(st.cp[i][0], st.cp[i][1], &x, &y);
      float d = hypotf(x - st.cp[i][2], y - st.cp[i][3]);
      if (d > e) e = d;
    }
    P("OK homography, sai so tai 4 diem: "); PF(e, 3); PL(" mm (gui W de luu)");
  } else if (!strcmp(w, "CV")) {
    printCam();
  } else if (!strcmp(w, "PX")) {
    if (nArg < 2 || !st.hOk) { printErr(st.hOk ? 22 : 24); return; }
    float x, y; pxToMm(arg[0], arg[1], &x, &y);
    float p[3] = {x, y, st.pickZ}, q[4];
    uint8_t e = rk_ik(p, 0, 0, q);
    P("PX -> x = "); PF(x, 1); P(" y = "); PF(y, 1);
    PL(e ? " (robot KHONG voi toi)" : " (robot voi toi)");
  } else if (!strcmp(w, "ZP")) {
    if (nArg >= 1) st.pickZ = arg[0];
    P("OK ZP = "); PF(st.pickZ, 1); PL("");
  } else if (!strcmp(w, "ZB")) {
    memset(binCount, 0, sizeof binCount);
    PL("OK xoa dem o dat");
  } else printErr(22);
}

static void handle(char *line)
{
  while (*line == ' ') line++;
  if (!line[0]) return;
  if (line[0] == '?') { printQ(); return; }
  char word[4] = {0}; int n = 0;
  while (line[n] && line[n] != ' ' && line[n] != ',' && n < 3) { word[n] = (char)toupper((unsigned char)line[n]); n++; }
  char *rest = line + n;
  if (n == 2 || n == 3 || word[0] == 'V' || word[0] == 'B') { handleCam(word, rest); return; }
  char c = word[0];
  parseArgs(rest);
  Seg s; memset(&s, 0, sizeof s);
  float q[4]; uint8_t e;
  switch (c) {
    case 'M': printHelp(); break;
    case 'A': attachAll(); PL("OK servo BAT"); break;
    case 'D': stopAll(""); detachAll(); PL("OK servo TAT"); break;
    case 'S': stopAll("theo lenh"); break;
    case 'H': homeSeg(&s, qCur, nArg >= 1 ? arg[0] : 2.0f); runSingle(&s); break;
    case 'J':
      if (nArg < 5) { printErr(22); break; }
      s.type = SEG_JOINT; s.T = nArg >= 6 ? arg[5] : 2.0f;
      for (int k = 0; k < 5; k++) { s.qA[k] = qCur[k]; s.qB[k] = arg[k]; }
      runSingle(&s); break;
    case 'X':
      if (nArg < 5) { printErr(22); break; }
      if ((e = rk_ik(arg, arg[3], arg[4], q))) { printErr(e); break; }
      s.type = SEG_JOINT; s.T = nArg >= 6 ? arg[5] : 2.0f;
      for (int k = 0; k < 4; k++) { s.qA[k] = qCur[k]; s.qB[k] = q[k]; }
      s.qA[4] = qCur[4]; s.qB[4] = arg[4];
      runSingle(&s); break;
    case 'L': {
      if (nArg < 5) { printErr(22); break; }
      float p0[3]; rk_fk(qCur, qCur[4], p0);
      lineSeg(&s, p0, arg, qCur[3], arg[3], qCur[4], arg[4], nArg >= 6 ? arg[5] : 1.0f);
      runSingle(&s); break; }
    case 'G': {
      if (nArg < 1) { printErr(22); break; }
      float p0[3]; rk_fk(qCur, qCur[4], p0);
      lineSeg(&s, p0, p0, qCur[3], qCur[3], qCur[4], arg[0], nArg >= 2 ? arg[1] : T_GRIP);
      runSingle(&s); break; }
    case 'O':
      if (nArg < 9) { printErr(22); break; }
      for (int k = 0; k < 3; k++) { single.pick[k] = arg[k]; single.place[k] = arg[4 + k]; }
      single.psiPick = arg[3]; single.psiPlace = arg[7]; single.gClose = arg[8];
      runProgram(1); break;
    case 'P': runProgram(0); break;
    case 'F': if (nArg >= 1 && arg[0] > 0.1f) timeScale = arg[0]; P("OK F = "); PF(timeScale, 2); PL(""); break;
    case 'U': {
      if (nArg < 2 || arg[0] < 1 || arg[0] > 5) { printErr(22); break; }
      int k = (int)arg[0] - 1; int us = (int)arg[1];
      if (us < SERVO_US_MIN) us = SERVO_US_MIN;
      if (us > SERVO_US_MAX) us = SERVO_US_MAX;
      stopAll("hieu chuan");
      setUs(k, (uint16_t)us);
      P("OK servo "); PI(k + 1); P(" = "); PI(us); PL(" us");
      break; }
    case 'C':
      if (nArg < 4 || arg[0] < 1 || arg[0] > 5) { printErr(22); break; }
      { int k = (int)arg[0] - 1; st.center[k] = arg[1]; st.usPerDeg[k] = arg[2]; st.dir[k] = arg[3] < 0 ? -1 : 1; }
      PL("OK (gui W de luu)"); break;
    case 'K':
      for (int k = 0; k < 5; k++) {
        P("C "); PI(k + 1); PC(' '); PF(st.center[k], 1); PC(' '); PF(st.usPerDeg[k], 3); PC(' '); PI(st.dir[k]); PL("");
      }
      break;
    case 'W':                                         /* xoa sector Flash ~1 s -> chi khi robot dung yen */
      if (seg.type != SEG_NONE) { printErr(21); break; }
      if (saveStore()) PL("OK da luu Flash"); else printErr(26);
      break;
    case 'R': setDefaults(); PL("OK mac dinh theo DH/CAD (gui W de luu)"); break;
    case 'Z':                                         /* lap tay don: moi servo o giua hanh trinh = home DH */
      stopAll("lap tay don");
      for (int k = 0; k < 5; k++) { st.center[k] = 1500.0f; qCur[k] = 0.0f; }
      saveStore(); attachAll(); writeServos();
      PL("OK 5 servo dang giu 1500 us = tu the HOME cua bang DH (q = 0, g = 0).");
      PL("Noi long vit tay don tung khop, dat robot dung tu the home roi siet lai:");
      PL("  de: tay gap chia thang ra truoc | canh tay tren: nang 49.77 do so voi mat ngang");
      PL("  cang tay: chui xuong 45.51 do | co tay: ngang, khong xoay | kep: mo het");
      PL("Lech vai do do rang truc servo (25 rang = 14.4 do/rang): khong can lap lai, dung E k d.");
      break;
    case 'I':
      if (!attached) { printErr(20); break; }
      if (seg.type != SEG_NONE) { printErr(21); break; }
      progRun = 0; testIdx = 0; testRun = 1;
      PL("OK kiem tra chieu: ve home, roi lan luot tung khop +20 do va quay lai. Gui S de dung.");
      if (!testNext()) testRun = 0;
      break;
    case 'Y':
      if (nArg < 1 || arg[0] < 1 || arg[0] > 5) { printErr(22); break; }
      if (seg.type != SEG_NONE) { printErr(21); break; }
      { int k = (int)arg[0] - 1; st.dir[k] = (int8_t)-st.dir[k]; saveStore(); writeServos();
        P("OK dao chieu khop "); PI(k + 1); P(", dir = "); PI(st.dir[k]); PL(" (da luu). Gui I de kiem tra lai."); }
      break;
    case 'E':
      if (nArg < 2 || arg[0] < 1 || arg[0] > 5 || fabsf(arg[1]) > 30.0f) { printErr(22); break; }
      if (seg.type != SEG_NONE) { printErr(21); break; }
      { int k = (int)arg[0] - 1;
        st.center[k] += (float)st.dir[k] * st.usPerDeg[k] * arg[1];
        saveStore(); writeServos();
        P("OK home khop "); PI(k + 1); P(" dich "); PF(arg[1], 1); P(" do, center = "); PF(st.center[k], 1); PL(" us (da luu)"); }
      break;
    case 'T':
      if (nArg < 10 || arg[0] < 1 || arg[0] > MAXT) { printErr(22); break; }
      { Task *t = &st.task[(int)arg[0] - 1];
        for (int k = 0; k < 3; k++) { t->pick[k] = arg[1 + k]; t->place[k] = arg[5 + k]; }
        t->psiPick = arg[4]; t->psiPlace = arg[8]; t->gClose = arg[9];
        if ((uint8_t)arg[0] > st.nTasks) st.nTasks = (uint8_t)arg[0]; }
      PL("OK"); break;
    case 'N': if (nArg >= 1 && arg[0] >= 0 && arg[0] <= MAXT) st.nTasks = (uint8_t)arg[0]; PL("OK"); break;
    case 'Q': for (int i = 0; i < st.nTasks; i++) printTask(i); break;
    default: printErr(22);
  }
}

/* ============================== VONG CHINH ============================== */
void Robot_Init(void)
{
  hw_init();
  if (!hw_store_load(&st, sizeof st) || st.magic != MAGIC) setDefaults();
  P(ROBOT_FW_NAME); PL("");
  PL("ROBOT ARM 4 DOF READY");
  printHelp();
#if ROBOT_AUTO_ATTACH
  attachAll();
  PL("servo BAT (AUTO_ATTACH)");
#else
  PL("Servo dang TAT. Dat tay gan tu the home roi gui A (hoac Z khi lap tay don).");
#endif
  lastTick = hw_millis();
}

void Robot_Loop(void)
{
  int ch;
  while ((ch = hw_getc()) >= 0) {
    if (ch == '\n' || ch == '\r') { if (lineLen) { lineBuf[lineLen] = 0; handle(lineBuf); lineLen = 0; } }
    else if (lineLen < sizeof(lineBuf) - 1u) lineBuf[lineLen++] = (char)ch;
  }
#if ROBOT_USE_KEY
  uint8_t key = hw_key();
  if (key && !keyPrev && hw_millis() - lastKey > 300u) {   /* nut KEY vua nhan: chay chuong trinh P / dung */
    lastKey = hw_millis();
    if (seg.type != SEG_NONE) stopAll("nut KEY");
    else { if (!attached) attachAll(); runProgram(0); }
  }
  keyPrev = key;
#endif
  uint32_t now = hw_millis();
  if (now - lastTick >= ROBOT_TICK_MS) {
    lastTick = now;
    tick();
    hw_led(attached && !(seg.type != SEG_NONE && ((now / 200u) & 1u)));  /* sang = bat, nhay = dang chay */
  }
  hw_poll();
}
