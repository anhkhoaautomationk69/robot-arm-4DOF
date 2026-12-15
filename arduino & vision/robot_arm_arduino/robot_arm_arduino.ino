/*
  ROBOT ARM 4 DOF - FIRMWARE ARDUINO (chay doc lap, khong can MATLAB)
  ---------------------------------------------------------------------------
  Port tu 5 file MATLAB trong thu muc kinematics:
    robot_arm_fk_fast.m  -> fk()      dong hoc thuan (cong thuc dong)
    robot_arm_ik.m       -> ik()      dong hoc nguoc giai tich, toan bo bang atan2
    robot_arm_q_ok.m     -> qOk()     kiem tra gioi han khop + do cao co tay
    (robot_arm_dh.m, robot_arm_jacobian.m dung de phan tich/kiem chung tren may tinh,
     servo chi nhan lenh vi tri nen khong can nap vao Arduino.)
  va logic quy dao cua robot_arm_pick_place_demo.m:
    - noi suy QUINTIC tung goc khop cho doan di chuyen tu do
    - noi suy QUINTIC theo DUONG THANG cua TCP (IK moi chu ky) cho doan ha / nhac / khep / mo
  Chu ky dieu khien 50 Hz (20 ms) = tan so xung servo.
  Kenh PCA / servo: k = 1..5 trong cac lenh U, C tuong ung M1..M5 (CH0..CH4).

  PHAN CUNG (theo so do RobotArm_4DOF.SchDoc):
    Arduino Mega 2560 + mach PCA9685 16 kenh (I2C 0x40), 5 servo MG996R:
      Mega D20 (SDA) -> PCA SDA,  D21 (SCL) -> PCA SCL,  D8 -> PCA OE,  Mega 5V -> PCA VCC, GND chung
      PCA CH0 = M1 de (q1),  CH1 = M2 vai chinh (q2),  CH2 = M3 vai phu / keo khuyu (q3),
      CH3 = M4 co tay (q4),  CH4 = M5 kep gap (g)
      Nguon to ong 5 V 10 A -> cau chi 10 A -> V+ (cau dau) PCA9685; COM -> GND chung voi Mega.
      KHONG noi +5V_SERVO vao chan 5V cua Mega khi cam USB.
    Chi dung thu vien Wire co san (khong can cai them thu vien PCA9685).

  GIAO TIEP SERIAL 115200 baud, moi lenh 1 dong (Serial Monitor: chon "Newline"):
    M                          in danh sach lenh
    A / D                      bat / tha servo (chan OE cua PCA9685)
    H [T]                      ve home trong T giay (mac dinh 2)
    J q1 q2 q3 q4 g [T]        di chuyen den goc khop (deg), noi suy quintic
    X x y z psi g [T]          di den diem TCP (mm, khung de {0}) bang IK, noi suy quintic khop
    L x y z psi g [T]          di THANG den diem TCP (IK moi chu ky)
    G g [T]                    chi khep / mo tay gap (TCP dung yen)
    O px py pz psP lx ly lz psL gc   GAP 1 VAT tai (px,py,pz) xoay psP, DAT tai (lx,ly,lz) xoay psL,
                               kep g = gc  (lenh nay do chuong trinh camera gui)
    P                          chay chuong trinh pick and place mau (danh sach vat T)
    S                          dung khan cap (giu nguyen vi tri)
    ?                          trang thai: q, g, TCP
    F f                        he so thoi gian (f = 2: cham gap doi)
    U k us                     hieu chuan: xuat thang xung us (500..2500) cho servo k (1..5)
    C k center usPerDeg dir    hieu chuan servo k: xung tai home, us/do, huong (+1/-1)
    K                          in hieu chuan     W  luu hieu chuan + danh sach vat vao EEPROM
    R                          khoi phuc mac dinh (chua luu)
    T k px py pz psP lx ly lz psL gc   dat vat thu k (1..6) cho chuong trinh P
    N n                        so vat dung trong chuong trinh P     Q  in danh sach vat
  CAMERA (camera_detect_color_code_robot.py gui lenh V):
    V MAU cx cy                gap vat MAU (RED/GREEN/BLUE/YELLOW) camera thay tai pixel (cx, cy)
                               -> doi sang mm bang homography -> dat vao o cua mau do
    CP i u v x y               cap diem hieu chuan i (1..4): pixel (u, v) <-> robot (x, y) mm
    CH                         tinh homography tu 4 cap diem      CV  in hieu chuan camera + o dat
    PX u v                     thu doi pixel -> mm (khong chay robot)
    ZP z                       do cao TCP khi gap (mm)       ZB  xoa dem so vat trong cac o dat
    B MAU x y z g [dx dy]      dat o dat cua MAU: vi tri, goc kep g, buoc dich cho vat sau
  Tra loi: "OK ..." khi nhan lenh, "DONE" khi chuyen dong xong, "ERR ..." khi loi.
*/

#include <Wire.h>
#include <EEPROM.h>
#include <math.h>

// ============================== 1) CAU HINH ==============================
const uint8_t PCA_ADDR   = 0x40;                // dia chi I2C PCA9685
const uint8_t PCA_CH[5]  = {0, 1, 2, 3, 4};      // kenh: q1 de, q2 vai chinh, q3 vai phu (khuyu), q4 co tay, g kep
const uint8_t PCA_OE_PIN = 8;                    // D8 -> OE (LOW = xuat xung, HIGH = tat het servo)
const float   PCA_OSC_HZ = 25000000.0f;          // tan so dao dong PCA9685 (thuong 25-27 MHz; sai lech
                                                 //  se duoc bu het khi hieu chuan us/do bang lenh C)
const float   SERVO_HZ   = 50.0f;                // tan so xung servo
#define USE_BUTTON 0                             // so do khong co nut; =1 neu gan them nut vao BUTTON_PIN
const uint8_t BUTTON_PIN = 2;                    // nut chay chuong trinh P (noi GND)
#define AUTO_ATTACH 0      // 0 = servo khong chay khi bat nguon (an toan khi CHUA hieu chuan)
                           // 1 = bat nguon la ve home ngay (dung sau khi da hieu chuan)
const unsigned long TICK_MS = 20;                // 50 Hz
const float HAPP   = 50.0f;                      // do cao tiep can / nhac (mm)
const float G_OPEN = 0.0f;                       // tay gap mo
const float T_MOVE = 1.5f, T_LINE = 1.0f, T_GRIP = 0.6f, T_TRANSFER = 2.0f;  // giay

// ============================== 2) THAM SO ROBOT (giong MATLAB) ==============================
const float LD1 = 100.3867f, LD2 = 2.5f, LA2 = 125.0f, LA3 = 125.0f;
const float E2H = 49.77f, E3H = -45.5121f;       // goc nang canh tay tren / cang tay o home (deg)
const float R2D = 57.2957795f, D2R = 0.0174532925f;
const float LIM[4] = {90, 60, 60, 90};           // |q1..q4| (deg)
const float EPS = 1e-3f;

// ============================== 3) HIEU CHUAN + DANH SACH VAT ==============================
struct Task { float pick[3]; float psiPick; float place[3]; float psiPlace; float gClose; };
const uint8_t MAXT = 6;
struct Store {
  uint16_t magic;
  float center[5];     // xung (us) khi khop o home (q = 0)
  float usPerDeg[5];   // us / do
  int8_t dir[5];       // +1 / -1: chieu quay so voi chieu duong cua q
  uint8_t nTasks;
  Task task[MAXT];
  // ----- camera (camera_detect_color_code.py) -----
  uint8_t hOk;          // 1 = da hieu chuan camera
  float Hn[8];          // homography pixel -> mm (chuan hoa: u,v / 1000 ; x,y / 100)
  float cp[4][4];       // 4 cap diem hieu chuan: u v (pixel)  x y (mm, khung {0})
  float pickZ;          // do cao TCP khi gap (tam vat, mm)
  float bin[4][6];      // o dat cho tung mau: x y z gKep dx dy (vat sau dich them dx, dy)
};
const uint16_t MAGIC = 0xB10D;
Store st;

void setDefaults() {
  st.magic = MAGIC;
  for (uint8_t k = 0; k < 5; k++) { st.center[k] = 1500; st.usPerDeg[k] = 2000.0f / 180.0f; st.dir[k] = 1; }
  // 4 vat mau (giong robot_arm_pick_place_demo.m), khung de {0}, mm / deg
  const Task def[4] = {
    {{240, -110,  85},   0, {220,  120,  90},   0, 40},
    {{280,  -40, 110},  30, {200,  150,  80}, -45, 35},
    {{210, -150,  90}, -30, {270,   80, 130},  60, 45},
    {{300,   30, 100},  90, {200, -130,  75},   0, 30}};
  st.nTasks = 4;
  for (uint8_t i = 0; i < 4; i++) st.task[i] = def[i];
  // camera: chua hieu chuan; o dat mac dinh cho RED GREEN BLUE YELLOW (giong ten trong file camera)
  st.hOk = 0; st.pickZ = 80;
  const float b[4][6] = {{230, 120, 80, 16, 30, 0}, {200, 160, 80, 16, 30, 0},
                         {270,  90, 80, 16, 30, 0}, {170, 190, 80, 16, 30, 0}};
  for (uint8_t i = 0; i < 4; i++) for (uint8_t j = 0; j < 6; j++) st.bin[i][j] = b[i][j];
}

// ============================== 4) DONG HOC (port tu MATLAB) ==============================
float d5(float g) {                                // khoang co tay -> TCP, phu thuoc goc tay gap
  if (g < 0) g = 0;
  if (g > 56) g = 56;
  return 140.9718f + 30.0f * (sin((30.0f + g) * D2R) - 0.5f);
}

float wrap180(float a) { while (a > 180) a -= 360; while (a <= -180) a += 360; return a; }

// robot_arm_fk_fast: q[4] (deg), g -> p[3] TCP (mm, khung {0})
void fk(const float q[4], float g, float p[3]) {
  float e2 = (E2H + q[1]) * D2R, e3 = (E3H + q[2]) * D2R;
  float c1 = cos(q[0] * D2R), s1 = sin(q[0] * D2R);
  float r = LA2 * cos(e2) + LA3 * cos(e3) + d5(g);
  p[0] = r * c1 - LD2 * s1;
  p[1] = r * s1 + LD2 * c1;
  p[2] = LD1 + LA2 * sin(e2) + LA3 * sin(e3);
}

// robot_arm_q_ok: 0 = hop le, khac 0 = ma loi
uint8_t qOk(const float q[5]) {
  for (uint8_t k = 0; k < 4; k++) if (fabs(q[k]) > LIM[k] + EPS) return k + 1;   // 1..4
  if (fabs(q[2] - q[1]) > 60 + EPS) return 5;                                   // khuyu gap/duoi qua
  float hW = LD1 + LA2 * sin((49.770f + q[1]) * D2R) + LA3 * sin((-45.512f + q[2]) * D2R);
  if (hW < 65 - EPS) return 6;                                                  // cham mat ban
  if (q[4] < -EPS || q[4] > 56 + EPS) return 7;                                 // tay gap
  return 0;
}

// robot_arm_ik (khuyu len, toan bo atan2): p, psi (= q4), g -> q[4]. 0 = OK
uint8_t ik(const float p[3], float psi, float g, float q[4]) {
  float rho2 = p[0] * p[0] + p[1] * p[1];
  if (rho2 <= LD2 * LD2) return 10;                                  // TCP qua gan truc de
  float r  = sqrt(rho2 - LD2 * LD2);
  float q1 = atan2(p[1], p[0]) - atan2(LD2, r);                     // 1) goc de
  float rw = r - d5(g), hw = p[2] - LD1;                            // 2) tam co tay
  float c  = (rw * rw + hw * hw - LA2 * LA2 - LA3 * LA3) / (2 * LA2 * LA3);
  if (c > 1.0f + 1e-6f || c < -1.0f - 1e-6f) return 11;           // ngoai tam voi
  if (c > 1) c = 1;
  if (c < -1) c = -1;
  float s  = -sqrt(1 - c * c);                                     // 3) khuyu LEN
  float e2 = atan2(hw, rw) - atan2(LA3 * s, LA2 + LA3 * c);
  float e3 = e2 + atan2(s, c);
  q[0] = wrap180(q1 * R2D);
  q[1] = wrap180(e2 * R2D - E2H);
  q[2] = wrap180(e3 * R2D - E3H);
  q[3] = wrap180(psi);                                             // 4) xoay co tay
  return 0;
}

void printErr(uint8_t code) {
  Serial.print(F("ERR "));
  switch (code) {
    case 1: case 2: case 3: case 4: Serial.print(F("q")); Serial.print(code); Serial.println(F(" vuot gioi han")); break;
    case 5:  Serial.println(F("|q3 - q2| > 60 (khuyu gap/duoi qua muc)")); break;
    case 6:  Serial.println(F("co tay thap hon 65 mm (cham mat ban)")); break;
    case 7:  Serial.println(F("g ngoai [0, 56]")); break;
    case 10: Serial.println(F("TCP qua gan truc de")); break;
    case 11: Serial.println(F("ngoai tam voi")); break;
    case 20: Serial.println(F("servo chua bat (gui A)")); break;
    case 21: Serial.println(F("dang chuyen dong (gui S de dung)")); break;
    case 22: Serial.println(F("lenh sai / thieu tham so")); break;
    case 23: Serial.println(F("mau khong co (RED GREEN BLUE YELLOW)")); break;
    case 24: Serial.println(F("chua hieu chuan camera (CP x4 roi CH)")); break;
    case 25: Serial.println(F("IN_BIN vat nam trong o dat")); break;
    default: Serial.println(code);
  }
}

// ============================== 5) SERVO QUA PCA9685 ==============================
bool attached = false;
float qCur[5] = {0, 0, 0, 0, 0};                     // q1..q4, g hien tai (deg, 0 = home)
int usOut[5] = {0, 0, 0, 0, 0};                      // xung dang xuat (us), 0 = tat
uint8_t pcaPre = 121;                                // gia tri prescale

void pcaWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(PCA_ADDR); Wire.write(reg); Wire.write(val); Wire.endTransmission();
}
void pcaInit() {
  pinMode(PCA_OE_PIN, OUTPUT); digitalWrite(PCA_OE_PIN, HIGH);   // tat xung trong luc khoi dong
  Wire.begin(); Wire.setClock(400000);
  pcaPre = (uint8_t)(PCA_OSC_HZ / (4096.0f * SERVO_HZ) - 0.5f);  // round(osc/(4096 f)) - 1
  pcaWrite(0x00, 0x10);            // MODE1: sleep (moi doi prescale duoc)
  pcaWrite(0xFE, pcaPre);          // PRESCALE
  pcaWrite(0x00, 0x20);            // MODE1: thuc day, tu tang dia chi thanh ghi
  delay(1);
  pcaWrite(0x00, 0xA0);            // MODE1: restart + auto-increment
  pcaWrite(0x01, 0x04);            // MODE2: dau ra totem-pole
  for (uint8_t k = 0; k < 5; k++) {                              // tat het kenh
    Wire.beginTransmission(PCA_ADDR); Wire.write(0x06 + 4 * PCA_CH[k]);
    Wire.write(0); Wire.write(0); Wire.write(0); Wire.write(0x10); Wire.endTransmission();
  }
}
void pcaSetUs(uint8_t k, int us) {                   // xuat xung us cho servo k (0..4)
  float tick = us * 4096.0f * (PCA_OSC_HZ / (4096.0f * (pcaPre + 1))) / 1e6f;
  uint16_t off = (uint16_t)(tick + 0.5f);
  if (off > 4095) off = 4095;
  Wire.beginTransmission(PCA_ADDR); Wire.write(0x06 + 4 * PCA_CH[k]);
  Wire.write(0); Wire.write(0); Wire.write(off & 0xFF); Wire.write(off >> 8); Wire.endTransmission();
  usOut[k] = us;
}

int toMicros(uint8_t k, float qk) {
  float us = st.center[k] + st.dir[k] * st.usPerDeg[k] * qk;
  if (us < 500) us = 500;
  if (us > 2500) us = 2500;
  return (int)(us + 0.5f);
}
void writeServos() {
  if (!attached) return;
  for (uint8_t k = 0; k < 5; k++) pcaSetUs(k, toMicros(k, qCur[k]));
}
void attachAll() {                                    // dat xung truoc roi moi bat OE -> khong giat
  attached = true; writeServos();
  digitalWrite(PCA_OE_PIN, LOW);
}
void detachAll() { digitalWrite(PCA_OE_PIN, HIGH); attached = false; }   // servo tha long

// ============================== 6) QUY DAO QUINTIC ==============================
// Doan JOINT: q noi suy bac 5 qA -> qB.  Doan LINE: TCP di thang pA -> pB (psi, g noi suy), IK moi chu ky.
enum SegType { SEG_NONE, SEG_JOINT, SEG_LINE };
struct Seg { uint8_t type; float T; float qA[5], qB[5]; float pA[3], pB[3]; float psiA, psiB, gA, gB; };
Seg seg;
unsigned long segT0 = 0;
unsigned long lastTick = 0, lastBtn = 0;    // nhip 50 Hz
float timeScale = 1.0f;

// chuong trinh: danh sach vat -> moi vat 8 doan, cuoi cung ve home
bool progRun = false;            // dang chay chuong trinh
uint8_t progMode = 0;            // 0 = chuong trinh P (danh sach vat), 1 = 1 vat (lenh O)
Task single;                     // vat cua lenh O
uint8_t progTask = 0, progStep = 0;

float quintic(float tau) { return tau * tau * tau * (10 + tau * (-15 + 6 * tau)); }
void lineSeg(Seg &s, const float pA[3], const float pB[3], float psiA, float psiB, float gA, float gB, float T);

// tao doan thu 'step' cua vat 'tk', bat dau tu trang thai qS. Tra 0 = OK, khac = ma loi
uint8_t makeStep(const Task &tk, uint8_t step, const float qS[5], Seg &s) {
  float up[3] = {tk.pick[0], tk.pick[1], tk.pick[2] + HAPP};
  float lp[3] = {tk.place[0], tk.place[1], tk.place[2] + HAPP};
  float q[4]; uint8_t e;
  for (uint8_t k = 0; k < 5; k++) s.qA[k] = qS[k];
  switch (step) {
    case 0:  // toi tren diem gap (noi suy khop)
      if ((e = ik(up, tk.psiPick, G_OPEN, q))) return e;
      s.type = SEG_JOINT; s.T = T_MOVE;
      for (uint8_t k = 0; k < 4; k++) s.qB[k] = q[k];
      s.qB[4] = G_OPEN; return 0;
    case 1: lineSeg(s, up, tk.pick, tk.psiPick, tk.psiPick, G_OPEN, G_OPEN, T_LINE); return 0;          // ha xuong
    case 2: lineSeg(s, tk.pick, tk.pick, tk.psiPick, tk.psiPick, G_OPEN, tk.gClose, T_GRIP); return 0;  // khep
    case 3: lineSeg(s, tk.pick, up, tk.psiPick, tk.psiPick, tk.gClose, tk.gClose, T_LINE); return 0;    // nhac
    case 4:  // chuyen sang tren diem dat (noi suy khop)
      if ((e = ik(lp, tk.psiPlace, tk.gClose, q))) return e;
      s.type = SEG_JOINT; s.T = T_TRANSFER;
      for (uint8_t k = 0; k < 4; k++) s.qB[k] = q[k];
      s.qB[4] = tk.gClose; return 0;
    case 5: lineSeg(s, lp, tk.place, tk.psiPlace, tk.psiPlace, tk.gClose, tk.gClose, T_LINE); return 0; // ha
    case 6: lineSeg(s, tk.place, tk.place, tk.psiPlace, tk.psiPlace, tk.gClose, G_OPEN, T_GRIP); return 0; // mo
    case 7: lineSeg(s, tk.place, lp, tk.psiPlace, tk.psiPlace, G_OPEN, G_OPEN, T_LINE); return 0;      // nhac
  }
  return 22;
}

void lineSeg(Seg &s, const float pA[3], const float pB[3], float psiA, float psiB, float gA, float gB, float T) {
  s.type = SEG_LINE; s.T = T;
  for (uint8_t k = 0; k < 3; k++) { s.pA[k] = pA[k]; s.pB[k] = pB[k]; }
  s.psiA = psiA; s.psiB = psiB; s.gA = gA; s.gB = gB;
}

void homeSeg(Seg &s, const float qS[5], float T) {
  s.type = SEG_JOINT; s.T = T;
  for (uint8_t k = 0; k < 5; k++) { s.qA[k] = qS[k]; s.qB[k] = 0; }
}

// tinh q tai tau (0..1) cua doan s. 0 = OK
uint8_t evalSeg(const Seg &s, float tau, float q[5]) {
  float u = quintic(tau);
  if (s.type == SEG_JOINT) {
    for (uint8_t k = 0; k < 5; k++) q[k] = s.qA[k] + (s.qB[k] - s.qA[k]) * u;
  } else {
    float p[3];
    for (uint8_t k = 0; k < 3; k++) p[k] = s.pA[k] + (s.pB[k] - s.pA[k]) * u;
    float g = s.gA + (s.gB - s.gA) * u;
    uint8_t e = ik(p, s.psiA + (s.psiB - s.psiA) * u, g, q);
    if (e) return e;
    q[4] = g;
  }
  return qOk(q);
}

// diem cuoi cua doan (de lam diem bat dau doan sau)
uint8_t endOf(const Seg &s, float q[5]) { return evalSeg(s, 1.0f, q); }

// kiem tra ca doan truoc khi chay (lay 16 mau)
uint8_t checkSeg(const Seg &s) {
  float q[5];
  for (uint8_t i = 0; i <= 16; i++) { uint8_t e = evalSeg(s, i / 16.0f, q); if (e) return e; }
  return 0;
}

const Task &curTask() { return progMode ? single : st.task[progTask]; }
uint8_t nTaskRun() { return progMode ? 1 : st.nTasks; }

// kiem tra TOAN BO chuong trinh truoc khi robot chay
uint8_t checkProgram(uint8_t &badTask, uint8_t &badStep) {
  float qS[5]; for (uint8_t k = 0; k < 5; k++) qS[k] = qCur[k];
  Seg s;
  for (uint8_t t = 0; t < nTaskRun(); t++) {
    const Task &tk = progMode ? single : st.task[t];
    for (uint8_t i = 0; i < 8; i++) {
      badTask = t + 1; badStep = i + 1;
      uint8_t e = makeStep(tk, i, qS, s); if (e) return e;
      e = checkSeg(s); if (e) return e;
      endOf(s, qS);
    }
  }
  homeSeg(s, qS, T_MOVE); badStep = 9;
  return checkSeg(s);
}

// bat dau doan tai moc nhip gan nhat -> moi doan khop dung luoi 20 ms (giong MATLAB)
void startSeg(const Seg &s) { seg = s; seg.T *= timeScale; segT0 = lastTick; }

int8_t pendingBin = -1;                 // o dat dang cho (tang dem khi DONE)
uint8_t binCount[4] = {0, 0, 0, 0};     // so vat da dat trong o cua moi mau
void clearPending() { pendingBin = -1; }
void stopAll(const __FlashStringHelper *why) {
  seg.type = SEG_NONE; progRun = false; clearPending();
  Serial.print(F("STOP ")); Serial.println(why);
}

// goi moi 20 ms
void tick() {
  if (seg.type == SEG_NONE) return;
  float tau = (millis() - segT0) / (seg.T * 1000.0f);
  if (tau > 1) tau = 1;
  float q[5];
  uint8_t e = evalSeg(seg, tau, q);
  if (e) { printErr(e); stopAll(F("loi quy dao")); return; }
  for (uint8_t k = 0; k < 5; k++) qCur[k] = q[k];
  writeServos();
  if (tau < 1) return;
  // het doan
  if (!progRun) { seg.type = SEG_NONE; Serial.println(F("DONE")); return; }
  Seg s; float qS[5]; for (uint8_t k = 0; k < 5; k++) qS[k] = qCur[k];
  progStep++;
  if (progStep >= 8) { progStep = 0; progTask++; }
  if (progTask < nTaskRun()) {
    if (progStep == 0) { Serial.print(F("VAT ")); Serial.println(progTask + 1); }
    if ((e = makeStep(curTask(), progStep, qS, s))) { printErr(e); stopAll(F("loi IK")); return; }
    startSeg(s);
  } else if (progTask == nTaskRun()) {
    homeSeg(s, qS, T_MOVE); startSeg(s); progTask++;       // ve home
  } else {
    seg.type = SEG_NONE; progRun = false;
    if (pendingBin >= 0) { binCount[pendingBin]++; pendingBin = -1; }
    Serial.println(F("DONE"));
  }
}

bool runProgram(uint8_t mode) {
  if (!attached) { printErr(20); return false; }
  if (seg.type != SEG_NONE) { printErr(21); return false; }
  progMode = mode;
  if (nTaskRun() == 0) { printErr(22); return false; }
  uint8_t bt, bs, e = checkProgram(bt, bs);
  if (e) { Serial.print(F("Vat ")); Serial.print(bt); Serial.print(F(", buoc ")); Serial.print(bs); Serial.print(F(": ")); printErr(e); return false; }
  progTask = 0; progStep = 0; progRun = true;
  Seg s; uint8_t e2 = makeStep(curTask(), 0, qCur, s);
  if (e2) { printErr(e2); progRun = false; return false; }
  Serial.println(F("OK")); Serial.println(F("VAT 1"));
  startSeg(s);
  return true;
}

// ============================== 6b) CAMERA: PIXEL -> ROBOT + O DAT THEO MAU ==============================
// File camera_detect_color_code.py tim tam khoi mau (center_x, center_y) pixel va ten mau.
// Laptop gui "V <MAU> <cx> <cy>"; Arduino doi pixel -> (x, y) mm tren mat be bang homography,
// gap tai z = pickZ, dat vao o cua mau do (vat sau dich them dx, dy).
const char *const COLOR_NAME[4] = {"RED", "GREEN", "BLUE", "YELLOW"};

int8_t colorIndex(const char *t) {
  for (uint8_t i = 0; i < 4; i++) {
    const char *a = COLOR_NAME[i]; const char *b = t; bool same = true;
    while (*a || *b) { if (toupper(*a) != toupper(*b)) { same = false; break; } a++; b++; }
    if (same) return i;
  }
  return -1;
}

// giai homography tu 4 cap diem (DLT 8x8, khu Gauss co chon tru). true = OK
bool solveH() {
  float A[8][9];
  for (uint8_t i = 0; i < 4; i++) {
    float u = st.cp[i][0] / 1000.0f, v = st.cp[i][1] / 1000.0f, x = st.cp[i][2] / 100.0f, y = st.cp[i][3] / 100.0f;
    float r1[9] = {u, v, 1, 0, 0, 0, -u * x, -v * x, x};
    float r2[9] = {0, 0, 0, u, v, 1, -u * y, -v * y, y};
    for (uint8_t j = 0; j < 9; j++) { A[2 * i][j] = r1[j]; A[2 * i + 1][j] = r2[j]; }
  }
  for (uint8_t c = 0; c < 8; c++) {
    uint8_t piv = c;
    for (uint8_t r = c + 1; r < 8; r++) if (fabs(A[r][c]) > fabs(A[piv][c])) piv = r;
    if (fabs(A[piv][c]) < 1e-7f) return false;
    if (piv != c) for (uint8_t j = 0; j < 9; j++) { float t = A[c][j]; A[c][j] = A[piv][j]; A[piv][j] = t; }
    for (uint8_t r = 0; r < 8; r++) {
      if (r == c) continue;
      float f = A[r][c] / A[c][c];
      for (uint8_t j = c; j < 9; j++) A[r][j] -= f * A[c][j];
    }
  }
  for (uint8_t i = 0; i < 8; i++) st.Hn[i] = A[i][8] / A[i][i];
  return true;
}

void pxToMm(float u, float v, float &x, float &y) {
  const float *h = st.Hn; u /= 1000.0f; v /= 1000.0f;
  float w = h[6] * u + h[7] * v + 1.0f;
  x = 100.0f * (h[0] * u + h[1] * v + h[2]) / w;
  y = 100.0f * (h[3] * u + h[4] * v + h[5]) / w;
}

void printCam() {
  Serial.print(F("Camera: ")); Serial.println(st.hOk ? F("DA hieu chuan") : F("CHUA hieu chuan (CP x4 roi CH)"));
  for (uint8_t i = 0; i < 4; i++) {
    Serial.print(F("CP ")); Serial.print(i + 1);
    for (uint8_t j = 0; j < 4; j++) { Serial.print(' '); Serial.print(st.cp[i][j], 1); }
    Serial.println();
  }
  Serial.print(F("ZP ")); Serial.println(st.pickZ, 1);
  for (uint8_t i = 0; i < 4; i++) {
    Serial.print(F("B ")); Serial.print(COLOR_NAME[i]);
    for (uint8_t j = 0; j < 6; j++) { Serial.print(' '); Serial.print(st.bin[i][j], 1); }
    Serial.print(F("  da dat ")); Serial.println(binCount[i]);
  }
}

// lenh V: gap vat camera thay. tra true neu robot bat dau chay
bool visionPick(const char *col, float u, float v) {
  int8_t ci = colorIndex(col);
  if (ci < 0) { printErr(23); return false; }
  if (!st.hOk) { printErr(24); return false; }
  float x, y; pxToMm(u, v, x, y);
  for (uint8_t b = 0; b < 4; b++)                          // vat nam trong o dat -> bo qua
    for (uint8_t j = 0; j <= binCount[b]; j++) {
      float bx = st.bin[b][0] + j * st.bin[b][4], by = st.bin[b][1] + j * st.bin[b][5];
      if (hypot(x - bx, y - by) < 35) { printErr(25); return false; }
    }
  single.pick[0] = x; single.pick[1] = y; single.pick[2] = st.pickZ; single.psiPick = 0;
  single.place[0] = st.bin[ci][0] + binCount[ci] * st.bin[ci][4];
  single.place[1] = st.bin[ci][1] + binCount[ci] * st.bin[ci][5];
  single.place[2] = st.bin[ci][2]; single.psiPlace = 0; single.gClose = st.bin[ci][3];
  Serial.print(F("VAT ")); Serial.print(COLOR_NAME[ci]);
  Serial.print(F(" pixel (")); Serial.print(u, 0); Serial.print(','); Serial.print(v, 0);
  Serial.print(F(") -> robot (")); Serial.print(x, 1); Serial.print(','); Serial.print(y, 1);
  Serial.print(F(") -> dat (")); Serial.print(single.place[0], 1); Serial.print(','); Serial.print(single.place[1], 1);
  Serial.println(')');
  if (!runProgram(1)) return false;
  pendingBin = ci;
  return true;
}

// ============================== 7) LENH SERIAL ==============================
char buf[96]; uint8_t blen = 0;
float arg[12]; uint8_t nArg = 0;

void parseArgs(char *s) {
  nArg = 0; char *tk = strtok(s, " ,\t");
  while (tk && nArg < 12) { arg[nArg++] = atof(tk); tk = strtok(NULL, " ,\t"); }
}

void printQ() {
  float p[3]; fk(qCur, qCur[4], p);
  Serial.print(F("q = ")); for (uint8_t k = 0; k < 4; k++) { Serial.print(qCur[k], 2); Serial.print(' '); }
  Serial.print(F("| g = ")); Serial.print(qCur[4], 1);
  Serial.print(F(" | TCP = ")); for (uint8_t k = 0; k < 3; k++) { Serial.print(p[k], 1); Serial.print(' '); }
  Serial.print(F("| servo ")); Serial.print(attached ? F("BAT") : F("TAT"));
  Serial.println(seg.type == SEG_NONE ? F(" | dung") : F(" | dang chay"));
}

void printTask(uint8_t i) {
  const Task &t = st.task[i];
  Serial.print(F("T ")); Serial.print(i + 1);
  for (uint8_t k = 0; k < 3; k++) { Serial.print(' '); Serial.print(t.pick[k], 1); }
  Serial.print(' '); Serial.print(t.psiPick, 1);
  for (uint8_t k = 0; k < 3; k++) { Serial.print(' '); Serial.print(t.place[k], 1); }
  Serial.print(' '); Serial.print(t.psiPlace, 1); Serial.print(' '); Serial.println(t.gClose, 1);
}

void printHelp() {
  Serial.println(F("Lenh: M A D H J X L G O P S ? F U C K W R T N Q | camera: V B CP CH CV PX ZP ZB"));
  Serial.println(F("Vi du: A | H | J 20 10 -10 -30 0 | X 240 -110 135 0 0 | O 240 -110 85 0 220 120 90 0 40 | P"));
}

// tao 1 doan chuyen dong don (J, X, L, G, H) va chay
void runSingle(Seg &s) {
  if (!attached) { printErr(20); return; }
  if (seg.type != SEG_NONE) { printErr(21); return; }
  uint8_t e = checkSeg(s);
  if (e) { printErr(e); return; }
  progRun = false; Serial.println(F("OK")); startSeg(s);
}

// lenh camera: V, B, CP, CH, CV, PX, ZP, ZB
void handleCam(const char *w, char *rest) {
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
      int8_t ci = colorIndex(col);
      if (ci < 0 || nArg < 4) { printErr(ci < 0 ? 23 : 22); return; }
      for (uint8_t j = 0; j < 6 && j < nArg; j++) st.bin[ci][j] = arg[j];
      Serial.println(F("OK (gui W de luu)"));
    }
    return;
  }
  parseArgs(rest);
  if (!strcmp(w, "CP")) {                       // CP i u v x y
    if (nArg < 5 || arg[0] < 1 || arg[0] > 4) { printErr(22); return; }
    for (uint8_t j = 0; j < 4; j++) st.cp[(uint8_t)arg[0] - 1][j] = arg[1 + j];
    Serial.println(F("OK"));
  } else if (!strcmp(w, "CH")) {                // tinh homography tu 4 cap diem
    if (!solveH()) { st.hOk = 0; Serial.println(F("ERR 4 diem bi thang hang / trung nhau")); return; }
    st.hOk = 1;
    float e = 0;
    for (uint8_t i = 0; i < 4; i++) {
      float x, y; pxToMm(st.cp[i][0], st.cp[i][1], x, y);
      float d = hypot(x - st.cp[i][2], y - st.cp[i][3]);
      if (d > e) e = d;
    }
    Serial.print(F("OK homography, sai so tai 4 diem: ")); Serial.print(e, 3); Serial.println(F(" mm (gui W de luu)"));
  } else if (!strcmp(w, "CV")) {
    printCam();
  } else if (!strcmp(w, "PX")) {                // PX u v: doi thu pixel -> mm
    if (nArg < 2 || !st.hOk) { printErr(st.hOk ? 22 : 24); return; }
    float x, y; pxToMm(arg[0], arg[1], x, y);
    float p[3] = {x, y, st.pickZ}, q[4];
    uint8_t e = ik(p, 0, 0, q);
    Serial.print(F("PX -> x = ")); Serial.print(x, 1); Serial.print(F(" y = ")); Serial.print(y, 1);
    Serial.println(e ? F(" (robot KHONG voi toi)") : F(" (robot voi toi)"));
  } else if (!strcmp(w, "ZP")) {
    if (nArg >= 1) st.pickZ = arg[0];
    Serial.print(F("OK ZP = ")); Serial.println(st.pickZ, 1);
  } else if (!strcmp(w, "ZB")) {
    for (uint8_t i = 0; i < 4; i++) binCount[i] = 0;
    Serial.println(F("OK xoa dem o dat"));
  } else printErr(22);
}

void handle(char *line) {
  while (*line == ' ') line++;
  if (!line[0]) return;
  if (line[0] == '?') { printQ(); return; }
  // tu lenh dau tien (1-2 chu cai) + phan con lai
  char word[4] = {0}; uint8_t n = 0;
  while (line[n] && line[n] != ' ' && line[n] != ',' && n < 3) { word[n] = toupper(line[n]); n++; }
  char *rest = line + n;
  if (n == 2 || n == 3 || word[0] == 'V' || word[0] == 'B') { handleCam(word, rest); return; }
  char c = word[0];
  parseArgs(rest);
  Seg s; float q[4]; uint8_t e;
  switch (c) {
    case 'M': printHelp(); break;
    case 'A': attachAll(); Serial.println(F("OK servo BAT")); break;
    case 'D': stopAll(F("")); detachAll(); Serial.println(F("OK servo TAT")); break;
    case 'S': stopAll(F("theo lenh")); break;
    case 'H': homeSeg(s, qCur, nArg >= 1 ? arg[0] : 2.0f); runSingle(s); break;
    case 'J':
      if (nArg < 5) { printErr(22); break; }
      s.type = SEG_JOINT; s.T = nArg >= 6 ? arg[5] : 2.0f;
      for (uint8_t k = 0; k < 5; k++) { s.qA[k] = qCur[k]; s.qB[k] = arg[k]; }
      runSingle(s); break;
    case 'X':
      if (nArg < 5) { printErr(22); break; }
      if ((e = ik(arg, arg[3], arg[4], q))) { printErr(e); break; }
      s.type = SEG_JOINT; s.T = nArg >= 6 ? arg[5] : 2.0f;
      for (uint8_t k = 0; k < 4; k++) { s.qA[k] = qCur[k]; s.qB[k] = q[k]; }
      s.qA[4] = qCur[4]; s.qB[4] = arg[4];
      runSingle(s); break;
    case 'L': {
      if (nArg < 5) { printErr(22); break; }
      float p0[3]; fk(qCur, qCur[4], p0);
      lineSeg(s, p0, arg, qCur[3], arg[3], qCur[4], arg[4], nArg >= 6 ? arg[5] : 1.0f);
      runSingle(s); break; }
    case 'G': {
      if (nArg < 1) { printErr(22); break; }
      float p0[3]; fk(qCur, qCur[4], p0);
      lineSeg(s, p0, p0, qCur[3], qCur[3], qCur[4], arg[0], nArg >= 2 ? arg[1] : T_GRIP);
      runSingle(s); break; }
    case 'O':
      if (nArg < 9) { printErr(22); break; }
      for (uint8_t k = 0; k < 3; k++) { single.pick[k] = arg[k]; single.place[k] = arg[4 + k]; }
      single.psiPick = arg[3]; single.psiPlace = arg[7]; single.gClose = arg[8];
      runProgram(1); break;
    case 'P': runProgram(0); break;
    case 'F': if (nArg >= 1 && arg[0] > 0.1f) timeScale = arg[0]; Serial.print(F("OK F = ")); Serial.println(timeScale); break;
    case 'U': {
      if (nArg < 2 || arg[0] < 1 || arg[0] > 5) { printErr(22); break; }
      uint8_t k = (uint8_t)arg[0] - 1; int us = constrain((int)arg[1], 500, 2500);
      stopAll(F("hieu chuan"));
      pcaSetUs(k, us); digitalWrite(PCA_OE_PIN, LOW);
      Serial.print(F("OK servo ")); Serial.print(k + 1); Serial.print(F(" = ")); Serial.print(us); Serial.println(F(" us"));
      break; }
    case 'C':
      if (nArg < 4 || arg[0] < 1 || arg[0] > 5) { printErr(22); break; }
      { uint8_t k = (uint8_t)arg[0] - 1; st.center[k] = arg[1]; st.usPerDeg[k] = arg[2]; st.dir[k] = arg[3] < 0 ? -1 : 1; }
      Serial.println(F("OK (gui W de luu)")); break;
    case 'K':
      for (uint8_t k = 0; k < 5; k++) {
        Serial.print(F("C ")); Serial.print(k + 1); Serial.print(' '); Serial.print(st.center[k], 1);
        Serial.print(' '); Serial.print(st.usPerDeg[k], 3); Serial.print(' '); Serial.println(st.dir[k]);
      }
      break;
    case 'W': EEPROM.put(0, st); Serial.println(F("OK da luu EEPROM")); break;
    case 'R': setDefaults(); Serial.println(F("OK mac dinh (gui W de luu)")); break;
    case 'T':
      if (nArg < 10 || arg[0] < 1 || arg[0] > MAXT) { printErr(22); break; }
      { Task &t = st.task[(uint8_t)arg[0] - 1];
        for (uint8_t k = 0; k < 3; k++) { t.pick[k] = arg[1 + k]; t.place[k] = arg[5 + k]; }
        t.psiPick = arg[4]; t.psiPlace = arg[8]; t.gClose = arg[9];
        if ((uint8_t)arg[0] > st.nTasks) st.nTasks = (uint8_t)arg[0]; }
      Serial.println(F("OK")); break;
    case 'N': if (nArg >= 1 && arg[0] >= 0 && arg[0] <= MAXT) st.nTasks = (uint8_t)arg[0]; Serial.println(F("OK")); break;
    case 'Q': for (uint8_t i = 0; i < st.nTasks; i++) printTask(i); break;
    default: printErr(22);
  }
}

// ============================== 8) SETUP / LOOP ==============================
void setup() {
  Serial.begin(115200);
  pcaInit();
#if USE_BUTTON
  pinMode(BUTTON_PIN, INPUT_PULLUP);
#endif
  EEPROM.get(0, st);
  if (st.magic != MAGIC) setDefaults();
  Serial.println(F("ROBOT ARM 4 DOF READY"));
  printHelp();
#if AUTO_ATTACH
  attachAll();                      // ve home ngay (servo nhay ve home, dat tay gan home truoc)
  Serial.println(F("servo BAT (AUTO_ATTACH)"));
#else
  Serial.println(F("Servo dang TAT. Dat tay gan tu the home roi gui A."));
#endif
}

void loop() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { if (blen) { buf[blen] = 0; handle(buf); blen = 0; } }
    else if (blen < sizeof(buf) - 1) buf[blen++] = ch;
  }
#if USE_BUTTON
  if (digitalRead(BUTTON_PIN) == LOW && millis() - lastBtn > 500) {     // nut: chay chuong trinh P
    lastBtn = millis();
    if (seg.type != SEG_NONE) stopAll(F("nut bam"));
    else { if (!attached) attachAll(); runProgram(0); }
  }
#endif
  unsigned long now = millis();
  if (now - lastTick >= TICK_MS) { lastTick = now; tick(); }
}
