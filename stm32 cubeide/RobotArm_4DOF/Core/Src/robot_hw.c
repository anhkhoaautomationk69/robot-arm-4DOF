/*
 * robot_hw.c - PHAN CUNG STM32F411 BlackPill cho Robot Arm 4 DOF (so do RobotArm_STM32_Servo_V2_3)
 * ---------------------------------------------------------------------------
 *  - PWM servo: TIM3_CH2 (PB5, M1), TIM4_CH1..CH4 (PB6..PB9, M2..M5), 50 Hz, phan giai 1 us.
 *    File nay TU cau hinh TIM3/TIM4 va 5 chan (thanh ghi truc tiep), tu tinh prescaler theo xung nhip
 *    thuc te (HCLK 96 MHz hay 100 MHz deu dung) -> CCR = do rong xung tinh bang us.
 *  - USB CDC (cong COM ao qua cong USB-C cua BlackPill): nhan qua Robot_UsbRx() (goi trong usbd_cdc_if.c),
 *    gui qua dem vong + CDC_Transmit_FS().
 *  - Luu hieu chuan: sector Flash CUOI cung (F411CE 512 KB -> sector 7, 0x08060000).
 *  - LED PC13, nut KEY PA0 tren BlackPill.
 */
#include "main.h"
#include "usbd_cdc_if.h"
#include "robot_hw.h"
#include "robot_app.h"
#include "robot_config.h"
#include <string.h>

extern USBD_HandleTypeDef hUsbDeviceFS;

/* ============================== PWM SERVO ============================== */
/* k = 0..4 -> thanh ghi CCR tuong ung */
static volatile uint32_t *const CCR[5] = {
  &TIM3->CCR2,   /* M1 de        PB5 */
  &TIM4->CCR1,   /* M2 vai chinh PB6 */
  &TIM4->CCR2,   /* M3 vai phu   PB7 */
  &TIM4->CCR3,   /* M4 co tay    PB8 */
  &TIM4->CCR4    /* M5 kep       PB9 */
};

static uint32_t timerClockHz(void)
{
  uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
  /* timer APB1 chay gap doi PCLK1 neu bo chia APB1 khac 1 */
  return (RCC->CFGR & RCC_CFGR_PPRE1_2) ? 2u * pclk1 : pclk1;
}

static void pwmInit(void)
{
  GPIO_InitTypeDef g = {0};
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_TIM3_CLK_ENABLE();
  __HAL_RCC_TIM4_CLK_ENABLE();

  /* chan: PB5 = TIM3_CH2 (AF2), PB6..PB9 = TIM4_CH1..CH4 (AF2) */
  g.Mode = GPIO_MODE_AF_PP; g.Pull = GPIO_NOPULL; g.Speed = GPIO_SPEED_FREQ_LOW;
  g.Pin = GPIO_PIN_5; g.Alternate = GPIO_AF2_TIM3;
  HAL_GPIO_Init(GPIOB, &g);
  g.Pin = GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_8 | GPIO_PIN_9; g.Alternate = GPIO_AF2_TIM4;
  HAL_GPIO_Init(GPIOB, &g);

  uint32_t psc = timerClockHz() / 1000000u - 1u;     /* 1 tick = 1 us */
  TIM_TypeDef *t[2] = {TIM3, TIM4};
  for (int i = 0; i < 2; i++) {
    t[i]->CR1 = 0;
    t[i]->PSC = psc;
    t[i]->ARR = SERVO_PERIOD_US - 1u;                 /* 20 ms */
  }
  /* PWM mode 1 + preload. CCR = 0 -> khong co xung -> servo tha long (giong OE = HIGH ban PCA) */
  TIM3->CCMR1 = (TIM3->CCMR1 & ~(TIM_CCMR1_OC2M | TIM_CCMR1_CC2S)) | TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2PE;
  TIM3->CCR2 = 0;
  TIM3->CCER |= TIM_CCER_CC2E;
  TIM4->CCMR1 = TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1PE | TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2PE;
  TIM4->CCMR2 = TIM_CCMR2_OC3M_2 | TIM_CCMR2_OC3M_1 | TIM_CCMR2_OC3PE | TIM_CCMR2_OC4M_2 | TIM_CCMR2_OC4M_1 | TIM_CCMR2_OC4PE;
  TIM4->CCR1 = TIM4->CCR2 = TIM4->CCR3 = TIM4->CCR4 = 0;
  TIM4->CCER |= TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC4E;
  for (int i = 0; i < 2; i++) {
    t[i]->EGR = TIM_EGR_UG;                           /* nap PSC/ARR */
    t[i]->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
  }
}

void hw_servo_us(uint8_t k, uint16_t us)
{
  if (k < 5) *CCR[k] = us;                            /* CCR tinh bang us (0 = tat) */
}

/* ============================== LED / KEY ============================== */
static void ioInit(void)
{
  GPIO_InitTypeDef g = {0};
#if ROBOT_USE_LED
  __HAL_RCC_GPIOC_CLK_ENABLE();
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);  /* tat */
  g.Pin = GPIO_PIN_13; g.Mode = GPIO_MODE_OUTPUT_PP; g.Pull = GPIO_NOPULL; g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &g);
#endif
#if ROBOT_USE_KEY
  __HAL_RCC_GPIOA_CLK_ENABLE();
  g.Pin = GPIO_PIN_0; g.Mode = GPIO_MODE_INPUT; g.Pull = GPIO_PULLUP; g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &g);
#endif
}

void hw_led(uint8_t on)
{
#if ROBOT_USE_LED
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, on ? GPIO_PIN_RESET : GPIO_PIN_SET);  /* LED PC13 sang o muc thap */
#else
  (void)on;
#endif
}

uint8_t hw_key(void)
{
#if ROBOT_USE_KEY
  return HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_RESET;
#else
  return 0;
#endif
}

/* ============================== THOI GIAN ============================== */
uint32_t hw_millis(void) { return HAL_GetTick(); }
void hw_delay(uint32_t ms)
{
  uint32_t t0 = HAL_GetTick();
  while (HAL_GetTick() - t0 < ms) hw_poll();          /* van day du lieu USB trong luc cho */
}

/* ============================== USB CDC ============================== */
#define RX_SIZE 512u
#define TX_SIZE 2048u
static volatile uint8_t  rxBuf[RX_SIZE];
static volatile uint16_t rxHead = 0, rxTail = 0;
static uint8_t  txBuf[TX_SIZE];
static uint16_t txHead = 0, txTail = 0;
static uint8_t  txPkt[64];

/* goi tu CDC_Receive_FS (ngat USB) */
void Robot_UsbRx(const uint8_t *buf, uint32_t len)
{
  for (uint32_t i = 0; i < len; i++) {
    uint16_t n = (uint16_t)((rxHead + 1u) % RX_SIZE);
    if (n == rxTail) break;                           /* day -> bo */
    rxBuf[rxHead] = buf[i];
    rxHead = n;
  }
}

int hw_getc(void)
{
  if (rxTail == rxHead) return -1;
  int c = rxBuf[rxTail];
  rxTail = (uint16_t)((rxTail + 1u) % RX_SIZE);
  return c;
}

void hw_write(const char *s, uint32_t n)
{
  for (uint32_t i = 0; i < n; i++) {
    uint16_t nx = (uint16_t)((txHead + 1u) % TX_SIZE);
    if (nx == txTail) return;                         /* day (laptop chua mo cong) -> bo */
    txBuf[txHead] = (uint8_t)s[i];
    txHead = nx;
  }
}

void hw_poll(void)
{
  if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED || hUsbDeviceFS.pClassData == NULL) {
    txTail = txHead;                                  /* chua cam USB -> xoa dem */
    return;
  }
  if (txTail == txHead) return;
  uint16_t n = 0, t = txTail;
  while (t != txHead && n < 63u) { txPkt[n++] = txBuf[t]; t = (uint16_t)((t + 1u) % TX_SIZE); }
  if (CDC_Transmit_FS(txPkt, n) == USBD_OK) txTail = t;   /* BUSY -> gui lai lan sau */
}

/* ============================== LUU FLASH ============================== */
/* sector cuoi: 256 KB -> S5 0x08020000, 384 KB -> S6 0x08040000, 512 KB -> S7 0x08060000 (moi sector 128 KB) */
#define STORE_TAG 0x524F4254u   /* 'ROBT' */
extern uint32_t _sidata, _sdata, _edata;              /* tu file linker cua CubeIDE */

uint32_t hw_flash_info(uint32_t *addr)
{
  uint32_t kb = *(const uint16_t *)FLASHSIZE_BASE;
  if (kb < 256u || kb > 512u) kb = 512u;
  if (addr) *addr = FLASH_BASE + kb * 1024u - 128u * 1024u;
  return kb;
}

static uint32_t checksum(const uint8_t *p, uint32_t n)
{
  uint32_t s = 0x12345678u ^ n;
  for (uint32_t i = 0; i < n; i++) s = (s << 5) + s + p[i];
  return s;
}

uint8_t hw_store_load(void *p, uint32_t n)
{
  uint32_t a; hw_flash_info(&a);
  const uint32_t *h = (const uint32_t *)a;
  if (h[0] != STORE_TAG || h[1] != n) return 0;
  const uint8_t *d = (const uint8_t *)(a + 12u);
  if (h[2] != checksum(d, n)) return 0;
  memcpy(p, d, n);
  return 1;
}

uint8_t hw_store_save(const void *p, uint32_t n)
{
  uint32_t a, kb = hw_flash_info(&a);
  uint32_t progEnd = (uint32_t)&_sidata + ((uint32_t)&_edata - (uint32_t)&_sdata);
  if (progEnd > a) return 0;                          /* chuong trinh da lan vao sector luu */
  const uint32_t *h = (const uint32_t *)a;
  if (h[0] == STORE_TAG && h[1] == n && memcmp((const void *)(a + 12u), p, n) == 0) return 1;  /* khong doi */

  uint32_t sector = 3u + kb / 128u, err = 0;
  FLASH_EraseInitTypeDef e = {0};
  e.TypeErase = FLASH_TYPEERASE_SECTORS; e.Banks = FLASH_BANK_1;
  e.Sector = sector; e.NbSectors = 1; e.VoltageRange = FLASH_VOLTAGE_RANGE_3;
  uint8_t ok = 1;
  HAL_FLASH_Unlock();
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR | FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
  if (HAL_FLASHEx_Erase(&e, &err) != HAL_OK) ok = 0;
  uint32_t hdr[3] = {STORE_TAG, n, checksum((const uint8_t *)p, n)};
  for (uint32_t i = 0; ok && i < 3u; i++)
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, a + 4u * i, hdr[i]) != HAL_OK) ok = 0;
  const uint8_t *d = (const uint8_t *)p;
  for (uint32_t i = 0; ok && i < n; i += 4u) {
    uint32_t w = 0xFFFFFFFFu;
    memcpy(&w, d + i, (n - i) < 4u ? (n - i) : 4u);
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, a + 12u + i, w) != HAL_OK) ok = 0;
  }
  HAL_FLASH_Lock();
  return ok;
}

/* ============================== KHOI TAO ============================== */
void hw_init(void)
{
  ioInit();
  pwmInit();
}
