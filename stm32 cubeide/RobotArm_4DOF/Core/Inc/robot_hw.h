/*
 * robot_hw.h - LOP PHAN CUNG (STM32 HAL). robot_core.c chi goi cac ham nay,
 * nen thuat toan doc lap voi phan cung (cung code chay duoc tren PC de kiem tra).
 */
#ifndef ROBOT_HW_H
#define ROBOT_HW_H
#include <stdint.h>

void     hw_init(void);                             /* TIM3/TIM4 PWM 50 Hz, chan PB5..PB9, LED, KEY */
uint32_t hw_millis(void);
void     hw_delay(uint32_t ms);
void     hw_servo_us(uint8_t k, uint16_t us);       /* servo k = 0..4, us = 0 -> tat xung (servo tha long) */
int      hw_getc(void);                             /* 1 ky tu tu laptop, -1 = chua co */
void     hw_write(const char *s, uint32_t n);       /* gui ve laptop (dem vong, khong chan) */
void     hw_poll(void);                             /* day du lieu ra USB, goi lien tuc */
uint8_t  hw_store_load(void *p, uint32_t n);        /* doc vung luu Flash. 1 = hop le */
uint8_t  hw_store_save(const void *p, uint32_t n);  /* ghi Flash. 1 = OK */
void     hw_led(uint8_t on);
uint8_t  hw_key(void);                              /* 1 = nut KEY dang nhan */
uint32_t hw_flash_info(uint32_t *addr);             /* tra kich thuoc Flash (KB), addr = vung luu */

#endif
