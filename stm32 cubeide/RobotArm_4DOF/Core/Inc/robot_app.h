/*
 * robot_app.h - UNG DUNG ROBOT ARM 4 DOF (giao thuc lenh giong het ban Arduino)
 *
 * Chen vao code CubeIDE sinh ra:
 *   main.c          USER CODE BEGIN Includes : #include "robot_app.h"
 *                   USER CODE BEGIN 2        : Robot_Init();
 *                   USER CODE BEGIN 3        : Robot_Loop();        (trong while (1))
 *   usbd_cdc_if.c   USER CODE BEGIN INCLUDE  : #include "robot_app.h"
 *                   trong CDC_Receive_FS(), USER CODE BEGIN 6, dong dau tien: Robot_UsbRx(Buf, *Len);
 */
#ifndef ROBOT_APP_H
#define ROBOT_APP_H
#include <stdint.h>

void Robot_Init(void);                                /* goi 1 lan sau MX_USB_DEVICE_Init() */
void Robot_Loop(void);                                /* goi lien tuc trong while (1) */
void Robot_UsbRx(const uint8_t *buf, uint32_t len);   /* goi trong CDC_Receive_FS (robot_hw.c) */

#endif
