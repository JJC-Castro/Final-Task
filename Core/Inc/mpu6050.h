#ifndef _MPU6050_H
#define _MPU6050_H

#include "stdint.h"
#include "stm32f4xx_hal.h"

#define MPU6050_ADDRESS 0x0D

void MPU6050_Init(void);
uint8_t MPU6050_GetID(void);
void MPU6050_GetData(int16_t *AccX, int16_t *AccY, int16_t *AccZ,
                     int16_t *GyroX, int16_t *GyroY, int16_t *GyroZ);

int8_t MPU6050_WriteReg_HAL(unsigned char slave_addr, unsigned char reg_addr,
                            unsigned char length, unsigned char const *data);
int8_t MPU6050_ReadReg_HAL(unsigned char slave_addr, unsigned char reg_addr,
                           unsigned char length, unsigned char *data);

#endif
