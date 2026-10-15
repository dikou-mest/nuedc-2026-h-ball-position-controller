#ifndef __MPU6050_H
#define __MPU6050_H

#include "stm32f4xx.h"

/* I2C3 bus speed; lower than standard 100 kHz for extra signal margin. */
#define MPU6050_I2C_CLOCK_HZ           50000U

/* 传感器数据结构 */
typedef struct
{
    float x, y, z;
} MPU6050_AxisData;

void MPU6050_Init(void);
uint8_t MPU6050_IsReady(void);
uint8_t MPU6050_ReadReg(uint8_t reg);
uint8_t MPU6050_GetAccel(MPU6050_AxisData *accel);
void MPU6050_GetGyro(MPU6050_AxisData *gyro);
float MPU6050_GetTemp(void);
void USART1_SendStr(const char *str);
void USART1_SendFloat(float value, uint8_t decimals);

#endif
