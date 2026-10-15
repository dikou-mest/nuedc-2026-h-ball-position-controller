#ifndef ICM42688_H
#define ICM42688_H

#include "stm32f4xx.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ICM42688 software-I2C configuration: PA8=SCL, PC9=SDA. */
#define ICM42688_SCL_GPIO_PORT          GPIOA
#define ICM42688_SCL_GPIO_CLOCK         RCC_AHB1Periph_GPIOA
#define ICM42688_SCL_GPIO_PIN           GPIO_Pin_8

#define ICM42688_SDA_GPIO_PORT          GPIOC
#define ICM42688_SDA_GPIO_CLOCK         RCC_AHB1Periph_GPIOC
#define ICM42688_SDA_GPIO_PIN           GPIO_Pin_9

#define ICM42688_SOFT_I2C_DELAY_CYCLES  150U
#define ICM42688_INIT_RETRY_COUNT        25U
#define ICM42688_INIT_RETRY_DELAY_MS     20U

/* AP_AD0 low: 0x68; AP_AD0 high: 0x69. */
#define ICM42688_I2C_ADDR               0x68U

typedef enum
{
    ICM42688_OK          = 0,
    ICM42688_ERROR_PARAM = -1,
    ICM42688_ERROR_I2C   = -2,
    ICM42688_ERROR_ID    = -3,
    ICM42688_ERROR_BUS   = -4
} icm42688_status_t;

typedef struct
{
    int16_t temperature;
    int16_t accel_x;
    int16_t accel_y;
    int16_t accel_z;
    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;
} icm42688_raw_t;

/* Latest sample and status, updated by ICM42688_Update(). */
extern icm42688_raw_t ICM42688_RawData;
extern volatile icm42688_status_t ICM42688_InitStatus;
extern volatile icm42688_status_t ICM42688_ReadStatus;
extern volatile uint8_t ICM42688_DetectedAddress;
extern volatile uint8_t ICM42688_InitStage;

void ICM42688_SoftI2C_Init(void);
icm42688_status_t ICM42688_Init(void);
void ICM42688_Update(void);
icm42688_status_t ICM42688_ReadRaw(icm42688_raw_t *raw);
icm42688_status_t ICM42688_ReadWhoAmI(uint8_t *id);
icm42688_status_t ICM42688_ReadReg(uint8_t reg, uint8_t *data);
icm42688_status_t ICM42688_ReadRegs(
    uint8_t reg,
    uint8_t *data,
    uint16_t length);
icm42688_status_t ICM42688_WriteReg(uint8_t reg, uint8_t data);

#ifdef __cplusplus
}
#endif

#endif
