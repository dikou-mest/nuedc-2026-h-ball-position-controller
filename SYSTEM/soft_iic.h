#ifndef __SOFT_IIC_H__
#define __SOFT_IIC_H__

#include "main.h"

typedef struct
{
	GPIO_TypeDef *scl_port;
	uint16_t scl_pin;
	GPIO_TypeDef *sda_port;
	uint16_t sda_pin;
	uint32_t gpio_clock;
	uint32_t delay_cycles;
} SoftIIC_TypeDef;

void SoftIIC_Init(SoftIIC_TypeDef *iic);
uint8_t SoftIIC_Write(SoftIIC_TypeDef *iic,
					  uint8_t address,
					  uint8_t control,
					  const uint8_t *data,
					  uint16_t length);

#endif
