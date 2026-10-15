#include "soft_iic.h"

static void SoftIIC_Delay(const SoftIIC_TypeDef *iic)
{
	volatile uint32_t count = iic->delay_cycles;

	while (count--)
	{
		__NOP();
	}
}

static void SoftIIC_SCL(const SoftIIC_TypeDef *iic, uint8_t level)
{
	if (level)
	{
		GPIO_SetBits(iic->scl_port, iic->scl_pin);
	}
	else
	{
		GPIO_ResetBits(iic->scl_port, iic->scl_pin);
	}
}

static void SoftIIC_SDA(const SoftIIC_TypeDef *iic, uint8_t level)
{
	if (level)
	{
		GPIO_SetBits(iic->sda_port, iic->sda_pin);
	}
	else
	{
		GPIO_ResetBits(iic->sda_port, iic->sda_pin);
	}
}

static void SoftIIC_Start(const SoftIIC_TypeDef *iic)
{
	SoftIIC_SDA(iic, 1U);
	SoftIIC_SCL(iic, 1U);
	SoftIIC_Delay(iic);
	SoftIIC_SDA(iic, 0U);
	SoftIIC_Delay(iic);
	SoftIIC_SCL(iic, 0U);
	SoftIIC_Delay(iic);
}

static void SoftIIC_Stop(const SoftIIC_TypeDef *iic)
{
	SoftIIC_SDA(iic, 0U);
	SoftIIC_Delay(iic);
	SoftIIC_SCL(iic, 1U);
	SoftIIC_Delay(iic);
	SoftIIC_SDA(iic, 1U);
	SoftIIC_Delay(iic);
}

static uint8_t SoftIIC_SendByte(const SoftIIC_TypeDef *iic, uint8_t data)
{
	uint8_t bit;
	uint8_t acknowledged;

	for (bit = 0U; bit < 8U; bit++)
	{
		SoftIIC_SDA(iic, (data & 0x80U) ? 1U : 0U);
		SoftIIC_Delay(iic);
		SoftIIC_SCL(iic, 1U);
		SoftIIC_Delay(iic);
		SoftIIC_SCL(iic, 0U);
		SoftIIC_Delay(iic);
		data <<= 1;
	}

	/* Release SDA so that the slave can drive the ACK bit. */
	SoftIIC_SDA(iic, 1U);
	SoftIIC_Delay(iic);
	SoftIIC_SCL(iic, 1U);
	SoftIIC_Delay(iic);
	acknowledged = (GPIO_ReadInputDataBit(iic->sda_port, iic->sda_pin) == Bit_RESET) ? 1U : 0U;
	SoftIIC_SCL(iic, 0U);
	SoftIIC_Delay(iic);

	return acknowledged;
}

void SoftIIC_Init(SoftIIC_TypeDef *iic)
{
	GPIO_InitTypeDef gpio_init;
	uint8_t pulse;

	RCC_AHB1PeriphClockCmd(iic->gpio_clock, ENABLE);

	gpio_init.GPIO_Mode = GPIO_Mode_OUT;
	gpio_init.GPIO_OType = GPIO_OType_OD;
	gpio_init.GPIO_PuPd = GPIO_PuPd_UP;
	gpio_init.GPIO_Speed = GPIO_Speed_2MHz;

	gpio_init.GPIO_Pin = iic->scl_pin;
	GPIO_Init(iic->scl_port, &gpio_init);

	gpio_init.GPIO_Pin = iic->sda_pin;
	GPIO_Init(iic->sda_port, &gpio_init);

	SoftIIC_SDA(iic, 1U);
	SoftIIC_SCL(iic, 1U);
	SoftIIC_Delay(iic);

	/* Recover a slave that was left in the middle of a transfer. */
	for (pulse = 0U; pulse < 9U; pulse++)
	{
		SoftIIC_SCL(iic, 0U);
		SoftIIC_Delay(iic);
		SoftIIC_SCL(iic, 1U);
		SoftIIC_Delay(iic);
	}
	SoftIIC_Stop(iic);
}

uint8_t SoftIIC_Write(SoftIIC_TypeDef *iic,
					  uint8_t address,
					  uint8_t control,
					  const uint8_t *data,
					  uint16_t length)
{
	uint8_t acknowledged = 1U;

	SoftIIC_Start(iic);
	acknowledged &= SoftIIC_SendByte(iic, (uint8_t)(address << 1));
	acknowledged &= SoftIIC_SendByte(iic, control);

	while (length--)
	{
		acknowledged &= SoftIIC_SendByte(iic, *data++);
	}

	SoftIIC_Stop(iic);
	return acknowledged;
}
