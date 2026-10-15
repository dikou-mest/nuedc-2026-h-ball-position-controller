#include "oled.h"
#include "oled_font.h"
#include "soft_iic.h"
#include "config.h"
#include "delay.h"



static SoftIIC_TypeDef oled_iic =
{
	OLED_IIC_SCL_PORT,
	OLED_IIC_SCL_PIN,
	OLED_IIC_SDA_PORT,
	OLED_IIC_SDA_PIN,
	OLED_IIC_GPIO_CLOCK,
	OLED_IIC_DELAY_CYCLES
};

static void OLED_WriteCommandBuffer(const uint8_t *commands, uint16_t length)
{
	(void)SoftIIC_Write(&oled_iic,
					   OLED_IIC_ADDRESS,
					   OLED_CONTROL_COMMAND,
					   commands,
					   length);
}

static void OLED_WriteCommand(uint8_t command)
{
	OLED_WriteCommandBuffer(&command, 1U);
}

static void OLED_WriteDataBuffer(const uint8_t *data, uint16_t length)
{
	(void)SoftIIC_Write(&oled_iic,
					   OLED_IIC_ADDRESS,
					   OLED_CONTROL_DATA,
					   data,
					   length);
}

static void OLED_SetCursor(uint8_t page, uint8_t column)
{
	uint8_t commands[3];

	commands[0] = (uint8_t)(0xB0U | page);
	commands[1] = (uint8_t)(0x10U | ((column & 0xF0U) >> 4));
	commands[2] = (uint8_t)(column & 0x0FU);
	OLED_WriteCommandBuffer(commands, 3U);
}

static uint32_t OLED_Pow(uint32_t base, uint32_t exponent)
{
	uint32_t result = 1U;

	while (exponent--)
	{
		result *= base;
	}
	return result;
}

void OLED_Clear(void)
{
	static const uint8_t blank_page[OLED_COLUMN_COUNT] = {0};
	uint8_t page;

	for (page = 0U; page < OLED_PAGE_COUNT; page++)
	{
		OLED_SetCursor(page, 0U);
		OLED_WriteDataBuffer(blank_page, OLED_COLUMN_COUNT);
	}
}

void OLED_ShowChar(uint8_t line, uint8_t column, char character)
{
	uint8_t glyph;

	if ((line < 1U) || (line > OLED_TEXT_LINE_COUNT) ||
		(column < 1U) || (column > OLED_TEXT_COLUMN_COUNT))
	{
		return;
	}

	if ((character < ' ') || (character > '~'))
	{
		character = '?';
	}
	glyph = (uint8_t)(character - ' ');

	OLED_SetCursor((uint8_t)((line - 1U) * 2U), (uint8_t)((column - 1U) * 8U));
	OLED_WriteDataBuffer(&OLED_F8x16[(uint16_t)glyph * 16U], 8U);
	OLED_SetCursor((uint8_t)((line - 1U) * 2U + 1U), (uint8_t)((column - 1U) * 8U));
	OLED_WriteDataBuffer(&OLED_F8x16[(uint16_t)glyph * 16U + 8U], 8U);
}

void OLED_ShowString(uint8_t line, uint8_t column, const char *string)
{
	while ((*string != '\0') && (column <= OLED_TEXT_COLUMN_COUNT))
	{
		OLED_ShowChar(line, column, *string);
		string++;
		column++;
	}
}

void OLED_ShowNum(uint8_t line, uint8_t column, uint32_t number, uint8_t length)
{
	uint8_t index;

	for (index = 0U; index < length; index++)
	{
		OLED_ShowChar(line,
					  (uint8_t)(column + index),
					  (char)(number / OLED_Pow(10U, (uint32_t)(length - index - 1U)) % 10U + '0'));
	}
}

void OLED_ShowSignedNum(uint8_t line, uint8_t column, int32_t number, uint8_t length)
{
	uint32_t magnitude;

	if (number >= 0)
	{
		OLED_ShowChar(line, column, '+');
		magnitude = (uint32_t)number;
	}
	else
	{
		OLED_ShowChar(line, column, '-');
		magnitude = (uint32_t)(-(number + 1)) + 1U;
	}

	OLED_ShowNum(line, (uint8_t)(column + 1U), magnitude, length);
}

void OLED_ShowHexNum(uint8_t line, uint8_t column, uint32_t number, uint8_t length)
{
	uint8_t index;
	uint8_t digit;

	for (index = 0U; index < length; index++)
	{
		digit = (uint8_t)(number / OLED_Pow(16U, (uint32_t)(length - index - 1U)) % 16U);
		if (digit < 10U)
		{
			OLED_ShowChar(line, (uint8_t)(column + index), (char)(digit + (uint8_t)'0'));
		}
		else
		{
			OLED_ShowChar(line, (uint8_t)(column + index), (char)(digit - 10U + (uint8_t)'A'));
		}
	}
}

void OLED_ShowBinNum(uint8_t line, uint8_t column, uint32_t number, uint8_t length)
{
	uint8_t index;

	for (index = 0U; index < length; index++)
	{
		OLED_ShowChar(line,
					  (uint8_t)(column + index),
					  (char)(number / OLED_Pow(2U, (uint32_t)(length - index - 1U)) % 2U + '0'));
	}
}

void OLED_Init(void)
{
	static const uint8_t init_commands[] =
	{
		0xAEU,
		0xD5U, 0x80U,
		0xA8U, 0x3FU,
		0xD3U, 0x00U,
		0x40U,
		0xA1U,
		0xC8U,
		0xDAU, 0x12U,
		0x81U, 0xCFU,
		0xD9U, 0xF1U,
		0xDBU, 0x30U,
		0xA4U,
		0xA6U,
		0x8DU, 0x14U,
		0x20U, 0x02U,
		0xAFU
	};

	SoftIIC_Init(&oled_iic);
	Delay_ms(100U);
	OLED_WriteCommandBuffer(init_commands, (uint16_t)sizeof(init_commands));
	OLED_Clear();
	OLED_WriteCommand(0xAFU);
}
