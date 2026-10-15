#ifndef __OLED_H__
#define __OLED_H__

#include <stdint.h>


#define OLED_CONTROL_COMMAND            0x00U
#define OLED_CONTROL_DATA               0x40U
#define OLED_PAGE_COUNT                 8U
#define OLED_COLUMN_COUNT               128U
#define OLED_TEXT_LINE_COUNT            4U
#define OLED_TEXT_COLUMN_COUNT          16U

#define OLED_IIC_ADDRESS               0x3CU



void OLED_Init(void);
void OLED_Clear(void);
void OLED_ShowChar(uint8_t line, uint8_t column, char character);
void OLED_ShowString(uint8_t line, uint8_t column, const char *string);
void OLED_ShowNum(uint8_t line, uint8_t column, uint32_t number, uint8_t length);
void OLED_ShowSignedNum(uint8_t line, uint8_t column, int32_t number, uint8_t length);
void OLED_ShowHexNum(uint8_t line, uint8_t column, uint32_t number, uint8_t length);
void OLED_ShowBinNum(uint8_t line, uint8_t column, uint32_t number, uint8_t length);

#endif
