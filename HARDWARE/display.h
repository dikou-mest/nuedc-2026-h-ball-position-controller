#ifndef __DISPLAY_H__
#define __DISPLAY_H__

#include "main.h"

void Display_Init(void);
void Display_Sprintf(uint8_t line, uint8_t column, const char *format, ...);
void Display_Menu(void);

#endif
