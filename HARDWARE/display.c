#include "display.h"
#include "oled.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define DISPLAY_COLUMN_COUNT            16U

void Display_Init(void)
{
	OLED_Init();
}

void Display_Sprintf(uint8_t line, uint8_t column, const char *format, ...)
{
	char text[DISPLAY_COLUMN_COUNT + 1U];
	uint8_t available;
	uint8_t used;
	va_list arguments;

	if ((line < 1U) || (line > 4U) ||
		(column < 1U) || (column > DISPLAY_COLUMN_COUNT))
	{
		return;
	}

	available = (uint8_t)(DISPLAY_COLUMN_COUNT - column + 1U);
	va_start(arguments, format);
	(void)vsnprintf(text, (size_t)available + 1U, format, arguments);
	va_end(arguments);

	used = (uint8_t)strlen(text);
	while (used < available)
	{
		text[used++] = ' ';
	}
	text[available] = '\0';

	OLED_ShowString(line, column, text);
}

void Display_Menu(void)
{
	const char *compensation_text;
	const char *feedforward_sign;
	float feedforward_pulse;
	int32_t feedforward_x100;
	uint32_t feedforward_x100_abs;

	switch(Compensation_Task_State)
	{
	case COMPENSATION_TASK_ARMED:
		compensation_text = "ON";
		break;
	case COMPENSATION_TASK_ACTIVE:
		compensation_text = "RUN";
		break;
	case COMPENSATION_TASK_DONE:
		compensation_text = "DONE";
		break;
	default:
		compensation_text = "OFF";
		break;
	}

	Display_Sprintf(1, 1, "E:%d V:%d",
	                Vision_Data.error_cx_x10 / 10,
	                Vision_Data.ball_vx_x10 / 10);
	if((tasknum == TASK_4) || (tasknum == TASK_5) ||
	   (tasknum == TASK_6))
	{
		Display_Sprintf(2, 1, "TASK:%u M:%s",
		                (unsigned int)tasknum,
		                (PID_Flag != 0U) ? "ON" : "OFF");
	}
	else
	{
		Display_Sprintf(2, 1, "TASK:%u", (unsigned int)tasknum);
	}
	Display_Sprintf(3, 1, "BALL:%d COMP:%s",
	                Vision_Data.ball_detected,
	                compensation_text);
	if((tasknum == TASK_4)
#if (TASK5_ACCEL_FF_ENABLE != 0U)
	   || (tasknum == TASK_5)
#endif
#if (TASK6_ACCEL_FF_ENABLE != 0U)
	   || (tasknum == TASK_6)
#endif
	  )
	{
		if(Task4_Accel_Valid == 0U)
		{
			Display_Sprintf(4, 1, "FF:ERR");
		}
		else
		{
			feedforward_pulse = Task4_Accel_FF_Pulse;
#if (TASK5_ACCEL_FF_ENABLE != 0U)
			if(tasknum == TASK_5)
			{
				feedforward_pulse = Task5_Accel_FF_Pulse;
			}
#endif
#if (TASK6_ACCEL_FF_ENABLE != 0U)
			if(tasknum == TASK_6)
			{
				feedforward_pulse = Task6_Accel_FF_Pulse;
			}
#endif

			if(feedforward_pulse >= 0.0f)
			{
				feedforward_x100 =
					(int32_t)(feedforward_pulse * 100.0f + 0.5f);
			}
			else
			{
				feedforward_x100 =
					(int32_t)(feedforward_pulse * 100.0f - 0.5f);
			}

			feedforward_sign = (feedforward_x100 < 0) ? "-" : "";
			feedforward_x100_abs = (feedforward_x100 < 0) ?
				(uint32_t)(-feedforward_x100) :
				(uint32_t)feedforward_x100;

			Display_Sprintf(4, 1, "FF:%s%lu.%02lu",
			                feedforward_sign,
			                (unsigned long)(feedforward_x100_abs / 100U),
			                (unsigned long)(feedforward_x100_abs % 100U));
		}
	}
	else
	{
		Display_Sprintf(4, 1, "PID:%lus  FLAG:%d",
		                (unsigned long)PID_Run_Time_S, PID_Flag);
	}
}
