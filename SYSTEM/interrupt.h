#ifndef __INTERRUPT_H__
#define __INTERRUPT_H__

#include "main.h"

void TIM5_Interrupt_Init(void);
void TIM5_Interrupt_Callback(void);
void TIM5_IRQHandler(void);
void USART1_IRQHandler(void);
void USART3_IRQHandler(void);

#endif
