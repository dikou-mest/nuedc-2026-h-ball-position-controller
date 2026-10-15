#ifndef __DEBUG_UART_H__
#define __DEBUG_UART_H__

#include "stm32f4xx.h"
#include <stdint.h>

/*
 * PC debug serial port ("UART0" on some board silkscreens):
 *   PA9  (USART1_TX) -> USB-to-UART RX
 *   PA10 (USART1_RX) <- USB-to-UART TX (optional)
 *   115200 baud, 8 data bits, no parity, 1 stop bit
 */
#define UART0_USART                    USART1
#define UART0_USART_CLOCK              RCC_APB2Periph_USART1
#define UART0_BAUD_RATE                115200U

#define UART0_GPIO_PORT                GPIOA
#define UART0_GPIO_CLOCK               RCC_AHB1Periph_GPIOA
#define UART0_GPIO_AF                  GPIO_AF_USART1
#define UART0_TX_GPIO_PIN              GPIO_Pin_9
#define UART0_TX_GPIO_PIN_SOURCE       GPIO_PinSource9
#define UART0_RX_GPIO_PIN              GPIO_Pin_10
#define UART0_RX_GPIO_PIN_SOURCE       GPIO_PinSource10

void UART0_Init(void);
void UART0_SendByte(uint8_t data);
void UART0_SendBuffer(const uint8_t *data, uint16_t length);
int UART0_Printf(const char *format, ...);
void UART0_TimerTick(void);
uint8_t UART0_TakePrintRequest(void);
void UART0_TxIRQHandler(void);

#endif
