#ifndef __VISION_H__
#define __VISION_H__

#include "main.h"

/*
 * MaixCAM vision UART:
 *   PB10 (USART3_TX) -> camera RX
 *   PB11 (USART3_RX) <- camera TX
 *   115200 baud, 8 data bits, no parity, 1 stop bit
 */
#define VISION_USART                     USART3
#define VISION_USART_CLOCK               RCC_APB1Periph_USART3
#define VISION_USART_IRQn                USART3_IRQn
#define VISION_USART_BAUD_RATE            115200U

#define VISION_GPIO_PORT                  GPIOB
#define VISION_GPIO_CLOCK                 RCC_AHB1Periph_GPIOB
#define VISION_GPIO_AF                    GPIO_AF_USART3
#define VISION_TX_GPIO_PIN                GPIO_Pin_10
#define VISION_TX_GPIO_PIN_SOURCE         GPIO_PinSource10
#define VISION_RX_GPIO_PIN                GPIO_Pin_11
#define VISION_RX_GPIO_PIN_SOURCE         GPIO_PinSource11

/*
 * Python format: pack("<BBiiB", 0x55, detected,
 *                     error_cx_x10, ball_vx_x10, 0x77)
 */
#define VISION_FRAME_HEADER               0x55U
#define VISION_FRAME_TAIL                 0x77U
#define VISION_FRAME_LENGTH               11U

typedef struct
{
    uint8_t ball_detected;
    int32_t error_cx_x10;
    int32_t ball_vx_x10;
} Vision_Data_t;

extern volatile Vision_Data_t Vision_Data;
extern volatile uint32_t Vision_Frame_Count;
extern volatile uint32_t Vision_Frame_Error_Count;
extern volatile uint8_t Vision_New_Frame;

void Vision_Init(void);
void Vision_ReceiveByte(uint8_t data);
void Vision_ResetReceiver(void);

/*
 * Atomically copies the latest valid frame and clears Vision_New_Frame.
 * Returns 1 when new data was copied, otherwise returns 0.
 * Divide error_cx_x10 and ball_vx_x10 by 10.0f for the Python values.
 */
uint8_t Vision_ReadData(Vision_Data_t *data);

#endif
