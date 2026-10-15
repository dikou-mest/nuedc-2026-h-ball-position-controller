#include "vision.h"

volatile Vision_Data_t Vision_Data = {0U, 0, 0};
volatile uint32_t Vision_Frame_Count = 0U;
volatile uint32_t Vision_Frame_Error_Count = 0U;
volatile uint8_t Vision_New_Frame = 0U;

static uint8_t Vision_Rx_Buffer[VISION_FRAME_LENGTH];
static uint8_t Vision_Rx_Index = 0U;

static int32_t Vision_DecodeInt32LE(const uint8_t *data)
{
    uint32_t value;

    value = ((uint32_t)data[0]) |
            ((uint32_t)data[1] << 8U) |
            ((uint32_t)data[2] << 16U) |
            ((uint32_t)data[3] << 24U);

    return (int32_t)value;
}

static void Vision_ResyncFrame(void)
{
    uint8_t source_index;
    uint8_t remaining;
    uint8_t i;

    Vision_Rx_Index = 0U;

    /*
     * Keep a possible header already present in the rejected frame.  This
     * lets reception recover quickly after a lost or extra byte.
     */
    for(source_index = 1U;
        source_index < VISION_FRAME_LENGTH;
        source_index++)
    {
        if(Vision_Rx_Buffer[source_index] == VISION_FRAME_HEADER)
        {
            remaining = (uint8_t)(VISION_FRAME_LENGTH - source_index);
            for(i = 0U; i < remaining; i++)
            {
                Vision_Rx_Buffer[i] =
                    Vision_Rx_Buffer[(uint8_t)(source_index + i)];
            }
            Vision_Rx_Index = remaining;
            break;
        }
    }
}

void Vision_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    Vision_Data.ball_detected = 0U;
    Vision_Data.error_cx_x10 = 0;
    Vision_Data.ball_vx_x10 = 0;
    Vision_Frame_Count = 0U;
    Vision_Frame_Error_Count = 0U;
    Vision_New_Frame = 0U;
    Vision_ResetReceiver();

    RCC_AHB1PeriphClockCmd(VISION_GPIO_CLOCK, ENABLE);
    RCC_APB1PeriphClockCmd(VISION_USART_CLOCK, ENABLE);

    GPIO_PinAFConfig(VISION_GPIO_PORT,
                     VISION_TX_GPIO_PIN_SOURCE,
                     VISION_GPIO_AF);
    GPIO_PinAFConfig(VISION_GPIO_PORT,
                     VISION_RX_GPIO_PIN_SOURCE,
                     VISION_GPIO_AF);

    GPIO_InitStructure.GPIO_Pin = VISION_TX_GPIO_PIN |
                                  VISION_RX_GPIO_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(VISION_GPIO_PORT, &GPIO_InitStructure);

    USART_DeInit(VISION_USART);
    USART_StructInit(&USART_InitStructure);
    USART_InitStructure.USART_BaudRate = VISION_USART_BAUD_RATE;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl =
        USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(VISION_USART, &USART_InitStructure);

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    NVIC_InitStructure.NVIC_IRQChannel = VISION_USART_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1U;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0U;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    NVIC_ClearPendingIRQ(VISION_USART_IRQn);
    USART_ITConfig(VISION_USART, USART_IT_RXNE, ENABLE);
    USART_Cmd(VISION_USART, ENABLE);
}

void Vision_ReceiveByte(uint8_t data)
{
    if(Vision_Rx_Index == 0U)
    {
        if(data != VISION_FRAME_HEADER)
        {
            return;
        }
    }

    Vision_Rx_Buffer[Vision_Rx_Index] = data;
    Vision_Rx_Index++;

    if(Vision_Rx_Index < VISION_FRAME_LENGTH)
    {
        return;
    }

    if(Vision_Rx_Buffer[VISION_FRAME_LENGTH - 1U] == VISION_FRAME_TAIL)
    {
        Vision_Data.ball_detected =
            (Vision_Rx_Buffer[1] != 0U) ? 1U : 0U;
        Vision_Data.error_cx_x10 =
            Vision_DecodeInt32LE(&Vision_Rx_Buffer[2]);
        Vision_Data.ball_vx_x10 =
            Vision_DecodeInt32LE(&Vision_Rx_Buffer[6]);

        Vision_Frame_Count++;
        Vision_New_Frame = 1U;
        Vision_Rx_Index = 0U;
    }
    else
    {
        Vision_Frame_Error_Count++;
        Vision_ResyncFrame();
    }
}

void Vision_ResetReceiver(void)
{
    Vision_Rx_Index = 0U;
}

uint8_t Vision_ReadData(Vision_Data_t *data)
{
    uint32_t interrupt_state;
    uint8_t has_new_frame;

    if(data == 0)
    {
        return 0U;
    }

    interrupt_state = __get_PRIMASK();
    __disable_irq();

    has_new_frame = Vision_New_Frame;
    if(has_new_frame != 0U)
    {
        data->ball_detected = Vision_Data.ball_detected;
        data->error_cx_x10 = Vision_Data.error_cx_x10;
        data->ball_vx_x10 = Vision_Data.ball_vx_x10;
        Vision_New_Frame = 0U;
    }

    if(interrupt_state == 0U)
    {
        __enable_irq();
    }

    return has_new_frame;
}
