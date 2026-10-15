#include "debug_uart.h"

#include <stdarg.h>
#include <stdio.h>

#define UART0_PRINTF_BUFFER_SIZE       128U
#define UART0_TX_BUFFER_SIZE           256U
#define UART0_DEBUG_PERIOD_TICKS       1U

static volatile uint16_t UART0_Debug_Tick_Count = 0U;
static volatile uint8_t UART0_Print_Requested = 0U;
static uint8_t UART0_Tx_Buffer[UART0_TX_BUFFER_SIZE];
static volatile uint16_t UART0_Tx_Head = 0U;
static volatile uint16_t UART0_Tx_Tail = 0U;

static uint16_t UART0_QueueBuffer(const uint8_t *data, uint16_t length)
{
    uint32_t interrupt_state;
    uint16_t free_length;
    uint16_t next_head;
    uint16_t queued;

    if(data == 0)
    {
        return 0U;
    }

    queued = 0U;
    interrupt_state = __get_PRIMASK();
    __disable_irq();

    if(UART0_Tx_Head >= UART0_Tx_Tail)
    {
        free_length = (uint16_t)(UART0_TX_BUFFER_SIZE -
                                 (UART0_Tx_Head - UART0_Tx_Tail) - 1U);
    }
    else
    {
        free_length = (uint16_t)(UART0_Tx_Tail - UART0_Tx_Head - 1U);
    }

    /* Never wait for room and never enqueue only part of a message. */
    if(length > free_length)
    {
        if(interrupt_state == 0U)
        {
            __enable_irq();
        }
        return 0U;
    }

    while(queued < length)
    {
        next_head = (uint16_t)(UART0_Tx_Head + 1U);
        if(next_head >= UART0_TX_BUFFER_SIZE)
        {
            next_head = 0U;
        }

        if(next_head == UART0_Tx_Tail)
        {
            break;
        }

        UART0_Tx_Buffer[UART0_Tx_Head] = data[queued];
        UART0_Tx_Head = next_head;
        queued++;
    }

    if(queued != 0U)
    {
        USART_ITConfig(UART0_USART, USART_IT_TXE, ENABLE);
    }

    if(interrupt_state == 0U)
    {
        __enable_irq();
    }

    return queued;
}

void UART0_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    UART0_Debug_Tick_Count = 0U;
    UART0_Print_Requested = 0U;
    UART0_Tx_Head = 0U;
    UART0_Tx_Tail = 0U;

    RCC_AHB1PeriphClockCmd(UART0_GPIO_CLOCK, ENABLE);
    RCC_APB2PeriphClockCmd(UART0_USART_CLOCK, ENABLE);

    GPIO_PinAFConfig(UART0_GPIO_PORT,
                     UART0_TX_GPIO_PIN_SOURCE,
                     UART0_GPIO_AF);
    GPIO_PinAFConfig(UART0_GPIO_PORT,
                     UART0_RX_GPIO_PIN_SOURCE,
                     UART0_GPIO_AF);

    GPIO_InitStructure.GPIO_Pin = UART0_TX_GPIO_PIN |
                                  UART0_RX_GPIO_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(UART0_GPIO_PORT, &GPIO_InitStructure);

    USART_DeInit(UART0_USART);
    USART_StructInit(&USART_InitStructure);
    USART_InitStructure.USART_BaudRate = UART0_BAUD_RATE;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl =
        USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(UART0_USART, &USART_InitStructure);

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 3U;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0U;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    NVIC_ClearPendingIRQ(USART1_IRQn);
    USART_ITConfig(UART0_USART, USART_IT_TXE, DISABLE);
    USART_Cmd(UART0_USART, ENABLE);
}

void UART0_SendByte(uint8_t data)
{
    (void)UART0_QueueBuffer(&data, 1U);
}

void UART0_SendBuffer(const uint8_t *data, uint16_t length)
{
    (void)UART0_QueueBuffer(data, length);
}

int UART0_Printf(const char *format, ...)
{
    char buffer[UART0_PRINTF_BUFFER_SIZE];
    va_list arguments;
    int formatted_length;
    uint16_t transmit_length;

    if(format == 0)
    {
        return 0;
    }

    va_start(arguments, format);
    formatted_length = vsnprintf(buffer,
                                 sizeof(buffer),
                                 format,
                                 arguments);
    va_end(arguments);

    if(formatted_length <= 0)
    {
        return formatted_length;
    }

    if(formatted_length >= (int)sizeof(buffer))
    {
        transmit_length = (uint16_t)(sizeof(buffer) - 1U);
    }
    else
    {
        transmit_length = (uint16_t)formatted_length;
    }

    return (int)UART0_QueueBuffer((const uint8_t *)buffer, transmit_length);
}

void UART0_TimerTick(void)
{
    if(UART0_Debug_Tick_Count < UART0_DEBUG_PERIOD_TICKS)
    {
        UART0_Debug_Tick_Count++;
    }

    if(UART0_Debug_Tick_Count >= UART0_DEBUG_PERIOD_TICKS)
    {
        UART0_Debug_Tick_Count = 0U;
        UART0_Print_Requested = 1U;
    }
}

uint8_t UART0_TakePrintRequest(void)
{
    uint8_t requested;

    requested = UART0_Print_Requested;
    UART0_Print_Requested = 0U;
    return requested;
}

void UART0_TxIRQHandler(void)
{
    if(USART_GetITStatus(UART0_USART, USART_IT_TXE) == RESET)
    {
        return;
    }

    if(UART0_Tx_Tail != UART0_Tx_Head)
    {
        USART_SendData(UART0_USART,
                       (uint16_t)UART0_Tx_Buffer[UART0_Tx_Tail]);

        UART0_Tx_Tail++;
        if(UART0_Tx_Tail >= UART0_TX_BUFFER_SIZE)
        {
            UART0_Tx_Tail = 0U;
        }
    }
    else
    {
        USART_ITConfig(UART0_USART, USART_IT_TXE, DISABLE);
    }
}
