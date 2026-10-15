#include "interrupt.h"


#define TIM5_COUNTER_FREQUENCY_HZ       1000000U

#if (CONTROL_LOOP_MODE == CONTROL_MODE_POSITION_ONLY)
#define CONTROL_ACTIVE_PERIOD_MS       CONTROL_POSITION_ONLY_PERIOD_MS
#else
#define CONTROL_ACTIVE_PERIOD_MS       CONTROL_CASCADE_VELOCITY_PERIOD_MS
#endif

#define CONTROL_LOOP_TICKS \
    (CONTROL_ACTIVE_PERIOD_MS / TIM5_INTERRUPT_PERIOD_MS)

void TIM5_Interrupt_Init(void)
{
    RCC_ClocksTypeDef RCC_Clocks;
    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;
    uint32_t timer_clock_hz;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM5, ENABLE);

    RCC_GetClocksFreq(&RCC_Clocks);
    timer_clock_hz = RCC_Clocks.PCLK1_Frequency;
    if((RCC->CFGR & RCC_CFGR_PPRE1) != RCC_CFGR_PPRE1_DIV1)
    {
        timer_clock_hz *= 2U;
    }

    TIM_DeInit(TIM5);
    TIM_TimeBaseInitStructure.TIM_Prescaler =
        (uint16_t)((timer_clock_hz / TIM5_COUNTER_FREQUENCY_HZ) - 1U);
    TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInitStructure.TIM_Period =
        ((TIM5_COUNTER_FREQUENCY_HZ / 1000U) *
         TIM5_INTERRUPT_PERIOD_MS) - 1U;
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0U;
    TIM_TimeBaseInit(TIM5, &TIM_TimeBaseInitStructure);

    TIM_ClearITPendingBit(TIM5, TIM_IT_Update);
    TIM_ITConfig(TIM5, TIM_IT_Update, ENABLE);

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    NVIC_InitStructure.NVIC_IRQChannel = TIM5_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2U;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0U;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    TIM_Cmd(TIM5, ENABLE);
}

void TIM5_Interrupt_Callback(void)
{
    static uint32_t PID_Cnt = 0U;

    Key_Scan();
    Compensation_Timer_Tick();
    PID_Timer_Tick();
    UART0_TimerTick();

    if(PID_Flag)
    {
        PID_Cnt++;

        if(PID_Cnt >= CONTROL_LOOP_TICKS)
        {
            PID_Cnt = 0U;
            Emm_V5_Control(
                &Emm_V5_Motor,
                (float)CONTROL_ACTIVE_PERIOD_MS / 1000.0f);
        }
    }
    else
    {
        PID_Cnt = 0U;
        // Emm_V5_Origin_Trigger_Return(Emm_V5_Motor.motor_address, 0U, false);
    }

    /* Run the blocking MPU6050 read after this cycle's PID calculation. */
    System_TimerTick();
    
}

void TIM5_IRQHandler(void)
{
    if(TIM_GetITStatus(TIM5, TIM_IT_Update) != RESET)
    {
        TIM_ClearITPendingBit(TIM5, TIM_IT_Update);
        TIM5_Interrupt_Callback();
    }
}

void USART1_IRQHandler(void)
{
    UART0_TxIRQHandler();
}

void USART3_IRQHandler(void)
{
    uint16_t status;
    uint8_t received_data;

    status = VISION_USART->SR;

    if((status & USART_SR_RXNE) != 0U)
    {
        /*
         * Reading DR after SR clears RXNE and any FE/NE/ORE status belonging
         * to this byte.
         */
        received_data = (uint8_t)(VISION_USART->DR & 0x00FFU);
        Vision_ReceiveByte(received_data);
    }
    else if((status & (USART_SR_ORE | USART_SR_NE |
                      USART_SR_FE | USART_SR_PE)) != 0U)
    {
        /* Clear an error-only interrupt and restart frame synchronization. */
        (void)VISION_USART->DR;
        Vision_ResetReceiver();
    }
}
