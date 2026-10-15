#include "system.h"

#define MPU6050_SAMPLE_TICKS \
    ((TASK4_ACCEL_SAMPLE_PERIOD_MS + TIM5_INTERRUPT_PERIOD_MS - 1U) / \
     TIM5_INTERRUPT_PERIOD_MS)

static uint16_t MPU6050_Sample_Tick_Count = 0U;
static uint8_t MPU6050_Filter_Initialized = 0U;
static float MPU6050_Filtered_Accel_X_G = 0.0f;
static float MPU6050_Accel_X_Offset_G = TASK4_ACCEL_X_ZERO_G;
static uint8_t MPU6050_Accel_X_Calibrated = 0U;

static uint8_t System_CalibrateMPU6050AccelX(void)
{
    MPU6050_AxisData accel;
    float acceleration_sum;
    uint16_t successful_samples;
    uint16_t attempts;

    if(MPU6050_IsReady() == 0U)
    {
        return 0U;
    }

    acceleration_sum = 0.0f;
    successful_samples = 0U;
    attempts = 0U;

    while((successful_samples < TASK4_ACCEL_CALIBRATION_SAMPLES) &&
          (attempts < TASK4_ACCEL_CALIBRATION_MAX_TRIES))
    {
        attempts++;

        if(MPU6050_GetAccel(&accel) != 0U)
        {
            acceleration_sum += accel.x;
            successful_samples++;
        }

        Delay_ms(TASK4_ACCEL_CALIBRATION_DELAY_MS);
    }

    if(successful_samples != TASK4_ACCEL_CALIBRATION_SAMPLES)
    {
        MPU6050_Accel_X_Offset_G = TASK4_ACCEL_X_ZERO_G;
        MPU6050_Accel_X_Calibrated = 0U;
        return 0U;
    }

    MPU6050_Accel_X_Offset_G =
        acceleration_sum / (float)TASK4_ACCEL_CALIBRATION_SAMPLES;
    MPU6050_Filter_Initialized = 0U;
    MPU6050_Filtered_Accel_X_G = 0.0f;
    MPU6050_Accel_X_Calibrated = 1U;
    return 1U;
}

static void System_UpdateMPU6050InInterrupt(void)
{
    MPU6050_AxisData accel;
    float accel_x_g;

    if((MPU6050_IsReady() == 0U) ||
       (MPU6050_Accel_X_Calibrated == 0U))
    {
        Control_SetTask4AccelX(0.0f, 0U);
        return;
    }

    if(MPU6050_GetAccel(&accel) == 0U)
    {
        Control_SetTask4AccelX(0.0f, 0U);
        return;
    }
    accel_x_g = accel.x - MPU6050_Accel_X_Offset_G;

    if(MPU6050_Filter_Initialized == 0U)
    {
        MPU6050_Filtered_Accel_X_G = accel_x_g;
        MPU6050_Filter_Initialized = 1U;
    }
    else
    {
        MPU6050_Filtered_Accel_X_G +=
            TASK4_ACCEL_FILTER_ALPHA *
            (accel_x_g - MPU6050_Filtered_Accel_X_G);
    }

    Control_SetTask4AccelX(MPU6050_Filtered_Accel_X_G, 1U);
}

static void System_SendVisionData(void)
{
    Vision_Data_t vision_data;
    uint32_t interrupt_state;

    if(UART0_TakePrintRequest() == 0U)
    {
        return;
    }

    /* Take a consistent snapshot while USART3 may update Vision_Data. */
    interrupt_state = __get_PRIMASK();
    __disable_irq();
    vision_data.ball_detected = Vision_Data.ball_detected;
    vision_data.error_cx_x10 = Vision_Data.error_cx_x10;
    vision_data.ball_vx_x10 = Vision_Data.ball_vx_x10;
    if(interrupt_state == 0U)
    {
        __enable_irq();
    }

    UART0_Printf("%u,%ld,%.2f\n",
                 (unsigned int)vision_data.ball_detected,
                 (long)vision_data.error_cx_x10,
                 (float)vision_data.ball_vx_x10 / 10.0f);
}

void System_Init(void)
{
    /* SysTick delay. */
    Delay_Init();

    /* PC debug serial port: USART1 on PA9/PA10. */
    UART0_Init();

    /* OLED display. */
    Display_Init();

    /* Emm_V5 stepper motor UART. */
    Emm_V5_Init();
    Emm_V5_En_Control(1U, true, false);

    /* Ball-position controller. */
    Control_Init();

    /* MPU6050 on I2C3; samples are read later from the timer interrupt. */
    MPU6050_Init();

    /* Keep the sensor still while 200 samples establish the power-on bias. */
    if(System_CalibrateMPU6050AccelX() == 0U)
    {
        Control_SetTask4AccelX(0.0f, 0U);
    }

    /* MaixCAM receiver: USART3 on PB10/PB11. */
    Vision_Init();

    /* Keys and periodic control interrupt. */
    Key_Init();
    TIM5_Interrupt_Init();
}

void System_Update(void)
{
	Control_Update();
    Display_Menu();
    System_SendVisionData();
}

void System_TimerTick(void)
{
    if(MPU6050_Sample_Tick_Count < MPU6050_SAMPLE_TICKS)
    {
        MPU6050_Sample_Tick_Count++;
    }

    if(MPU6050_Sample_Tick_Count >= MPU6050_SAMPLE_TICKS)
    {
        MPU6050_Sample_Tick_Count = 0U;
        System_UpdateMPU6050InInterrupt();
    }
}
