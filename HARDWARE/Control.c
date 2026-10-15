#include "Control.h"

#define MOTOR_TARGET_PULSE_LIMIT    213U

Emm_V5_Motor_t Emm_V5_Motor;
volatile uint8_t PID_Flag = 0U;
volatile uint32_t PID_Run_Time_S = 0U;
volatile uint8_t Compensation_Task_State = COMPENSATION_TASK_OFF;
volatile uint8_t tasknum = TASK_1;
volatile float Task4_Accel_X_G = 0.0f;
volatile float Task4_Accel_FF_Pulse = 0.0f;
volatile float Task5_Accel_FF_Pulse = 0.0f;
volatile float Task6_Accel_FF_Pulse = 0.0f;
volatile uint8_t Task4_Accel_Valid = 0U;

static volatile uint32_t PID_Run_Time_Ms = 0U;
static volatile uint32_t Compensation_Remaining_Ms = 0U;
static volatile uint8_t Position_Loop_Count = 0U;

static float Control_AbsFloat(float value)
{
    return (value >= 0.0f) ? value : -value;
}

void Control_SetTask4AccelX(float accel_x_g, uint8_t valid)
{
    Task4_Accel_Valid = (valid != 0U) ? 1U : 0U;
    Task4_Accel_X_G = (Task4_Accel_Valid != 0U) ? accel_x_g : 0.0f;

    Task4_Accel_FF_Pulse = 0.0f;
    Task5_Accel_FF_Pulse = 0.0f;
    Task6_Accel_FF_Pulse = 0.0f;
    if(Task4_Accel_Valid != 0U)
    {
        Task4_Accel_FF_Pulse =
            TASK4_ACCEL_FF_GAIN_PULSE_PER_G * Task4_Accel_X_G;

        if(Task4_Accel_FF_Pulse > TASK4_ACCEL_FF_LIMIT_PULSE)
        {
            Task4_Accel_FF_Pulse = TASK4_ACCEL_FF_LIMIT_PULSE;
        }
        else if(Task4_Accel_FF_Pulse < -TASK4_ACCEL_FF_LIMIT_PULSE)
        {
            Task4_Accel_FF_Pulse = -TASK4_ACCEL_FF_LIMIT_PULSE;
        }

#if (TASK5_ACCEL_FF_ENABLE != 0U)
        Task5_Accel_FF_Pulse =
            TASK5_ACCEL_FF_GAIN_PULSE_PER_G * Task4_Accel_X_G;

        if(Task5_Accel_FF_Pulse > TASK5_ACCEL_FF_LIMIT_PULSE)
        {
            Task5_Accel_FF_Pulse = TASK5_ACCEL_FF_LIMIT_PULSE;
        }
        else if(Task5_Accel_FF_Pulse < -TASK5_ACCEL_FF_LIMIT_PULSE)
        {
            Task5_Accel_FF_Pulse = -TASK5_ACCEL_FF_LIMIT_PULSE;
        }
#endif

#if (TASK6_ACCEL_FF_ENABLE != 0U)
        Task6_Accel_FF_Pulse =
            TASK6_ACCEL_FF_GAIN_PULSE_PER_G * Task4_Accel_X_G;

        if(Task6_Accel_FF_Pulse > TASK6_ACCEL_FF_LIMIT_PULSE)
        {
            Task6_Accel_FF_Pulse = TASK6_ACCEL_FF_LIMIT_PULSE;
        }
        else if(Task6_Accel_FF_Pulse < -TASK6_ACCEL_FF_LIMIT_PULSE)
        {
            Task6_Accel_FF_Pulse = -TASK6_ACCEL_FF_LIMIT_PULSE;
        }
#endif
    }
}

static void Control_ResetPIDLoops(Emm_V5_Motor_t *motor)
{
    if(motor == 0)
    {
        return;
    }

    PID_reset(&motor->position_pid);
    PID_reset(&motor->velocity_pid);
    motor->target_velocity = 0.0f;
    motor->actual_velocity = 0.0f;
    Position_Loop_Count = 0U;
}

static void Control_ApplyMotorPosition(Emm_V5_Motor_t *motor,
                                       float signed_pulse)
{
    /* Limit the final PID output plus compensation to 213 pulses. */
    if(signed_pulse > (float)MOTOR_TARGET_PULSE_LIMIT)
    {
        signed_pulse = (float)MOTOR_TARGET_PULSE_LIMIT;
    }
    else if(signed_pulse < -(float)MOTOR_TARGET_PULSE_LIMIT)
    {
        signed_pulse = -(float)MOTOR_TARGET_PULSE_LIMIT;
    }

    /*
     * Keep the existing polarity:
     * positive output -> direction 1, negative output -> direction 0.
     */
    if(signed_pulse >= 0.0f)
    {
        motor->motor_direction = 0U;
    }
    else
    {
        motor->motor_direction = 1U;
    }

    motor->target_pulse =
        (uint32_t)(Control_AbsFloat(signed_pulse) + 0.5f);
    motor->target_angle =
        signed_pulse / motor->pulses_per_degree;

    Emm_V5_Pos_Control(motor->motor_address,
                       motor->motor_direction,
                       motor->motor_velocity,
                       motor->motor_acceleration,
                       motor->target_pulse,
                       true,
                       false);
}

void task1(void)
{
    PID_init(&Emm_V5_Motor.position_pid,
             0.58f,          /* Kp */
             0.0f,           /* Ki */
             0.0f,           /* Kd */
             0.0f,           /* target */
             2.0f,           /* integral limit */
            -213.0f,         /* target-velocity minimum */
             213.0f);        /* target-velocity maximum */

    PID_init(&Emm_V5_Motor.velocity_pid,
             2.0f,           /* Kp */
             0.7f,           /* Ki */
             0.0f,           /* Kd */
             0.0f,           /* target */
             1000.0f,        /* integral limit */
            -213.0f,         /* output minimum */
             213.0f);        /* output maximum */

    Emm_V5_Motor.motor_velocity = 25U;
}

void task2(void)
{
    PID_init(&Emm_V5_Motor.position_pid,
             0.57f,          /* Kp */
             0.0f,           /* Ki */
             0.0f,           /* Kd */
             0.0f,           /* target */
             2.0f,           /* integral limit */
            -213.0f,         /* target-velocity minimum */
             213.0f);        /* target-velocity maximum */

    PID_init(&Emm_V5_Motor.velocity_pid,
             2.0f,           /* Kp */
             0.7f,           /* Ki */
             0.0f,           /* Kd */
             0.0f,           /* target */
             1000.0f,        /* integral limit */
            -213.0f,         /* output minimum */
             213.0f);        /* output maximum */

    Emm_V5_Motor.motor_velocity = 25U;
}

void task3(void)
{
    PID_init(&Emm_V5_Motor.position_pid,
             0.58f,          /* Kp */
             0.0f,           /* Ki */
             0.0f,           /* Kd */
             0.0f,           /* target */
             2.0f,           /* integral limit */
            -213.0f,         /* target-velocity minimum */
             213.0f);        /* target-velocity maximum */

    PID_init(&Emm_V5_Motor.velocity_pid,
             2.1f,           /* Kp */
             0.5f,           /* Ki */
             0.0f,           /* Kd */
             0.0f,           /* target */
             1000.0f,        /* integral limit */
            -213.0f,         /* output m"C:\Users\Jiang\Downloads\mpu6050.h"inimum */
             213.0f);        /* output maximum */

    Emm_V5_Motor.motor_velocity = 60U;
}

void task4(void)
{
    PID_init(&Emm_V5_Motor.position_pid,
             0.57f,          /* Kp */
             0.0f,           /* Ki */
             0.0f,           /* Kd */
             0.0f,           /* target */
             2.0f,           /* integral limit */
            -213.0f,         /* target-velocity minimum */
             213.0f);        /* target-velocity maximum */

    PID_init(&Emm_V5_Motor.velocity_pid,
             2.0f,           /* Kp */
             0.7f,           /* Ki */
             0.0f,           /* Kd */
             0.0f,           /* target */
             1000.0f,        /* integral limit */
            -213.0f,         /* output minimum */
             213.0f);        /* output maximum */

    Emm_V5_Motor.motor_velocity = 25U;
}

void task5(void)
{
    PID_init(&Emm_V5_Motor.position_pid,
             0.7f,           /* Kp */
             0.01f,          /* Ki */
             0.0f,           /* Kd */
             0.0f,           /* target */
             2.0f,           /* integral limit */
            -213.0f,         /* target-velocity minimum */
             213.0f);        /* target-velocity maximum */

    PID_init(&Emm_V5_Motor.velocity_pid,
             1.7f,           /* Kp */
             0.3f,           /* Ki */
             0.0f,           /* Kd */
             0.0f,           /* target */
             1000.0f,        /* integral limit */
            -213.0f,         /* output minimum */
             213.0f);        /* output maximum */

    Emm_V5_Motor.motor_velocity = 15U;
}

void task6(void)
{
    PID_init(&Emm_V5_Motor.position_pid,
             0.7f,           /* Kp */
             0.01f,          /* Ki */
             0.0f,           /* Kd */
             0.0f,           /* target */
             2.0f,           /* integral limit */
            -213.0f,         /* target-velocity minimum */
             213.0f);        /* target-velocity maximum */

    PID_init(&Emm_V5_Motor.velocity_pid,
             1.7f,           /* Kp */
             0.3f,           /* Ki */
             0.0f,           /* Kd */
             0.0f,           /* target */
             1000.0f,        /* integral limit */
            -213.0f,         /* output minimum */
             213.0f);        /* output maximum */

    Emm_V5_Motor.motor_velocity = 15U;
}

static void Control_LoadSelectedTask(void)
{
    switch(tasknum)
    {
    case TASK_2:
        task2();
        break;

    case TASK_3:
        task3();
        break;

    case TASK_4:
        task4();
        break;

    case TASK_5:
        task5();
        break;

    case TASK_6:
        task6();
        break;

    case TASK_1:
    default:
        task1();
        break;
    }
}

void Control_Init(void)
{
    tasknum = TASK_1;
    Control_LoadSelectedTask();

    Emm_V5_Motor.target_position = 0.0f;
    Emm_V5_Motor.actual_position = 0.0f;
    Emm_V5_Motor.target_velocity = 0.0f;
    Emm_V5_Motor.actual_velocity = 0.0f;
    Emm_V5_Motor.target_angle = 0.0f;

    // 默认按电机和摆杆 1:1、驱动器一圈 3200 脉冲计算。
    // 若存在减速器、丝杆或连杆传动，必须按摆杆实际角度实测修改。
    Emm_V5_Motor.pulses_per_degree = 3200.0f / 360.0f;
    Emm_V5_Motor.target_pulse = 0U;
    Emm_V5_Motor.motor_acceleration = 0U;
    Emm_V5_Motor.motor_address = 1U;
    Emm_V5_Motor.motor_direction = 0U;
    Emm_V5_Motor.recognition_success = 0U;

    PID_Flag = 0U;
    Task4_Accel_X_G = 0.0f;
    Task4_Accel_FF_Pulse = 0.0f;
    Task5_Accel_FF_Pulse = 0.0f;
    Task6_Accel_FF_Pulse = 0.0f;
    Task4_Accel_Valid = 0U;
    Compensation_Task_State = COMPENSATION_TASK_OFF;
    Compensation_Remaining_Ms = 0U;
    PID_Timer_Reset();
}

void Control_Update(void)
{
    key_event_enum key1_event;
    key_event_enum key2_event;
    key_event_enum key3_event;
    key_event_enum key4_event;

    key1_event = Key_GetEvent(KEY_1);
    key2_event = Key_GetEvent(KEY_2);
    key3_event = Key_GetEvent(KEY_3);
    key4_event = Key_GetEvent(KEY_4);

    if((key1_event == KEY_EVENT_SHORT_PRESS))
    {
        if(PID_Flag == 0U)
        {
            /* Load this task, clear its history/timer, then start PID. */
            Control_LoadSelectedTask();
            Control_ResetPIDLoops(&Emm_V5_Motor);
            PID_Timer_Reset();
            PID_Flag = 1U;
        }
        else
        {
            PID_Flag = 0U;
            Control_ResetPIDLoops(&Emm_V5_Motor);
        }
    }
    if(key2_event == KEY_EVENT_SHORT_PRESS)
    {
        /* Task selection is locked while a task is running. */
        if(PID_Flag == 0U)
        {
            tasknum++;
            if(tasknum > TASK_COUNT)
            {
                tasknum = TASK_1;
            }
        }
    }

    if(key3_event == KEY_EVENT_SHORT_PRESS)
    {
        /* Stop closed-loop control before defining the current position as 0. */
        PID_Flag = 0U;
        Control_ResetPIDLoops(&Emm_V5_Motor);
        Emm_V5_Motor.target_angle = 0.0f;
        Emm_V5_Motor.target_pulse = 0U;

        Emm_V5_Stop_Now(Emm_V5_Motor.motor_address, false);
        Emm_V5_Reset_CurPos_To_Zero(Emm_V5_Motor.motor_address);
    }

    if(key4_event == KEY_EVENT_SHORT_PRESS)
    {
        uint32_t interrupt_state;

        interrupt_state = __get_PRIMASK();
        __disable_irq();

        if((Compensation_Task_State == COMPENSATION_TASK_OFF) ||
           (Compensation_Task_State == COMPENSATION_TASK_DONE))
        {
            /* Arm one new task; it waits for error < -15 before running. */
            Compensation_Remaining_Ms = 0U;
            Compensation_Task_State = COMPENSATION_TASK_ARMED;
        }
        else
        {
            /* A second press cancels an armed or running task. */
            Compensation_Task_State = COMPENSATION_TASK_OFF;
            Compensation_Remaining_Ms = 0U;
        }

        if(interrupt_state == 0U)
        {
            __enable_irq();
        }
    }
}

void Compensation_Timer_Tick(void)
{
    if(Compensation_Task_State != COMPENSATION_TASK_ACTIVE)
    {
        return;
    }

    if(Compensation_Remaining_Ms <= TIM5_INTERRUPT_PERIOD_MS)
    {
        Compensation_Remaining_Ms = 0U;
        Compensation_Task_State = COMPENSATION_TASK_DONE;
    }
    else
    {
        Compensation_Remaining_Ms -= TIM5_INTERRUPT_PERIOD_MS;
    }
}

void PID_Timer_Tick(void)
{
    if(PID_Flag == 0U)
    {
        return;
    }

    if((tasknum == TASK_2) &&
       (PID_Run_Time_S >= TASK_2_TIMER_LIMIT_S))
    {
        return;
    }

    PID_Run_Time_Ms += TIM5_INTERRUPT_PERIOD_MS;

    if(PID_Run_Time_Ms >= 1000U)
    {
        PID_Run_Time_Ms -= 1000U;
        PID_Run_Time_S++;

        if((tasknum == TASK_2) &&
           (PID_Run_Time_S >= TASK_2_TIMER_LIMIT_S))
        {
            PID_Run_Time_Ms = 0U;
            PID_Run_Time_S = TASK_2_TIMER_LIMIT_S;
        }
    }
}

void PID_Timer_Reset(void)
{
    uint32_t interrupt_state;

    interrupt_state = __get_PRIMASK();
    __disable_irq();

    PID_Run_Time_Ms = 0U;
    PID_Run_Time_S = 0U;

    if(interrupt_state == 0U)
    {
        __enable_irq();
    }
}

void Emm_V5_Control(Emm_V5_Motor_t *motor, float dt)
{
    float position_error;
    float position_output;

    if(motor == 0)
    {
        return;
    }

    /* No ball was recognized: discard this camera data completely. */
    if(Vision_Data.ball_detected == 0U)
    {
        return;
    }

    position_error =
        (float)Vision_Data.error_cx_x10 / 10.0f;

    if((Compensation_Task_State == COMPENSATION_TASK_ARMED) &&
       (position_error < COMPENSATION_TRIGGER_ERROR))
    {
        Compensation_Remaining_Ms = COMPENSATION_DURATION_MS;
        Compensation_Task_State = COMPENSATION_TASK_ACTIVE;
    }

    /* Apply the task-specific position offset before the deadband. */
    if(tasknum == TASK_2)
    {
        position_error -= 15.0f;
    }

    if(Control_AbsFloat(position_error) <= 15.0f)
    {
        position_error = 0.0f;
    }

#if (CONTROL_LOOP_MODE == CONTROL_MODE_POSITION_ONLY)
    /* Position-only mode uses its independent configured period. */
    motor->position_pid.error = position_error;
    position_output = PID_position(&motor->position_pid, dt);
#else
    /*
     * Cascade mode:
     * - velocity inner loop runs every 20 ms;
     * - position outer loop runs every 2 or 3 inner-loop updates;
     * - target_velocity is held between two position-loop updates.
     */
    if(Position_Loop_Count == 0U)
    {
        motor->position_pid.error = position_error;

        motor->target_velocity =
            - PID_position(
                &motor->position_pid,
                dt * (float)CONTROL_CASCADE_POSITION_DIVIDER);
    }

    Position_Loop_Count++;
    if(Position_Loop_Count >= CONTROL_CASCADE_POSITION_DIVIDER)
    {
        Position_Loop_Count = 0U;
    }

    motor->actual_velocity =
        (float)Vision_Data.ball_vx_x10 / 10.0f;
    motor->velocity_pid.error =
        motor->target_velocity - motor->actual_velocity;
    position_output = PID_position(&motor->velocity_pid, dt);
#endif

    if((tasknum == TASK_4) && (Task4_Accel_Valid != 0U))
    {
        position_output += Task4_Accel_FF_Pulse;
    }
#if (TASK5_ACCEL_FF_ENABLE != 0U)
    else if((tasknum == TASK_5) && (Task4_Accel_Valid != 0U))
    {
        position_output += Task5_Accel_FF_Pulse;
    }
#endif
#if (TASK6_ACCEL_FF_ENABLE != 0U)
    else if((tasknum == TASK_6) && (Task4_Accel_Valid != 0U))
    {
        position_output += Task6_Accel_FF_Pulse;
    }
#endif

    if(Compensation_Task_State == COMPENSATION_TASK_ACTIVE)
    {
        /* Positive pulse compensation drives the ball toward +error. */
        position_output += COMPENSATION_OUTPUT_PULSE;
    }

    Control_ApplyMotorPosition(motor, position_output);
}
