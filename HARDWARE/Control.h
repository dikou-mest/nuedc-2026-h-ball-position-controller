#ifndef __CONTROL_H__
#define __CONTROL_H__

#include "main.h"

/*
 * ================= User control configuration =================
 *
 * Current mode: position-speed cascade control.
 * The position outer loop produces the target ball velocity, and the
 * velocity inner loop produces the motor-position command.
 *
 * Position-only mode uses CONTROL_POSITION_ONLY_PERIOD_MS.
 *
 * In cascade mode the velocity inner loop runs every 20 ms.
 * Set CONTROL_CASCADE_POSITION_PERIOD_MS to:
 *   40U: position loop is 2 times the velocity-loop period
 *   60U: position loop is 3 times the velocity-loop period
 */
#define CONTROL_MODE_POSITION_ONLY        0U
#define CONTROL_MODE_CASCADE              1U

#define CONTROL_LOOP_MODE                 CONTROL_MODE_CASCADE
#define CONTROL_POSITION_ONLY_PERIOD_MS   20U
#define CONTROL_CASCADE_VELOCITY_PERIOD_MS 20U
#define CONTROL_CASCADE_POSITION_PERIOD_MS 40U

#define CONTROL_CASCADE_POSITION_DIVIDER \
    (CONTROL_CASCADE_POSITION_PERIOD_MS / \
     CONTROL_CASCADE_VELOCITY_PERIOD_MS)

/* Task 4 MPU6050 X-axis acceleration feedforward configuration. */
#define TASK4_ACCEL_FF_GAIN_PULSE_PER_G    (-300.0f)
#define TASK4_ACCEL_FF_LIMIT_PULSE         200.0f

/* Task 5 uses the same acceleration input, but has independent FF settings. */
#define TASK5_ACCEL_FF_ENABLE              1U
#define TASK5_ACCEL_FF_GAIN_PULSE_PER_G    (-110.0f)
#define TASK5_ACCEL_FF_LIMIT_PULSE         70.0f

/* Task 6 uses the same acceleration input, but has independent FF settings. */
#define TASK6_ACCEL_FF_ENABLE              1U
#define TASK6_ACCEL_FF_GAIN_PULSE_PER_G    (-110.0f)
#define TASK6_ACCEL_FF_LIMIT_PULSE         70.0f

#define TASK4_ACCEL_X_ZERO_G               0.04f
#define TASK4_ACCEL_FILTER_ALPHA           0.20f
#define TASK4_ACCEL_SAMPLE_PERIOD_MS       20U
#define TASK4_ACCEL_CALIBRATION_SAMPLES    200U
#define TASK4_ACCEL_CALIBRATION_DELAY_MS   2U
#define TASK4_ACCEL_CALIBRATION_MAX_TRIES  400U

/* KEY4 one-shot compensation task configuration. */
#define COMPENSATION_TRIGGER_ERROR        (-12.0f)
#define COMPENSATION_OUTPUT_PULSE         30.0f
#define COMPENSATION_DURATION_MS          450U

#define COMPENSATION_TASK_OFF             0U
#define COMPENSATION_TASK_ARMED           1U
#define COMPENSATION_TASK_ACTIVE          2U
#define COMPENSATION_TASK_DONE            3U

/* Menu task numbers. */
#define TASK_1                            1U
#define TASK_2                            2U
#define TASK_3                            3U
#define TASK_4                            4U
#define TASK_5                            5U
#define TASK_6                            6U
#define TASK_COUNT                        6U
#define TASK_2_TIMER_LIMIT_S              7U

extern Emm_V5_Motor_t Emm_V5_Motor;
extern volatile uint8_t PID_Flag;
extern volatile uint32_t PID_Run_Time_S;
extern volatile uint8_t Compensation_Task_State;
extern volatile uint8_t tasknum;
extern volatile float Task4_Accel_X_G;
extern volatile float Task4_Accel_FF_Pulse;
extern volatile float Task5_Accel_FF_Pulse;
extern volatile float Task6_Accel_FF_Pulse;
extern volatile uint8_t Task4_Accel_Valid;

void Control_Init(void);
void Control_Update(void);
void Control_SetTask4AccelX(float accel_x_g, uint8_t valid);
void task1(void);
void task2(void);
void task3(void);
void task4(void);
void task5(void);
void task6(void);
void Emm_V5_Control(Emm_V5_Motor_t *motor, float dt);
void PID_Timer_Tick(void);
void PID_Timer_Reset(void);
void Compensation_Timer_Tick(void);

#endif
