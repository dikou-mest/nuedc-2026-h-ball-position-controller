#ifndef __COMMON_TYPEDEF_H__
#define __COMMON_TYPEDEF_H__ 

#include <stdint.h>

// =================================================================================================
// PID 控制器结构体
// =================================================================================================
typedef struct
{
    float kp;                       // 比例系数
    float ki;                       // 积分系数
    float kd;                       // 微分系数

    float target;                   // 目标值
    float current;                  // 当前实际值，执行 PID 计算前由用户更新

    float error;                    // 当前误差：target - current
    float last_error;               // 上一次误差
    float prev_error;               // 上上次误差，增量式 PID 计算微分项时使用
    float integral;                 // 位置式 PID 的误差累计值
    float integral_limit;           // 积分绝对值上限，积分范围为 ±integral_limit

    float last_current;             // 上一次测量值，用于计算测量速度
    float derivative;               // 低通滤波后的测量速度
    float derivative_filter_tau;    // 测量速度低通滤波时间常数，单位 s
    float integral_separation;      // 积分分离阈值，<=0 表示始终允许积分
    uint8_t initialized;            // 首次有效测量标志

    float output;                   // 当前 PID 输出
    float output_min;               // PID 输出下限
    float output_max;               // PID 输出上限
} PID_t;

// =================================================================================================
// Emm_V5 钢球位置控制结构体
// =================================================================================================
typedef struct
{
    PID_t position_pid;             // 位置环 PID
    PID_t velocity_pid;             // 串级模式的速度内环 PID

    float target_position;          // 钢球目标位置，单位 cm
    float actual_position;          // 摄像头识别的钢球实际位置，单位 cm
    float target_velocity;          // 串级位置环输出的目标速度
    float actual_velocity;          // 摄像头识别的实际速度
    float target_angle;             // 电机目标脉冲折算出的摆杆角度，单位 °
    float pulses_per_degree;        // 摆杆每变化 1° 所需的电机脉冲数

    uint32_t target_pulse;          // 当前目标位置对应的绝对脉冲数
    uint16_t motor_velocity;        // 电机位置模式速度，单位 RPM
    uint8_t motor_acceleration;     // 电机位置模式加速度
    uint8_t motor_address;          // Emm_V5 电机地址
    uint8_t motor_direction;        // 0：CW，1：CCW
    uint8_t recognition_success;    // 1：钢球识别成功，0：识别失败
} Emm_V5_Motor_t;

#endif
