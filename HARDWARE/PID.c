#include "PID.h"

// 将输出限制在 PID_t 设置的输出范围内。
static float PID_limit_output(const PID_t *pid, float value)
{
    if(value > pid->output_max)
    {
        value = pid->output_max;
    }
    else if(value < pid->output_min)
    {
        value = pid->output_min;
    }

    return value;
}

// 将位置式 PID 的误差累计值限制在 ±integral_limit 范围内。
static float PID_limit_integral(const PID_t *pid, float value)
{
    if(value > pid->integral_limit)
    {
        value = pid->integral_limit;
    }
    else if(value < -pid->integral_limit)
    {
        value = -pid->integral_limit;
    }

    return value;
}

void PID_init(PID_t *pid, float kp, float ki, float kd,
              float target, float integral_limit,
              float output_min, float output_max)
{
    float temp;

    if(pid == 0)
    {
        return;
    }

    // 积分限幅使用绝对值，传入负数时自动转换为正数。
    if(integral_limit < 0.0f)
    {
        integral_limit = -integral_limit;
    }

    // 保证 output_min 始终小于或等于 output_max。
    if(output_min > output_max)
    {
        temp = output_min;
        output_min = output_max;
        output_max = temp;
    }

    pid->kp             = kp;
    pid->ki             = ki;
    pid->kd             = kd;
    pid->target         = target;
    pid->integral_limit = integral_limit;
    pid->output_min     = output_min;
    pid->output_max     = output_max;

    pid->current        = 0.0f;
    pid->error          = 0.0f;
    pid->last_error     = 0.0f;
    pid->prev_error     = 0.0f;
    pid->integral       = 0.0f;
    pid->last_current   = 0.0f;
    pid->derivative     = 0.0f;
    pid->derivative_filter_tau = 0.06f;
    pid->integral_separation   = 1.0f;
    pid->initialized    = 0U;
    pid->output         = 0.0f;
}

void PID_reset(PID_t *pid)
{
    if(pid == 0)
    {
        return;
    }

    // 保留 PID 参数、目标值和限幅，只清除计算过程中的历史状态。
    pid->current    = 0.0f;
    pid->error      = 0.0f;
    pid->last_error = 0.0f;
    pid->prev_error = 0.0f;
    pid->integral   = 0.0f;
    pid->last_current = 0.0f;
    pid->derivative = 0.0f;
    pid->initialized = 0U;
    pid->output     = 0.0f;
}

float PID_position(PID_t *pid, float dt)
{
    float derivative;

    if(pid == 0)
    {
        return 0.0f;
    }

    // 位置式 PID：
    // u(k) = Kp*e(k) + Ki*Σe(k) + Kd*[e(k)-e(k-1)]
    // pid->error = pid->target - pid->current;
    pid->integral += pid->error * dt;
    pid->integral = PID_limit_integral(pid, pid->integral);
    derivative = (pid->error - pid->last_error) / dt;

    pid->output = pid->kp * pid->error
                + pid->ki * pid->integral
                + pid->kd * derivative;
    pid->output = PID_limit_output(pid, pid->output);

    pid->prev_error = pid->last_error;
    pid->last_error = pid->error;

    return pid->output;
}

float PID_increment(PID_t *pid)
{
    float increment;

    if(pid == 0)
    {
        return 0.0f;
    }

    // 增量式 PID：
    // Δu(k) = Kp*[e(k)-e(k-1)] + Ki*e(k)
    //         + Kd*[e(k)-2e(k-1)+e(k-2)]
    pid->error = pid->target - pid->current;

    increment = pid->kp * (pid->error - pid->last_error)
              + pid->ki * pid->error
              + pid->kd * (pid->error
                          - 2.0f * pid->last_error
                          + pid->prev_error);

    pid->output += increment;
    pid->output = PID_limit_output(pid, pid->output);

    pid->prev_error = pid->last_error;
    pid->last_error = pid->error;

    return pid->output;
}
