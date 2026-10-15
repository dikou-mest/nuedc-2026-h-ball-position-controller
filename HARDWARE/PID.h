#ifndef __PID_H__
#define __PID_H__

#include "main.h"

#define PID_DEFAULT_SAMPLE_TIME_S    0.01f

void  PID_init(PID_t *pid, float kp, float ki, float kd,
               float target, float integral_limit,
               float output_min, float output_max);

void  PID_reset(PID_t *pid);

float PID_position(PID_t *pid, float dt);

float PID_increment(PID_t *pid);

#endif
