#include "pid.h"

void PID_Init(SimplePID *pid, float kp, float ki, float kd, float i_max, float out_max)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->i_max = i_max;
    pid->out_max = out_max;
    pid->err_last = 0;
    pid->integral = 0;
}

float PID_Calc(SimplePID *pid, float ref, float fdb)
{
    float err = ref - fdb;
    
    // 积分限幅
    pid->integral += err;
    if (pid->integral > pid->i_max) pid->integral = pid->i_max;
    if (pid->integral < -pid->i_max) pid->integral = -pid->i_max;
    
    // 微分
    float derivative = err - pid->err_last;
    pid->err_last = err;
    
    float out = pid->kp * err + pid->ki * pid->integral + pid->kd * derivative;
    
    // 输出限幅
    if (out > pid->out_max) out = pid->out_max;
    if (out < -pid->out_max) out = -pid->out_max;
    
    return out;
}
