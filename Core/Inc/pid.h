#ifndef PID_H
#define PID_H

typedef struct {
    float kp, ki, kd;
    float i_max, out_max;
    float err_last, integral;
} SimplePID;

void PID_Init(SimplePID *pid, float kp, float ki, float kd, float i_max, float out_max);
float PID_Calc(SimplePID *pid, float ref, float fdb);


#endif
