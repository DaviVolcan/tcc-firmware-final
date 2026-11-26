

#ifndef PI_H
#define PI_H

#ifndef PI_ANTIWINDUP_ENABLE
#define PI_ANTIWINDUP_ENABLE 1
#endif

typedef struct
{
    float kp;
    float kiTs;
    float integral;
} Pi_State;

void Pi_Init(Pi_State* pi, float kp, float ki, float ts);

void Pi_Reset(Pi_State* pi);

float Pi_Update(Pi_State* pi, float error, float feedForward, float outMin, float outMax);

#endif
