#include "pi.h"

#include <stdbool.h>

void Pi_Init(Pi_State* pi, float kp, float ki, float ts)
{
    pi->kp = kp;
    pi->kiTs = ki * ts;
    pi->integral = 0.0f;
}

void Pi_Reset(Pi_State* pi)
{
    pi->integral = 0.0f;
}

float Pi_Update(Pi_State* pi, float error, float feedForward, float outMin, float outMax)
{
    float integralCandidate = pi->integral + pi->kiTs * error;
    float out = pi->kp * error + integralCandidate + feedForward;

    bool clampHigh = (out > outMax);
    bool clampLow = (out < outMin);
    if (clampHigh)
    {
        out = outMax;
    }
    else if (clampLow)
    {
        out = outMin;
    }

#if PI_ANTIWINDUP_ENABLE
    bool pushingFurther = (clampHigh && error > 0.0f) || (clampLow && error < 0.0f);
    if (!pushingFurther)
    {
        pi->integral = integralCandidate;
    }
#else
    pi->integral = integralCandidate;
#endif

    return out;
}
