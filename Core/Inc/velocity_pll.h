

#ifndef VELOCITY_PLL_H
#define VELOCITY_PLL_H

#include <stdbool.h>

#ifndef VELOCITY_PLL_BW_RADS
#define VELOCITY_PLL_BW_RADS 830.0f
#endif

#ifndef VELOCITY_PLL_FF_BW_RADS
#define VELOCITY_PLL_FF_BW_RADS 300.0f
#endif

#ifndef VELOCITY_PLL_FF_HP_HZ
#define VELOCITY_PLL_FF_HP_HZ 1.0f
#endif

typedef struct
{
    float kp, ki;
    float ffGain;
    float hpCutHz;
    float thetaRad;
    float omegaRadPerSec;
    float iqLowA;
    bool initialized;
} VelocityPll_State;

void VelocityPll_Init(VelocityPll_State* s, float omega0RadPerSec, float ffGain, float hpCutHz);

void VelocityPll_Reset(VelocityPll_State* s);

void VelocityPll_Update(VelocityPll_State* s, float angleRad, float iqA, float dtSec);

#endif
