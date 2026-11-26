#include "velocity_pll.h"

#define VPLL_PI 3.14159265358979f
#define VPLL_TWO_PI 6.28318530717959f

static float WrapPi(float x)
{
    while (x > VPLL_PI)
        x -= VPLL_TWO_PI;
    while (x <= -VPLL_PI)
        x += VPLL_TWO_PI;
    return x;
}

static float Wrap2Pi(float x)
{
    while (x >= VPLL_TWO_PI)
        x -= VPLL_TWO_PI;
    while (x < 0.0f)
        x += VPLL_TWO_PI;
    return x;
}

void VelocityPll_Reset(VelocityPll_State* s)
{
    s->thetaRad = 0.0f;
    s->omegaRadPerSec = 0.0f;
    s->iqLowA = 0.0f;
    s->initialized = false;
}

void VelocityPll_Init(VelocityPll_State* s, float omega0RadPerSec, float ffGain, float hpCutHz)
{
    s->kp = 2.0f * omega0RadPerSec;
    s->ki = omega0RadPerSec * omega0RadPerSec;
    s->ffGain = ffGain;
    s->hpCutHz = hpCutHz;
    VelocityPll_Reset(s);
}

void VelocityPll_Update(VelocityPll_State* s, float angleRad, float iqA, float dtSec)
{
    if (dtSec <= 0.0f)
        return;

    if (!s->initialized) {
        s->thetaRad = angleRad;
        s->omegaRadPerSec = 0.0f;
        s->iqLowA = iqA;
        s->initialized = true;
        return;
    }

    s->iqLowA += (VPLL_TWO_PI * s->hpCutHz * dtSec) * (iqA - s->iqLowA);
    float iqHpA = (s->hpCutHz > 0.0f) ? (iqA - s->iqLowA) : iqA;

    s->thetaRad += s->omegaRadPerSec * dtSec;
    s->omegaRadPerSec += s->ffGain * iqHpA * dtSec;

    float err = WrapPi(angleRad - s->thetaRad);
    s->thetaRad += s->kp * dtSec * err;
    s->omegaRadPerSec += s->ki * dtSec * err;

    s->thetaRad = Wrap2Pi(s->thetaRad);
}
