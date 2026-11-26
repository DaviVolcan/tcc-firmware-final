#include "current_loop.h"

#include <math.h>

#include "pi.h"
#include "pwm.h"

#define CURRENT_LOOP_SQRT3 1.7320508f

static Pi_State piD;
static Pi_State piQ;

void CurrentLoop_Init(void)
{

    float ki = CURRENT_LOOP_RS_OHM / CURRENT_LOOP_TAU_S;
    Pi_Init(&piD, CURRENT_LOOP_LD_H / CURRENT_LOOP_TAU_S, ki, CURRENT_LOOP_DT_S);
    Pi_Init(&piQ, CURRENT_LOOP_LQ_H / CURRENT_LOOP_TAU_S, ki, CURRENT_LOOP_DT_S);
}

void CurrentLoop_Reset(void)
{
    Pi_Reset(&piD);
    Pi_Reset(&piQ);
}

float CurrentLoop_VoltageCeiling(float vbus)
{
    float ceiling = (PWM_DUTY_MAX - PWM_DUTY_MIN) * vbus / CURRENT_LOOP_SQRT3;
    return (ceiling > 0.0f) ? ceiling : 0.0f;
}

void CurrentLoop_Step(const CurrentLoop_Input* in, CurrentLoop_Output* out)
{
    float vmax = CurrentLoop_VoltageCeiling(in->vbus);
    if (in->vLimit > 0.0f && in->vLimit < vmax)
    {
        vmax = in->vLimit;
    }

    if (CURRENT_LOOP_VMAX_CAP_V > 0.0f && vmax > CURRENT_LOOP_VMAX_CAP_V)
    {
        vmax = CURRENT_LOOP_VMAX_CAP_V;
    }

    float ffD = 0.0f;
    float ffQ = 0.0f;
#if CURRENT_LOOP_FF_ENABLE

    ffD = -in->omegaE * CURRENT_LOOP_LQ_H * in->iq;
    ffQ = in->omegaE * (CURRENT_LOOP_LD_H * in->id + CURRENT_LOOP_LAMBDA_M_WB);
#endif

    float vd = Pi_Update(&piD, in->idRef - in->id, ffD, -vmax, vmax);
    float vqSq = vmax * vmax - vd * vd;
    float vqMax = (vqSq > 0.0f) ? sqrtf(vqSq) : 0.0f;
    float vq = Pi_Update(&piQ, in->iqRef - in->iq, ffQ, -vqMax, vqMax);

    out->vd = vd;
    out->vq = vq;
    out->saturated = (fabsf(vd) >= vmax) || (fabsf(vq) >= vqMax);
}
