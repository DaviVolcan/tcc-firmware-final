#include "speed_loop.h"

#include <stdbool.h>

#include "fuzzy.h"
#include "pi.h"

#define SPEED_LOOP_TWO_PI (2.0f * 3.14159265358979323846f)

static Pi_State piSpeed;
static FuzzyPi_State fuzzySpeed;

static FuzzyPi_State fuzzySpeedUnit;
static uint8_t controller;

#define PID_TF_S (SPEED_LOOP_PID_ALPHA * SPEED_LOOP_TAU_S)
#define PID_DEN (PID_TF_S + SPEED_LOOP_DT_S)
static const float leadPole = PID_TF_S / PID_DEN;
static const float leadGain = (SPEED_LOOP_PID_TAU_D_S - PID_TF_S) / PID_DEN;
static float lead;
static float omegaPrev;

static bool havePrev;

#if SPEED_LOOP_FLUX_ALTERNATE

static float outMaxA = SPEED_LOOP_OUT_MAX_A;
#define SPEED_LOOP_STEP_MAX_A outMaxA
#else
#define SPEED_LOOP_STEP_MAX_A SPEED_LOOP_OUT_MAX_A
#endif

static void ComputeGains(float scale)
{
    float kt = SPEED_LOOP_KT_NM_PER_A;
    float wc = SPEED_LOOP_TWO_PI * SPEED_LOOP_FC_HZ;
    float kp = scale * SPEED_LOOP_INERTIA_KGM2 * wc / kt;
    float ki = kp / SPEED_LOOP_TAU_S;
    Pi_Init(&piSpeed, kp, ki, SPEED_LOOP_DT_S);

    float ge = 1.0f / SPEED_LOOP_FUZZY_E_MAX_RADS;
    float gu = ki * SPEED_LOOP_DT_S / (SPEED_LOOP_FUZZY_SLOPE * ge);
    float gde = kp / (SPEED_LOOP_FUZZY_SLOPE * gu);
    FuzzyPi_Init(&fuzzySpeed, ge, gde, gu);

    float guUnit = ki * SPEED_LOOP_DT_S / (SPEED_LOOP_FUZZY_SLOPE_UNIT * ge);
    FuzzyPi_Init(&fuzzySpeedUnit, ge, gde, guUnit);
}

void SpeedLoop_Init(void)
{
    ComputeGains(SPEED_LOOP_OUT_SCALE);
#if SPEED_LOOP_FLUX_ALTERNATE
    outMaxA = SPEED_LOOP_OUT_MAX_A;
#endif
    controller = SPEED_LOOP_CONTROLLER;
    SpeedLoop_Reset();
}

#if SPEED_LOOP_FLUX_ALTERNATE
void SpeedLoop_SetFluxScale(float scale)
{
    ComputeGains(scale);
    outMaxA = scale * SPEED_LOOP_IQ_MAX_A;
    SpeedLoop_Reset();
}
#endif

void SpeedLoop_SetController(uint8_t c)
{
    controller = c;
    SpeedLoop_Reset();
}

uint8_t SpeedLoop_GetController(void)
{
    return controller;
}

void SpeedLoop_Reset(void)
{
    Pi_Reset(&piSpeed);
    FuzzyPi_Reset(&fuzzySpeed);
    FuzzyPi_Reset(&fuzzySpeedUnit);
    lead = 0.0f;
    omegaPrev = 0.0f;
    havePrev = false;
}

float SpeedLoop_Step(float omegaRef, float omega)
{
    if (controller == SPEED_LOOP_CONTROLLER_FUZZY)
    {
        return FuzzyPi_Update(&fuzzySpeed, omegaRef - omega, -SPEED_LOOP_STEP_MAX_A, SPEED_LOOP_STEP_MAX_A);
    }
    if (controller == SPEED_LOOP_CONTROLLER_FUZZY_S1)
    {
        return FuzzyPi_Update(&fuzzySpeedUnit, omegaRef - omega, -SPEED_LOOP_STEP_MAX_A, SPEED_LOOP_STEP_MAX_A);
    }
    float omegaFb = omega;
    if (controller == SPEED_LOOP_CONTROLLER_PID)
    {

        if (havePrev)
        {
            lead = leadPole * lead + leadGain * (omega - omegaPrev);
        }
        omegaPrev = omega;
        havePrev = true;
        omegaFb = omega + lead;
    }
    return Pi_Update(&piSpeed, omegaRef - omegaFb, 0.0f, -SPEED_LOOP_STEP_MAX_A, SPEED_LOOP_STEP_MAX_A);
}
