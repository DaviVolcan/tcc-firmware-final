#include "brake.h"

#include <stdint.h>

#include "main.h"

static uint32_t periodCounts;
static uint8_t initialized;

static volatile bool inhibited;
static volatile float appliedDuty;

void Brake_Init(void)
{

    periodCounts = __HAL_TIM_GET_AUTORELOAD(&htim2) + 1u;
    inhibited = false;
    appliedDuty = 0.0f;
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, 0u);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);
    initialized = 1;
}

void Brake_OnControlTick(float vbus)
{
    if (!initialized)
    {
        return;
    }
    float duty = Brake_ComputeDuty(vbus, inhibited);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, (uint32_t)(duty * (float)periodCounts));
    appliedDuty = duty;
}

void Brake_Inhibit(void)
{

    inhibited = true;
    if (initialized)
    {
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, 0u);
        appliedDuty = 0.0f;
    }
}

void Brake_ForceOff(void)
{
    if (initialized)
    {
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, 0u);
        appliedDuty = 0.0f;
    }
}

float Brake_GetDuty(void)
{
    return appliedDuty;
}
