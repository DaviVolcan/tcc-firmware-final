#include "pwm.h"

#include "main.h"

static uint32_t arr;
static uint8_t initialized;

static const uint32_t phaseChannel[PWM_PHASE_COUNT] = {
    TIM_CHANNEL_1,
    TIM_CHANNEL_2,
    TIM_CHANNEL_3,
};

void Pwm_Init(void)
{

    arr = __HAL_TIM_GET_AUTORELOAD(&htim1);
    initialized = 1;

    Pwm_Disable();
    for (Pwm_Phase phase = PWM_PHASE_A; phase < PWM_PHASE_COUNT; phase++)
    {
        Pwm_SetDuty(phase, 0.0f);
    }
}

void Pwm_StartAdcTrigger(void)
{
    if (!initialized)
    {
        return;
    }
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, arr - PWM_ADC_TRIGGER_OFFSET_COUNTS);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
}

void Pwm_Enable(void)
{
    for (int i = 0; i < PWM_PHASE_COUNT; i++)
    {
        HAL_TIM_PWM_Start(&htim1, phaseChannel[i]);
        HAL_TIMEx_PWMN_Start(&htim1, phaseChannel[i]);
    }
}

void Pwm_Disable(void)
{
    for (int i = 0; i < PWM_PHASE_COUNT; i++)
    {
        HAL_TIM_PWM_Stop(&htim1, phaseChannel[i]);
        HAL_TIMEx_PWMN_Stop(&htim1, phaseChannel[i]);
    }
}

float Pwm_SetDuty(Pwm_Phase phase, float duty)
{
    if (phase >= PWM_PHASE_COUNT || !initialized)
    {
        return 0.0f;
    }

    if (duty < PWM_DUTY_MIN)
    {
        duty = PWM_DUTY_MIN;
    }
    else if (duty > PWM_DUTY_MAX)
    {
        duty = PWM_DUTY_MAX;
    }

    uint32_t ccr = (uint32_t)(duty * (float)arr);
    __HAL_TIM_SET_COMPARE(&htim1, phaseChannel[phase], ccr);

    return duty;
}

float Pwm_VoltageToDuty(float volts, float vbus)
{
    if (vbus < PWM_VBUS_MIN_V)
    {
        return 0.0f;
    }

    return volts / vbus;
}

float Pwm_SetPhaseVoltage(Pwm_Phase phase, float volts, float vbus)
{
    return Pwm_SetDuty(phase, Pwm_VoltageToDuty(volts, vbus));
}
