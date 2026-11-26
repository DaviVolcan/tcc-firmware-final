

#ifndef PWM_H
#define PWM_H

#include <stdint.h>

#ifndef PWM_DUTY_MIN
#define PWM_DUTY_MIN 0.0f
#endif
#ifndef PWM_DUTY_MAX
#define PWM_DUTY_MAX 0.95f
#endif

#ifndef PWM_VBUS_MIN_V
#define PWM_VBUS_MIN_V 1.0f
#endif

#ifndef PWM_ADC_TRIGGER_OFFSET_COUNTS
#define PWM_ADC_TRIGGER_OFFSET_COUNTS 5u
#endif

typedef enum
{
    PWM_PHASE_A = 0,
    PWM_PHASE_B,
    PWM_PHASE_C,
    PWM_PHASE_COUNT
} Pwm_Phase;

void Pwm_Init(void);

void Pwm_StartAdcTrigger(void);

void Pwm_Enable(void);

void Pwm_Disable(void);

float Pwm_SetDuty(Pwm_Phase phase, float duty);

float Pwm_VoltageToDuty(float volts, float vbus);

float Pwm_SetPhaseVoltage(Pwm_Phase phase, float volts, float vbus);

#endif
