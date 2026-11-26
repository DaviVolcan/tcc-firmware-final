

#ifndef BRAKE_H
#define BRAKE_H

#include <math.h>
#include <stdbool.h>

#ifndef BRAKE_RESISTANCE_OHM
#define BRAKE_RESISTANCE_OHM 4.0f
#endif

#ifndef BRAKE_VBUS_ON_V
#define BRAKE_VBUS_ON_V 48.0f
#endif
#ifndef BRAKE_VBUS_FULL_V
#define BRAKE_VBUS_FULL_V 49.5f
#endif

#ifndef BRAKE_DUTY_MAX
#define BRAKE_DUTY_MAX 0.95f
#endif

_Static_assert(BRAKE_VBUS_FULL_V > BRAKE_VBUS_ON_V,
               "BRAKE_VBUS_FULL_V precisa ser maior que BRAKE_VBUS_ON_V");

_Static_assert(BRAKE_DUTY_MAX > 0.0f && BRAKE_DUTY_MAX <= 1.0f,
               "BRAKE_DUTY_MAX precisa estar em (0, 1]");

static inline float Brake_ComputeDuty(float vbus, bool inhibited)
{
    if (inhibited || !isfinite(vbus) || vbus <= BRAKE_VBUS_ON_V)
    {
        return 0.0f;
    }
    if (vbus >= BRAKE_VBUS_FULL_V)
    {
        return BRAKE_DUTY_MAX;
    }
    return BRAKE_DUTY_MAX * (vbus - BRAKE_VBUS_ON_V) / (BRAKE_VBUS_FULL_V - BRAKE_VBUS_ON_V);
}

void Brake_Init(void);

void Brake_OnControlTick(float vbus);

void Brake_Inhibit(void);

void Brake_ForceOff(void);

float Brake_GetDuty(void);

#endif
