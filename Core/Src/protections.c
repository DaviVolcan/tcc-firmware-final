#include "protections.h"

#include <math.h>
#include <stdint.h>

#include "ntc.h"

StateMachine_FaultCause Protections_CheckBusVoltage(float vbus)
{
    if (vbus > PROTECTIONS_VBUS_OVERVOLTAGE_V)
    {
        return FAULT_CAUSE_OVERVOLTAGE;
    }
    if (vbus < PROTECTIONS_VBUS_UNDERVOLTAGE_V)
    {
        return FAULT_CAUSE_UNDERVOLTAGE;
    }
    return FAULT_CAUSE_NONE;
}

StateMachine_FaultCause Protections_CheckOvercurrent(float ib, float ic)
{

    float ia = -ib - ic;
    if (fabsf(ia) > PROTECTIONS_OVERCURRENT_A ||
        fabsf(ib) > PROTECTIONS_OVERCURRENT_A ||
        fabsf(ic) > PROTECTIONS_OVERCURRENT_A)
    {
        return FAULT_CAUSE_OVERCURRENT;
    }
    return FAULT_CAUSE_NONE;
}

StateMachine_FaultCause Protections_CheckOvertemperature(float m0Temp, float auxTemp)
{
    static uint32_t overTempTicks = 0;
    if (m0Temp > NTC_M0_SHUTDOWN_C || auxTemp > NTC_AUX_SHUTDOWN_C)
    {
        if (++overTempTicks >= PROTECTIONS_OVERTEMP_DEBOUNCE_TICKS)
        {
            return FAULT_CAUSE_OVERTEMPERATURE;
        }
    }
    else
    {
        overTempTicks = 0;
    }
    return FAULT_CAUSE_NONE;
}
