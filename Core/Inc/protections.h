

#ifndef PROTECTIONS_H
#define PROTECTIONS_H

#include "state_machine.h"

#ifndef PROTECTIONS_VBUS_OVERVOLTAGE_V
#define PROTECTIONS_VBUS_OVERVOLTAGE_V 50.0f
#endif
#ifndef PROTECTIONS_VBUS_UNDERVOLTAGE_V
#define PROTECTIONS_VBUS_UNDERVOLTAGE_V 10.0f
#endif
#ifndef PROTECTIONS_OVERCURRENT_A
#define PROTECTIONS_OVERCURRENT_A 30.0f
#endif
#ifndef PROTECTIONS_OVERTEMP_DEBOUNCE_TICKS
#define PROTECTIONS_OVERTEMP_DEBOUNCE_TICKS 10u
#endif

StateMachine_FaultCause Protections_CheckBusVoltage(float vbus);
StateMachine_FaultCause Protections_CheckOvercurrent(float ib, float ic);
StateMachine_FaultCause Protections_CheckOvertemperature(float m0Temp, float auxTemp);

#endif
