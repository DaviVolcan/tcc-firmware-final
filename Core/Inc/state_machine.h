

#ifndef STATE_MACHINE_H
#define STATE_MACHINE_H

#include <stdint.h>

#ifndef STATE_MACHINE_CALIBRATION_TIMEOUT_TICKS
#define STATE_MACHINE_CALIBRATION_TIMEOUT_TICKS 15000u
#endif

#ifndef STATE_MACHINE_RUN_TIMEOUT_TICKS
#define STATE_MACHINE_RUN_TIMEOUT_TICKS 20000u
#endif

#ifndef STATE_MACHINE_CALIB_ON_RUN
#define STATE_MACHINE_CALIB_ON_RUN 0
#endif

#ifndef STATE_MACHINE_CALIB_ONLY
#define STATE_MACHINE_CALIB_ONLY 0
#endif
#if STATE_MACHINE_CALIB_ONLY && !STATE_MACHINE_CALIB_ON_RUN
#error "STATE_MACHINE_CALIB_ONLY exige STATE_MACHINE_CALIB_ON_RUN=1"
#endif

typedef enum
{
    STATE_IDLE = 0,
    STATE_CALIBRATION,
    STATE_RUN,
    STATE_FAULT,
} StateMachine_State;

typedef enum
{
    FAULT_CAUSE_NONE = 0,
    FAULT_CAUSE_OVERVOLTAGE,
    FAULT_CAUSE_UNDERVOLTAGE,
    FAULT_CAUSE_OVERCURRENT,
    FAULT_CAUSE_OVERTEMPERATURE,
    FAULT_CAUSE_DRV8301,
    FAULT_CAUSE_INIT,
    FAULT_CAUSE_CALIBRATION,

    FAULT_CAUSE_RUN_TIMEOUT,
    FAULT_CAUSE_ENCODER,
    FAULT_CAUSE_RUN_PROFILE,
} StateMachine_FaultCause;

void StateMachine_Init(void);

void StateMachine_Update(void);

void StateMachine_RequestRun(void);

void StateMachine_TriggerFault(StateMachine_FaultCause cause);

StateMachine_State StateMachine_GetState(void);
StateMachine_FaultCause StateMachine_GetFaultCause(void);

uint32_t StateMachine_GetRunCount(void);

void StateMachine_ArmCalibRepeat(uint32_t repeatCount, uint32_t intervalTicks);

#endif
