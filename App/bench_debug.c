#include "bench_debug.h"

#include "state_machine.h"

#ifndef MOTOR_CALIB_DEBUG_REPEAT_COUNT
#define MOTOR_CALIB_DEBUG_REPEAT_COUNT 1u
#endif

#ifndef MOTOR_CALIB_DEBUG_REPEAT_INTERVAL_TICKS
#define MOTOR_CALIB_DEBUG_REPEAT_INTERVAL_TICKS 3000u
#endif

void BenchDebug_ArmCalibRepeat(void)
{
    StateMachine_ArmCalibRepeat(MOTOR_CALIB_DEBUG_REPEAT_COUNT,
                                 MOTOR_CALIB_DEBUG_REPEAT_INTERVAL_TICKS);
}
