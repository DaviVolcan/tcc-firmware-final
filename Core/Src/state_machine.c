#include "state_machine.h"

#include <stdint.h>
#include <stdio.h>

#include "SEGGER_RTT.h"
#include "current_loop.h"
#include "current_profile.h"
#include "drv8301.h"
#include "encoder.h"
#include "foc.h"
#include "motor_calib.h"
#include "openloop_vf.h"
#include "pwm.h"
#include "speed_loop.h"
#include "speed_profile.h"
#include "speed_capture.h"
#include "step_capture.h"

#if !MOTOR_CALIB_ENCODER_OFFSET_FIXED && !STATE_MACHINE_CALIB_ON_RUN
#error "MOTOR_CALIB_ENCODER_OFFSET_FIXED=0 mede o offset na calibracao: exige STATE_MACHINE_CALIB_ON_RUN=1"
#endif

static StateMachine_State currentState;
static StateMachine_FaultCause currentFaultCause;
static uint32_t calibrationTickCount;
static uint32_t runTickCount;

static uint32_t calibRepeatsRemaining;
static uint32_t calibRepeatIntervalTicks;
static uint32_t calibRepeatIdleTickCount;
static uint32_t calibRepeatRunNumber;
static uint32_t calibRepeatTotal;

static uint32_t runCount;

void StateMachine_Init(void)
{
    currentState = STATE_IDLE;
    currentFaultCause = FAULT_CAUSE_NONE;
    calibrationTickCount = 0u;
    runTickCount = 0u;
    calibRepeatsRemaining = 0u;
    calibRepeatIntervalTicks = 0u;
    calibRepeatIdleTickCount = 0u;
    calibRepeatRunNumber = 0u;
    calibRepeatTotal = 0u;
    runCount = 0u;
}

#if !STATE_MACHINE_CALIB_ONLY

static void EnableBridgeAtNullVector(void)
{
    Pwm_SetDuty(PWM_PHASE_A, 0.5f);
    Pwm_SetDuty(PWM_PHASE_B, 0.5f);
    Pwm_SetDuty(PWM_PHASE_C, 0.5f);
    Pwm_Enable();
}

static void EnterRun(void)
{
#if FOC_RUN_MODE == FOC_RUN_MODE_SPEED && SPEED_LOOP_FLUX_ALTERNATE

    {
        const float scale = SpeedLoop_FluxScaleForRun(runCount + 1u);
        SpeedLoop_SetFluxScale(scale);
        char line[48];
        int len = snprintf(line, sizeof(line), "fluxo: RUN %lu com fator %d/100\n",
                           (unsigned long)(runCount + 1u), (int)(scale * 100.0f + 0.5f));
        if (len > 0)
        {
            SEGGER_RTT_WriteString(0, line);
        }
    }
#endif
    Encoder_BeginRunSampling();
#if FOC_RUN_MODE == FOC_RUN_MODE_CURRENT

    CurrentLoop_Reset();
    CurrentProfile_Start((CurrentProfile_Mode)CURRENT_PROFILE_MODE);

    StepCapture_Reset();
#elif FOC_RUN_MODE == FOC_RUN_MODE_SPEED

    CurrentLoop_Reset();
    SpeedLoop_Reset();
    SpeedProfile_Start((SpeedProfile_Mode)SPEED_PROFILE_MODE);
    StepCapture_Reset();

    SpeedCapture_Reset();
#else
    OpenloopVf_Start();
#endif
    currentState = STATE_RUN;
    runTickCount = 0u;
    runCount++;
}
#endif

void StateMachine_RequestRun(void)
{
    if (currentState != STATE_IDLE)
    {
        return;
    }
#if STATE_MACHINE_CALIB_ON_RUN
    currentState = STATE_CALIBRATION;
    calibrationTickCount = 0u;
    MotorCalib_Start();
    Pwm_Enable();
#else

    EnableBridgeAtNullVector();
    EnterRun();
#endif
}

void StateMachine_TriggerFault(StateMachine_FaultCause cause)
{
    if (currentState == STATE_FAULT)
    {
        return;
    }
    currentState = STATE_FAULT;
    currentFaultCause = cause;
    Pwm_Disable();
}

void StateMachine_Update(void)
{
    if (Drv8301_IsFaultActive())
    {
        StateMachine_TriggerFault(FAULT_CAUSE_DRV8301);
        return;
    }

    if (currentState == STATE_CALIBRATION)
    {
        if (MotorCalib_HasError())
        {
            StateMachine_TriggerFault(FAULT_CAUSE_CALIBRATION);
        }
        else if (MotorCalib_IsDone())
        {

            Pwm_Disable();
#if STATE_MACHINE_CALIB_ONLY
            currentState = STATE_IDLE;
            SEGGER_RTT_WriteString(0, "state_machine: calibracao ok - fim (so' calibracao, sem RUN)\n");
#else
            SEGGER_RTT_WriteString(0, "state_machine: calibracao ok - breakpoint aqui para travar o rotor\n");
            EnableBridgeAtNullVector();
            EnterRun();
#endif
        }
        else if (++calibrationTickCount >= STATE_MACHINE_CALIBRATION_TIMEOUT_TICKS)
        {

            StateMachine_TriggerFault(FAULT_CAUSE_CALIBRATION);
        }
        return;
    }

    if (currentState == STATE_RUN)
    {
#if FOC_RUN_MODE == FOC_RUN_MODE_CURRENT
        if (CurrentProfile_HasFault())
        {
            StateMachine_TriggerFault(FAULT_CAUSE_RUN_PROFILE);
        }
        else if (CurrentProfile_IsDone())
#elif FOC_RUN_MODE == FOC_RUN_MODE_SPEED
        if (SpeedProfile_IsDone())
#else
        if (OpenloopVf_IsDone())
#endif
        {
            currentState = STATE_IDLE;
            Pwm_Disable();
        }
        else if (++runTickCount >= STATE_MACHINE_RUN_TIMEOUT_TICKS)
        {

            StateMachine_TriggerFault(FAULT_CAUSE_RUN_TIMEOUT);
        }
        return;
    }

    if (currentState == STATE_IDLE && calibRepeatsRemaining > 0u)
    {
        if (++calibRepeatIdleTickCount >= calibRepeatIntervalTicks)
        {
            calibRepeatIdleTickCount = 0u;
            calibRepeatsRemaining--;
            calibRepeatRunNumber++;

            char line[48];
            int len = snprintf(line, sizeof(line), "motor_calib: repeticao %lu/%lu\n",
                                (unsigned long)calibRepeatRunNumber, (unsigned long)calibRepeatTotal);
            if (len > 0)
            {
                SEGGER_RTT_WriteString(0, line);
            }

            StateMachine_RequestRun();
        }
    }
}

StateMachine_State StateMachine_GetState(void)
{
    return currentState;
}

StateMachine_FaultCause StateMachine_GetFaultCause(void)
{
    return currentFaultCause;
}

uint32_t StateMachine_GetRunCount(void)
{
    return runCount;
}

void StateMachine_ArmCalibRepeat(uint32_t repeatCount, uint32_t intervalTicks)
{
    calibRepeatsRemaining = repeatCount;
    calibRepeatIntervalTicks = intervalTicks;
    calibRepeatIdleTickCount = 0u;
    calibRepeatRunNumber = 0u;
    calibRepeatTotal = repeatCount;
}
