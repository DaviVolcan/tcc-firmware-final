#include "foc.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "dsp/controller_functions.h"
#include "brake.h"
#include "current_loop.h"
#include "current_profile.h"
#include "encoder.h"
#include "motor_calib.h"
#include "openloop_vf.h"
#include "pwm.h"
#include "sensor_data.h"
#include "speed_loop.h"
#include "speed_profile.h"
#include "state_machine.h"
#include "speed_capture.h"
#include "step_capture.h"
#include "sysview.h"

#if FOC_VELOCITY_PLL_COMPARE && SPEED_PROFILE_LPF_COMPARE
#error "FOC_VELOCITY_PLL_COMPARE e SPEED_PROFILE_LPF_COMPARE sao mutuamente exclusivas"
#endif

#if FOC_VELOCITY_PLL_COMPARE && (SPEED_PROFILE_PASSES != 5)
#error "FOC_VELOCITY_PLL_COMPARE exige SPEED_PROFILE_PASSES == 5"
#endif
#if FOC_VELOCITY_PLL_COMPARE && (FOC_RUN_MODE != FOC_RUN_MODE_SPEED)
#error "FOC_VELOCITY_PLL_COMPARE exige FOC_RUN_MODE == FOC_RUN_MODE_SPEED"
#endif
#if FOC_CONTROLLER_COMPARE && (FOC_VELOCITY_PLL_COMPARE || SPEED_PROFILE_LPF_COMPARE)
#error "FOC_CONTROLLER_COMPARE e' exclusiva das outras comparacoes por passada"
#endif
#if FOC_CONTROLLER_COMPARE && (SPEED_PROFILE_PASSES != 4)
#error "FOC_CONTROLLER_COMPARE exige SPEED_PROFILE_PASSES == 4"
#endif
#if FOC_CONTROLLER_COMPARE && (FOC_RUN_MODE != FOC_RUN_MODE_SPEED)
#error "FOC_CONTROLLER_COMPARE exige FOC_RUN_MODE == FOC_RUN_MODE_SPEED"
#endif
#define FOC_PASS_COMPARE (FOC_VELOCITY_PLL_COMPARE || SPEED_PROFILE_LPF_COMPARE || FOC_CONTROLLER_COMPARE)

#define FOC_RAD_TO_DEG (180.0f / 3.14159265358979323846f)
#define FOC_TWO_PI (2.0f * 3.14159265358979323846f)

#ifndef FOC_TRACE
#define FOC_TRACE 1
#endif

static uint32_t decimCounter;

static volatile uint32_t loopTick;

static Foc_RunDebug runDebug;

static volatile bool encoderFaultPending;

#if FOC_PASS_COMPARE

#define FOC_PASS_NONE 0xFFu
static uint8_t appliedPass = FOC_PASS_NONE;
#endif

#if FOC_CONTROLLER_COMPARE

static const uint8_t FOC_PROTOCOL_ORDER[4] = {
    SPEED_LOOP_CONTROLLER_PI, SPEED_LOOP_CONTROLLER_PID, SPEED_LOOP_CONTROLLER_FUZZY,
    SPEED_LOOP_CONTROLLER_FUZZY_S1};
#endif

#if FOC_RUN_MODE == FOC_RUN_MODE_VF

static void Foc_RunVfLoop(SensorData_Signals* sd)
{
    OpenloopVf_Command cmd = OpenloopVf_OnControlTick();

    float fromMeasurementAlpha, fromMeasurementBeta, commandedAlpha, commandedBeta, measuredD, measuredQ;

    Foc_Clarke(sd->ib, sd->ic, &fromMeasurementAlpha, &fromMeasurementBeta);
    runDebug.fromMeasurementAlpha = fromMeasurementAlpha;
    runDebug.fromMeasurementBeta = fromMeasurementBeta;

    Foc_Park(fromMeasurementAlpha, fromMeasurementBeta, cmd.thetaRad, &measuredD, &measuredQ);
    runDebug.measuredD = measuredD;
    runDebug.measuredQ = measuredQ;

    Foc_InvPark(0.0f, cmd.vqVolts, cmd.thetaRad, &commandedAlpha, &commandedBeta);
    runDebug.commandedAlpha = commandedAlpha;
    runDebug.commandedBeta = commandedBeta;

    Foc_PhaseVoltages volts = Foc_Svpwm(commandedAlpha, commandedBeta, sd->vbus);

    runDebug.thetaCmdRad = cmd.thetaRad;
    runDebug.voltA = volts.a;
    runDebug.voltB = volts.b;
    runDebug.voltC = volts.c;
    runDebug.dutyA = Pwm_SetPhaseVoltage(PWM_PHASE_A, volts.a, sd->vbus);
    runDebug.dutyB = Pwm_SetPhaseVoltage(PWM_PHASE_B, volts.b, sd->vbus);
    runDebug.dutyC = Pwm_SetPhaseVoltage(PWM_PHASE_C, volts.c, sd->vbus);
}

#endif

#if FOC_RUN_MODE == FOC_RUN_MODE_CURRENT || FOC_RUN_MODE == FOC_RUN_MODE_SPEED

static void Foc_RunCurrentLoop(SensorData_Signals* sd)
{
    float omegaMech = Encoder_GetRunVelocityRadPerSec();
    float omegaE = (float)MOTOR_CALIB_POLE_PAIRS * omegaMech;
    float thetaE = Foc_ElecAngle(Encoder_GetRunAngleRad(), MotorCalib_GetResults().encoderOffsetRad);

    float ialpha, ibeta, id, iq;
    Foc_Clarke(sd->ib, sd->ic, &ialpha, &ibeta);
    Foc_Park(ialpha, ibeta, thetaE, &id, &iq);

    Encoder_SetRunIq(iq);

    CurrentProfile_Command ref = {0.0f, 0.0f, 0.0f};
    CurrentLoop_Output loopOut = {0.0f, 0.0f, false};
    float omegaRef = 0.0f;
    bool outputOff = false;

    if (Encoder_GetRunStaleTicks() > FOC_ENCODER_STALE_MAX_TICKS)
    {

        encoderFaultPending = true;
        CurrentLoop_Reset();
#if FOC_RUN_MODE == FOC_RUN_MODE_SPEED
        SpeedLoop_Reset();
#endif
    }
    else
    {
#if FOC_RUN_MODE == FOC_RUN_MODE_SPEED

        uint32_t stepIndex = SpeedProfile_GetStepIndex();
        uint32_t ticksToNext = SpeedProfile_TicksToNextStep();
        omegaRef = SpeedProfile_OnControlTick();
#if FOC_VELOCITY_PLL_COMPARE
        {

            static const uint8_t passSource[5] = {
                ENCODER_VELOCITY_SOURCE_WINDOW, ENCODER_VELOCITY_SOURCE_WINDOW,
                ENCODER_VELOCITY_SOURCE_WINDOW, ENCODER_VELOCITY_SOURCE_PLL,
                ENCODER_VELOCITY_SOURCE_PLL_FF};
            static const uint8_t passPoles[5] = {0u, 1u, 2u, 2u, 2u};
            uint8_t pass = SpeedProfile_GetPass();

            if (pass != appliedPass)
            {
                Encoder_SetVelocitySource(passSource[pass]);
                Encoder_SetVelocityLpfPoles(passPoles[pass]);
                appliedPass = pass;
            }
        }
#endif
#if FOC_CONTROLLER_COMPARE

        if (SpeedProfile_GetPass() != appliedPass)
        {
            appliedPass = SpeedProfile_GetPass();
            SpeedLoop_SetController(FOC_PROTOCOL_ORDER[appliedPass]);
        }
#endif
#if SPEED_PROFILE_LPF_COMPARE

        if (SpeedProfile_GetPass() != appliedPass)
        {
            appliedPass = SpeedProfile_GetPass();
            Encoder_SetVelocityLpfPoles(appliedPass == 0u ? 1u : 2u);
        }
#endif

        outputOff = SpeedProfile_IsOutputOff();
        if (outputOff)
        {
            SpeedLoop_Reset();
            CurrentLoop_Reset();
        }
        else
        {
            ref.iqRef = SpeedLoop_Step(omegaRef, omegaMech);
        }
        SpeedCapture_OnTick(loopTick, stepIndex, ticksToNext, omegaRef, omegaMech,
                            Encoder_GetRunAngleRad(), ref.iqRef);
#else

        uint32_t ticksToNext = CurrentProfile_TicksToNextStep();
        ref = CurrentProfile_OnControlTick(Encoder_GetRunAngleRad(), omegaMech);
#endif
        CurrentLoop_Input in = {
            .idRef = ref.idRef,
            .iqRef = ref.iqRef,
            .id = id,
            .iq = iq,
            .omegaE = omegaE,
            .vbus = sd->vbus,
            .vLimit = ref.vLimit,
        };
        if (!outputOff)
        {
            CurrentLoop_Step(&in, &loopOut);
        }
#if FOC_RUN_MODE == FOC_RUN_MODE_CURRENT
        StepCapture_OnTick(loopTick, ticksToNext, &ref, id, iq, loopOut.vd, loopOut.vq);
#endif
    }

    float valpha, vbeta;
    Foc_InvPark(loopOut.vd, loopOut.vq, thetaE, &valpha, &vbeta);
    Foc_PhaseVoltages volts = Foc_Svpwm(valpha, vbeta, sd->vbus);

#if ENCODER_JITTER_TEST

    runDebug.thetaCmdRad = Encoder_GetJitterDiagUs();
#else
    runDebug.thetaCmdRad = 0.0f;
#endif
    runDebug.fromMeasurementAlpha = ialpha;
    runDebug.fromMeasurementBeta = ibeta;
    runDebug.measuredD = id;
    runDebug.measuredQ = iq;
    runDebug.commandedAlpha = valpha;
    runDebug.commandedBeta = vbeta;
    runDebug.idRef = ref.idRef;
    runDebug.iqRef = ref.iqRef;
    runDebug.vd = loopOut.vd;
    runDebug.vq = loopOut.vq;
    runDebug.omegaE = omegaE;
    runDebug.omegaRef = omegaRef;
    runDebug.saturated = loopOut.saturated;
    runDebug.voltA = volts.a;
    runDebug.voltB = volts.b;
    runDebug.voltC = volts.c;
    runDebug.dutyA = Pwm_SetPhaseVoltage(PWM_PHASE_A, volts.a, sd->vbus);
    runDebug.dutyB = Pwm_SetPhaseVoltage(PWM_PHASE_B, volts.b, sd->vbus);
    runDebug.dutyC = Pwm_SetPhaseVoltage(PWM_PHASE_C, volts.c, sd->vbus);
}
#endif

static void Foc_RunControlLoop(SensorData_Signals* sd)
{
#if FOC_RUN_MODE == FOC_RUN_MODE_VF
    Foc_RunVfLoop(sd);
#else
    Foc_RunCurrentLoop(sd);
#endif
}

float Foc_ElecAngle(float mechRad, float offsetRad)
{
    float theta = fmodf((float)MOTOR_CALIB_POLE_PAIRS * mechRad - offsetRad, FOC_TWO_PI);
    if (theta < 0.0f)
    {
        theta += FOC_TWO_PI;
    }
    return theta;
}

bool Foc_ConsumeEncoderFault(void)
{
    bool pending = encoderFaultPending;
    encoderFaultPending = false;
    return pending;
}

void Foc_Init(void)
{
    decimCounter = 0u;
    loopTick = 0u;
    encoderFaultPending = false;
#if FOC_PASS_COMPARE
    appliedPass = FOC_PASS_NONE;
#endif
}

Foc_RunDebug Foc_GetRunDebug(void)
{
    return runDebug;
}

void Foc_OnJeoc(void)
{
    ++decimCounter;
    if (decimCounter < FOC_DECIMATION)
    {
        return;
    }
    decimCounter = 0u;
    loopTick++;

    SensorData_Signals sd;
    SensorData_Sample(&sd);

    Brake_OnControlTick(sd.vbus);

    switch (StateMachine_GetState())
    {
    case STATE_CALIBRATION:
        MotorCalib_OnControlTick(sd.ib, sd.ic, sd.vbus);
        break;
    case STATE_RUN:
#if FOC_TRACE
        SYSVIEW_MARK_START(SYSVIEW_MARKER_FOC);
#endif
        Encoder_OnControlTick();
        Foc_RunControlLoop(&sd);
#if FOC_TRACE
        SYSVIEW_MARK_STOP(SYSVIEW_MARKER_FOC);
#endif
        break;
    default:
#if FOC_PASS_COMPARE
        appliedPass = FOC_PASS_NONE;
#endif
        break;
    }
}

void Foc_Clarke(float ib, float ic, float* ialpha, float* ibeta)
{
    arm_clarke_f32(-ic - ib, ib, ialpha, ibeta);
}

void Foc_Park(float ialpha, float ibeta, float thetaRad, float* id, float* iq)
{
    float sinVal, cosVal;
    arm_sin_cos_f32(thetaRad * FOC_RAD_TO_DEG, &sinVal, &cosVal);
    arm_park_f32(ialpha, ibeta, id, iq, sinVal, cosVal);
}

void Foc_InvPark(float vd, float vq, float thetaRad, float* valpha, float* vbeta)
{
    float sinVal, cosVal;
    arm_sin_cos_f32(thetaRad * FOC_RAD_TO_DEG, &sinVal, &cosVal);
    arm_inv_park_f32(vd, vq, valpha, vbeta, sinVal, cosVal);
}

Foc_PhaseVoltages Foc_Svpwm(float valpha, float vbeta, float vbus)
{

    float a0 = valpha;
    float b0 = -0.5f * valpha + 0.8660254038f * vbeta;
    float c0 = -0.5f * valpha - 0.8660254038f * vbeta;

    float vmax = a0;
    if (b0 > vmax) { vmax = b0; }
    if (c0 > vmax) { vmax = c0; }
    float vmin = a0;
    if (b0 < vmin) { vmin = b0; }
    if (c0 < vmin) { vmin = c0; }
    float offset = -(vmax + vmin) / 2.0f;

    const float center = 0.5f * (PWM_DUTY_MIN + PWM_DUTY_MAX) * vbus;
    Foc_PhaseVoltages out;
    out.a = a0 + offset + center;
    out.b = b0 + offset + center;
    out.c = c0 + offset + center;
    return out;
}

uint32_t Foc_GetTick(void)
{
    return loopTick;
}
