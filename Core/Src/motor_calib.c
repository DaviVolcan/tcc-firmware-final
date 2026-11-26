#include "motor_calib.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include "SEGGER_RTT.h"
#include "encoder_angle_coeffs.h"
#include "pwm.h"

typedef enum
{
    CALIB_RS = 0,
    CALIB_L,
    CALIB_LDQ,
    CALIB_LDQ_SWEEP,
    CALIB_ENCODER_OFFSET,
    CALIB_DONE,
} MotorCalib_SubState;

static MotorCalib_SubState subState;
static uint32_t tickCount;
static bool hasError;

static float testVoltage;

static bool lTestAttached;
static float lTestLastIalpha;
static float lTestDeltaISum;

static bool ldqThetaLatched;
static uint32_t ldqWaitTicks;
static float ldqThetaElec;
static uint32_t ldqAxis;
static uint32_t ldqAxisTick;
static float ldqVoltage;
static float ldqLastI;
static float ldqDeltaISum;
static uint32_t ldqSamples;

typedef struct
{
    uint8_t axis;
    float biasA;
} LdqSweepTarget;

static const LdqSweepTarget ldqSweepTargets[] = {
    {0u, 1.5f}, {0u, 3.0f}, {0u, 5.0f}, {0u, 8.0f},
    {0u, -1.5f}, {0u, -3.0f}, {0u, -5.0f}, {0u, -8.0f},
    {1u, 1.5f}, {1u, 3.0f}, {1u, 5.0f}, {1u, 8.0f},
};
#define LDQ_SWEEP_TARGET_COUNT (sizeof(ldqSweepTargets) / sizeof(ldqSweepTargets[0]))
_Static_assert(LDQ_SWEEP_TARGET_COUNT <= MOTOR_CALIB_LDQ_SWEEP_MAX_POINTS,
               "aumentar MOTOR_CALIB_LDQ_SWEEP_MAX_POINTS");

static uint32_t sweepIdx;
static uint32_t sweepTick;
static uint32_t sweepRippleTicks;
static float sweepRipple;
static float sweepVint;
static float sweepThetaElec;
static float sweepMechRef;
static float sweepLastI;
static float sweepDeltaISum;
static float sweepISum;
static uint32_t sweepSamples;
static MotorCalib_LdqPoint sweepPoints[MOTOR_CALIB_LDQ_SWEEP_MAX_POINTS];
static uint32_t sweepPointCount;

static float encoderLockVoltage;
static float encoderScanPhase;
static float encoderScanDirection;
static float encoderSinSum;
static float encoderCosSum;
static uint32_t encoderScanSampleCount;

static float latestEncoderAngleRad;
static bool latestEncoderAngleValid;

static MotorCalib_Results results;
static MotorCalib_AppliedOutputs appliedOutputs;

static void ZeroAppliedOutputs(void)
{
    appliedOutputs.voltA = 0.0f;
    appliedOutputs.voltB = 0.0f;
    appliedOutputs.voltC = 0.0f;
    appliedOutputs.dutyA = 0.0f;
    appliedOutputs.dutyB = 0.0f;
    appliedOutputs.dutyC = 0.0f;
}

static void CheckSaturation(float voltA, float voltB, float voltC, float vbus)
{
    float wantDutyA = Pwm_VoltageToDuty(voltA, vbus);
    float wantDutyB = Pwm_VoltageToDuty(voltB, vbus);
    float wantDutyC = Pwm_VoltageToDuty(voltC, vbus);

    if (fabsf(wantDutyA - appliedOutputs.dutyA) > MOTOR_CALIB_SATURATION_EPS ||
        fabsf(wantDutyB - appliedOutputs.dutyB) > MOTOR_CALIB_SATURATION_EPS ||
        fabsf(wantDutyC - appliedOutputs.dutyC) > MOTOR_CALIB_SATURATION_EPS)
    {
        hasError = true;
    }
}

static void ApplyAlphaVoltage(float voltage, float vbus)
{
    float offset = fabsf(voltage);
    appliedOutputs.voltA = offset + voltage;
    appliedOutputs.voltB = offset - voltage * 0.5f;
    appliedOutputs.voltC = offset - voltage * 0.5f;
    appliedOutputs.dutyA = Pwm_SetPhaseVoltage(PWM_PHASE_A, appliedOutputs.voltA, vbus);
    appliedOutputs.dutyB = Pwm_SetPhaseVoltage(PWM_PHASE_B, appliedOutputs.voltB, vbus);
    appliedOutputs.dutyC = Pwm_SetPhaseVoltage(PWM_PHASE_C, appliedOutputs.voltC, vbus);
    CheckSaturation(appliedOutputs.voltA, appliedOutputs.voltB, appliedOutputs.voltC, vbus);
}

static void StopOutputs(float vbus)
{
    ApplyAlphaVoltage(0.0f, vbus);
    ZeroAppliedOutputs();
}

static void ApplyRotatingVoltage(float amplitude, float phaseRad, float vbus)
{
    float valpha = amplitude * cosf(phaseRad);
    float vbeta = amplitude * sinf(phaseRad);
    appliedOutputs.voltA = amplitude + valpha;
    appliedOutputs.voltB = amplitude + (-0.5f * valpha + 0.8660254f * vbeta);
    appliedOutputs.voltC = amplitude + (-0.5f * valpha - 0.8660254f * vbeta);
    appliedOutputs.dutyA = Pwm_SetPhaseVoltage(PWM_PHASE_A, appliedOutputs.voltA, vbus);
    appliedOutputs.dutyB = Pwm_SetPhaseVoltage(PWM_PHASE_B, appliedOutputs.voltB, vbus);
    appliedOutputs.dutyC = Pwm_SetPhaseVoltage(PWM_PHASE_C, appliedOutputs.voltC, vbus);
    CheckSaturation(appliedOutputs.voltA, appliedOutputs.voltB, appliedOutputs.voltC, vbus);
}

static float RsAxisCurrent(float ib, float ic)
{
#if MOTOR_CALIB_RS_AXIS == 1
    (void)ic;
    return ib;
#elif MOTOR_CALIB_RS_AXIS == 2
    (void)ib;
    return ic;
#else
    return -(ib + ic);
#endif
}

static void ApplyRsAxisVoltage(float voltage, float vbus)
{
#if MOTOR_CALIB_RS_AXIS == 0
    ApplyAlphaVoltage(voltage, vbus);
#else
    float phaseRad = (float)MOTOR_CALIB_RS_AXIS * 2.0943951f;
    if (voltage < 0.0f)
    {
        phaseRad += 3.14159265f;
    }
    ApplyRotatingVoltage(fabsf(voltage), phaseRad, vbus);
#endif
}

static void TickCalibRs(float ib, float ic, float vbus)
{
    float iaxis = RsAxisCurrent(ib, ic);
    float error = MOTOR_CALIB_TARGET_CURRENT_A - iaxis;
    testVoltage += MOTOR_CALIB_RS_KI * MOTOR_CALIB_DT_S * error;

    if (fabsf(testVoltage) > MOTOR_CALIB_RS_MAX_VOLTAGE_V)
    {
        hasError = true;
        subState = CALIB_DONE;

        ApplyRsAxisVoltage(0.0f, vbus);
        return;
    }

    ApplyRsAxisVoltage(testVoltage, vbus);

    if (++tickCount >= MOTOR_CALIB_RS_DURATION_TICKS)
    {
        results.rsOhm = testVoltage / MOTOR_CALIB_TARGET_CURRENT_A;

        char line[64];
        int len = snprintf(line, sizeof(line), "motor_calib: Rs = %.4f ohm\n", (double)results.rsOhm);
        if (len > 0)
        {
            SEGGER_RTT_WriteString(0, line);
        }

        subState = CALIB_L;
        tickCount = 0u;
    }
}

static void FinishInductanceTests(float vbus)
{
#if MOTOR_CALIB_ENCODER_OFFSET_FIXED
    results.encoderOffsetRad = ENCODER_ANGLE_ELEC_OFFSET_RAD;
    subState = CALIB_DONE;
    StopOutputs(vbus);
    SEGGER_RTT_WriteString(0, "motor_calib: offset encoder fixo (encoder_angle_coeffs.h)\n");
#else
    (void)vbus;
    subState = CALIB_ENCODER_OFFSET;
#endif
}

static void TickCalibL(float ib, float ic, float vbus)
{
    float ialpha = -(ib + ic);

    if (lTestAttached)
    {
        float sign = (testVoltage >= 0.0f) ? 1.0f : -1.0f;
        lTestDeltaISum += -sign * (ialpha - lTestLastIalpha);
    }
    else
    {
        testVoltage = MOTOR_CALIB_L_TEST_VOLTAGE_V;
        lTestAttached = true;
    }
    lTestLastIalpha = ialpha;

    testVoltage = -testVoltage;
    ApplyAlphaVoltage(testVoltage, vbus);

    if (++tickCount >= MOTOR_CALIB_L_DURATION_TICKS)
    {
        float totalDt = (float)tickCount * MOTOR_CALIB_DT_S;
        results.lHenry = fabsf(testVoltage) / (fabsf(lTestDeltaISum) / totalDt);

        char line[80];
        int len = snprintf(line, sizeof(line), "motor_calib: L = %.6f H\n", (double)results.lHenry);
        if (len > 0)
        {
            SEGGER_RTT_WriteString(0, line);
        }

        if (!isfinite(results.lHenry) ||
            results.lHenry < MOTOR_CALIB_L_MIN_PLAUSIBLE_H ||
            results.lHenry > MOTOR_CALIB_L_MAX_PLAUSIBLE_H)
        {
            hasError = true;
            subState = CALIB_DONE;
            StopOutputs(vbus);
        }
        else
        {
#if MOTOR_CALIB_LDQ_TEST
            subState = CALIB_LDQ;
#else
            FinishInductanceTests(vbus);
#endif
        }
        tickCount = 0u;
    }
}

#define MOTOR_CALIB_TWO_PI (2.0f * 3.14159265f)

static float ElecAngleFromMech(float mechRad)
{
    float theta = fmodf((float)MOTOR_CALIB_POLE_PAIRS * mechRad - results.encoderOffsetRad, MOTOR_CALIB_TWO_PI);
    if (theta < 0.0f)
    {
        theta += MOTOR_CALIB_TWO_PI;
    }
    return theta;
}

static float AxisCurrent(float ib, float ic, float phiRad)
{
    float ialpha = -(ib + ic);
    float ibeta = (ib - ic) * 0.57735027f;
    return ialpha * cosf(phiRad) + ibeta * sinf(phiRad);
}

static void ApplyAxisVoltage(float voltage, float phiRad, float vbus)
{
    if (voltage < 0.0f)
    {
        phiRad += 3.14159265f;
    }
    ApplyRotatingVoltage(fabsf(voltage), phiRad, vbus);
}

static void StartLdqAxis(uint32_t axis)
{
    ldqAxis = axis;
    ldqAxisTick = 0u;
    ldqVoltage = 0.0f;
    ldqLastI = 0.0f;
    ldqDeltaISum = 0.0f;
    ldqSamples = 0u;
}

static void TickCalibLdq(float ib, float ic, float vbus)
{
    if (!ldqThetaLatched)
    {
        if (latestEncoderAngleValid)
        {
            ldqThetaElec = ElecAngleFromMech(latestEncoderAngleRad);
            results.ldqThetaElecRad = ldqThetaElec;
            ldqThetaLatched = true;
            StartLdqAxis(0u);
        }
        else
        {
            if (++ldqWaitTicks >= MOTOR_CALIB_LDQ_ENCODER_WAIT_TICKS)
            {
                hasError = true;
                subState = CALIB_DONE;
                StopOutputs(vbus);
                SEGGER_RTT_WriteString(0, "motor_calib: Ld/Lq FALHOU (encoder sem leitura)\n");
                return;
            }
            ApplyAlphaVoltage(0.0f, vbus);
            return;
        }
    }

    float phi = ldqThetaElec + ((ldqAxis == 0u) ? 0.0f : 1.5707963f);
    float i = AxisCurrent(ib, ic, phi);
    const float V = MOTOR_CALIB_L_TEST_VOLTAGE_V;

    if (ldqAxisTick > MOTOR_CALIB_LDQ_SETTLE_TICKS)
    {
        float sign = (ldqVoltage >= 0.0f) ? 1.0f : -1.0f;
        ldqDeltaISum += sign * (i - ldqLastI);
        ++ldqSamples;
    }
    ldqLastI = i;

    if (ldqAxisTick == 0u)
    {
        ldqVoltage = 0.5f * V;
    }
    else if (ldqAxisTick == 1u)
    {
        ldqVoltage = -V;
    }
    else
    {
        ldqVoltage = -ldqVoltage;
    }
    ApplyAxisVoltage(ldqVoltage, phi, vbus);

    if (++ldqAxisTick < MOTOR_CALIB_LDQ_AXIS_TICKS)
    {
        return;
    }

    float axisL = V / (fabsf(ldqDeltaISum) / ((float)ldqSamples * MOTOR_CALIB_DT_S));
    if (!isfinite(axisL) || axisL < MOTOR_CALIB_L_MIN_PLAUSIBLE_H || axisL > MOTOR_CALIB_L_MAX_PLAUSIBLE_H)
    {
        hasError = true;
        subState = CALIB_DONE;
        StopOutputs(vbus);
        SEGGER_RTT_WriteString(0, (ldqAxis == 0u) ? "motor_calib: Ld FALHOU (fora da faixa)\n"
                                                  : "motor_calib: Lq FALHOU (fora da faixa)\n");
        return;
    }

    if (ldqAxis == 0u)
    {
        results.ldHenry = axisL;
        StartLdqAxis(1u);
        return;
    }

    results.lqHenry = axisL;
    char line[96];
    int len = snprintf(line, sizeof(line), "motor_calib: Ld = %.6f H, Lq = %.6f H (theta_e = %.3f rad)\n",
                       (double)results.ldHenry, (double)results.lqHenry, (double)ldqThetaElec);
    if (len > 0)
    {
        SEGGER_RTT_WriteString(0, line);
    }
#if MOTOR_CALIB_LDQ_SWEEP
    sweepIdx = 0u;
    sweepTick = 0u;
    sweepRippleTicks = 0u;
    sweepVint = 0.0f;
    sweepThetaElec = ldqThetaElec;
    sweepMechRef = latestEncoderAngleRad;
    sweepPointCount = 0u;
    subState = CALIB_LDQ_SWEEP;
#else
    FinishInductanceTests(vbus);
#endif
}

static void SweepAbort(float vbus, const char* msg)
{
    hasError = true;
    subState = CALIB_DONE;
    StopOutputs(vbus);
    SEGGER_RTT_WriteString(0, msg);
}

static void TickCalibLdqSweep(float ib, float ic, float vbus)
{
    const LdqSweepTarget* target = &ldqSweepTargets[sweepIdx];
    const float V = MOTOR_CALIB_L_TEST_VOLTAGE_V;

    if (latestEncoderAngleValid)
    {
        float moved = latestEncoderAngleRad - sweepMechRef;
        while (moved > 3.14159265f)  { moved -= MOTOR_CALIB_TWO_PI; }
        while (moved < -3.14159265f) { moved += MOTOR_CALIB_TWO_PI; }
        if (fabsf(moved) > MOTOR_CALIB_LDQ_MAX_DISPLACEMENT_RAD)
        {
            SweepAbort(vbus, "motor_calib: varredura Ld/Lq FALHOU (rotor girou - travar para os pontos de q)\n");
            return;
        }
        sweepThetaElec = ElecAngleFromMech(latestEncoderAngleRad);
    }

    float phi = sweepThetaElec + ((target->axis == 0u) ? 0.0f : 1.5707963f);
    float i = AxisCurrent(ib, ic, phi);

    if (sweepTick > MOTOR_CALIB_LDQ_SWEEP_SETTLE_TICKS)
    {
        float sign = (sweepRipple >= 0.0f) ? 1.0f : -1.0f;
        sweepDeltaISum += sign * (i - sweepLastI);
        sweepISum += i;
        ++sweepSamples;
    }
    sweepLastI = i;

    sweepVint += MOTOR_CALIB_LDQ_SWEEP_KI * MOTOR_CALIB_DT_S * (target->biasA - i);
    if (fabsf(sweepVint) > MOTOR_CALIB_RS_MAX_VOLTAGE_V)
    {
        SweepAbort(vbus, "motor_calib: varredura Ld/Lq FALHOU (corrente media nao assentou)\n");
        return;
    }

    if (sweepRippleTicks == 0u)
    {
        sweepRipple = 0.5f * V;
    }
    else if (sweepRippleTicks == 1u)
    {
        sweepRipple = -V;
    }
    else
    {
        sweepRipple = -sweepRipple;
    }
    ++sweepRippleTicks;

    float vdc = results.rsOhm * target->biasA + sweepVint;
    ApplyAxisVoltage(vdc + sweepRipple, phi, vbus);
    if (hasError)
    {

        SweepAbort(vbus, "motor_calib: varredura Ld/Lq FALHOU (tensao saturou)\n");
        return;
    }

    if (++sweepTick < MOTOR_CALIB_LDQ_SWEEP_SETTLE_TICKS + MOTOR_CALIB_LDQ_SWEEP_MEASURE_TICKS)
    {
        return;
    }

    float pointL = V / (fabsf(sweepDeltaISum) / ((float)sweepSamples * MOTOR_CALIB_DT_S));
    float iMean = sweepISum / (float)sweepSamples;
    if (!isfinite(pointL) || pointL < MOTOR_CALIB_L_MIN_PLAUSIBLE_H || pointL > MOTOR_CALIB_L_MAX_PLAUSIBLE_H)
    {
        SweepAbort(vbus, "motor_calib: varredura Ld/Lq FALHOU (L fora da faixa)\n");
        return;
    }
    if (sweepPointCount < MOTOR_CALIB_LDQ_SWEEP_MAX_POINTS)
    {
        sweepPoints[sweepPointCount].axis = target->axis;
        sweepPoints[sweepPointCount].biasA = target->biasA;
        sweepPoints[sweepPointCount].iMeanA = iMean;
        sweepPoints[sweepPointCount].henry = pointL;
        ++sweepPointCount;
    }

    char line[80];
    int len = snprintf(line, sizeof(line), "motor_calib: L%c @ %+.2f A = %.6f H\n",
                       (target->axis == 0u) ? 'd' : 'q', (double)iMean, (double)pointL);
    if (len > 0)
    {
        SEGGER_RTT_WriteString(0, line);
    }

    ++sweepIdx;
    if (sweepIdx >= LDQ_SWEEP_TARGET_COUNT)
    {
        FinishInductanceTests(vbus);
        return;
    }
    if (ldqSweepTargets[sweepIdx].axis != target->axis)
    {

        sweepRippleTicks = 0u;
        sweepVint = 0.0f;
    }
    sweepTick = 0u;
    sweepDeltaISum = 0.0f;
    sweepISum = 0.0f;
    sweepSamples = 0u;
}

static void TickCalibEncoderOffset(float vbus)
{
    if (tickCount == 0u)
    {
        encoderLockVoltage = results.rsOhm * MOTOR_CALIB_TARGET_CURRENT_A;
        encoderScanPhase = 0.0f;
        encoderScanDirection = 1.0f;
        encoderSinSum = 0.0f;
        encoderCosSum = 0.0f;
        encoderScanSampleCount = 0u;
    }

    if (tickCount < MOTOR_CALIB_ENCODER_LOCK_TICKS)
    {
        ApplyRotatingVoltage(encoderLockVoltage, encoderScanPhase, vbus);
    }
    else
    {
        uint32_t scanTick = tickCount - MOTOR_CALIB_ENCODER_LOCK_TICKS;
        uint32_t halfScanTicks = MOTOR_CALIB_ENCODER_SCAN_DURATION_TICKS / 2u;

        if (scanTick == halfScanTicks)
        {
            encoderScanDirection = -1.0f;
        }

        encoderScanPhase += encoderScanDirection *
            (MOTOR_CALIB_ENCODER_SCAN_RANGE_RAD / (float)halfScanTicks);
        ApplyRotatingVoltage(encoderLockVoltage, encoderScanPhase, vbus);

        if (latestEncoderAngleValid)
        {
            float elecAngle = fmodf((float)MOTOR_CALIB_POLE_PAIRS * latestEncoderAngleRad, MOTOR_CALIB_TWO_PI);

            float residual = elecAngle - fmodf(encoderScanPhase, MOTOR_CALIB_TWO_PI);
            encoderSinSum += sinf(residual);
            encoderCosSum += cosf(residual);
            ++encoderScanSampleCount;
        }
    }

    if (++tickCount >= MOTOR_CALIB_ENCODER_LOCK_TICKS + MOTOR_CALIB_ENCODER_SCAN_DURATION_TICKS)
    {
        if (encoderScanSampleCount == 0u)
        {
            hasError = true;
            SEGGER_RTT_WriteString(0, "motor_calib: offset encoder FALHOU (n=0)\n");
        }
        else
        {
            results.encoderOffsetRad = atan2f(encoderSinSum, encoderCosSum);
            if (results.encoderOffsetRad < 0.0f)
            {
                results.encoderOffsetRad += MOTOR_CALIB_TWO_PI;
            }

            char line[80];
            int len = snprintf(line, sizeof(line), "motor_calib: offset encoder = %.4f rad (n=%u)\n",
                                (double)results.encoderOffsetRad, (unsigned)encoderScanSampleCount);
            if (len > 0)
            {
                SEGGER_RTT_WriteString(0, line);
            }
        }
        subState = CALIB_DONE;
        tickCount = 0u;
        StopOutputs(vbus);
    }
}

void MotorCalib_Init(void)
{
    subState = CALIB_DONE;
    tickCount = 0u;
    hasError = false;
    testVoltage = 0.0f;
    lTestAttached = false;
    lTestLastIalpha = 0.0f;
    lTestDeltaISum = 0.0f;

    sweepIdx = 0u;
    sweepTick = 0u;
    sweepRippleTicks = 0u;
    sweepRipple = 0.0f;
    sweepVint = 0.0f;
    sweepThetaElec = 0.0f;
    sweepMechRef = 0.0f;
    sweepLastI = 0.0f;
    sweepDeltaISum = 0.0f;
    sweepISum = 0.0f;
    sweepSamples = 0u;
    sweepPointCount = 0u;

    ldqThetaLatched = false;
    ldqWaitTicks = 0u;
    ldqThetaElec = 0.0f;
    StartLdqAxis(0u);

    encoderLockVoltage = 0.0f;
    encoderScanPhase = 0.0f;
    encoderScanDirection = 1.0f;
    encoderSinSum = 0.0f;
    encoderCosSum = 0.0f;
    encoderScanSampleCount = 0u;

    latestEncoderAngleRad = 0.0f;
    latestEncoderAngleValid = false;

    results.rsOhm = 0.0f;
    results.lHenry = 0.0f;
    results.ldHenry = 0.0f;
    results.lqHenry = 0.0f;
    results.ldqThetaElecRad = 0.0f;

#if MOTOR_CALIB_ENCODER_OFFSET_FIXED
    results.encoderOffsetRad = ENCODER_ANGLE_ELEC_OFFSET_RAD;
#else
    results.encoderOffsetRad = 0.0f;
#endif

    ZeroAppliedOutputs();
}

void MotorCalib_Start(void)
{
    MotorCalib_Init();
    subState = CALIB_RS;
}

void MotorCalib_OnControlTick(float ib, float ic, float vbus)
{
    switch (subState)
    {
        case CALIB_RS:
            TickCalibRs(ib, ic, vbus);
            break;
        case CALIB_L:
            TickCalibL(ib, ic, vbus);
            break;
        case CALIB_LDQ:
            TickCalibLdq(ib, ic, vbus);
            break;
        case CALIB_LDQ_SWEEP:
            TickCalibLdqSweep(ib, ic, vbus);
            break;
        case CALIB_ENCODER_OFFSET:
            TickCalibEncoderOffset(vbus);
            break;
        case CALIB_DONE:
        default:
            break;
    }
}

void MotorCalib_SetEncoderAngle(float angle_rad, bool valid)
{
    latestEncoderAngleRad = angle_rad;
    latestEncoderAngleValid = valid;
}

bool MotorCalib_IsDone(void)
{
    return subState == CALIB_DONE;
}

bool MotorCalib_HasError(void)
{
    return hasError;
}

MotorCalib_Results MotorCalib_GetResults(void)
{
    return results;
}

MotorCalib_AppliedOutputs MotorCalib_GetAppliedOutputs(void)
{
    return appliedOutputs;
}

uint32_t MotorCalib_GetLdqSweepCount(void)
{
    return sweepPointCount;
}

bool MotorCalib_GetLdqSweepPoint(uint32_t index, MotorCalib_LdqPoint* out)
{
    if (index >= sweepPointCount || out == 0)
    {
        return false;
    }
    *out = sweepPoints[index];
    return true;
}
