

#ifndef MOTOR_CALIB_H
#define MOTOR_CALIB_H

#include <stdbool.h>
#include <stdint.h>

#ifndef MOTOR_CALIB_DT_S
#define MOTOR_CALIB_DT_S (1.0f / 8000.0f)
#endif

#ifndef MOTOR_CALIB_TARGET_CURRENT_A
#define MOTOR_CALIB_TARGET_CURRENT_A 5.0f
#endif

#ifndef MOTOR_CALIB_RS_AXIS
#define MOTOR_CALIB_RS_AXIS 0
#endif
#if (MOTOR_CALIB_RS_AXIS < 0) || (MOTOR_CALIB_RS_AXIS > 2)
#error "MOTOR_CALIB_RS_AXIS deve ser 0 (A), 1 (B) ou 2 (C)"
#endif

#ifndef MOTOR_CALIB_RS_KI
#define MOTOR_CALIB_RS_KI 1.0f
#endif

#ifndef MOTOR_CALIB_RS_MAX_VOLTAGE_V
#define MOTOR_CALIB_RS_MAX_VOLTAGE_V 5.0f
#endif

#ifndef MOTOR_CALIB_RS_DURATION_TICKS
#define MOTOR_CALIB_RS_DURATION_TICKS 24000u
#endif

#ifndef MOTOR_CALIB_L_TEST_VOLTAGE_V
#define MOTOR_CALIB_L_TEST_VOLTAGE_V 18.0f
#endif

#ifndef MOTOR_CALIB_L_DURATION_TICKS
#define MOTOR_CALIB_L_DURATION_TICKS 12000u
#endif

#ifndef MOTOR_CALIB_LDQ_TEST
#define MOTOR_CALIB_LDQ_TEST 0
#endif

#ifndef MOTOR_CALIB_LDQ_AXIS_TICKS
#define MOTOR_CALIB_LDQ_AXIS_TICKS MOTOR_CALIB_L_DURATION_TICKS
#endif

#ifndef MOTOR_CALIB_LDQ_SETTLE_TICKS
#define MOTOR_CALIB_LDQ_SETTLE_TICKS 8u
#endif

#ifndef MOTOR_CALIB_LDQ_ENCODER_WAIT_TICKS
#define MOTOR_CALIB_LDQ_ENCODER_WAIT_TICKS 8000u
#endif

#ifndef MOTOR_CALIB_LDQ_SWEEP
#define MOTOR_CALIB_LDQ_SWEEP 0
#endif

#ifndef MOTOR_CALIB_LDQ_SWEEP_SETTLE_TICKS
#define MOTOR_CALIB_LDQ_SWEEP_SETTLE_TICKS 2000u
#endif
#ifndef MOTOR_CALIB_LDQ_SWEEP_MEASURE_TICKS
#define MOTOR_CALIB_LDQ_SWEEP_MEASURE_TICKS 4000u
#endif

#ifndef MOTOR_CALIB_LDQ_SWEEP_KI
#define MOTOR_CALIB_LDQ_SWEEP_KI 20.0f
#endif

#ifndef MOTOR_CALIB_LDQ_MAX_DISPLACEMENT_RAD
#define MOTOR_CALIB_LDQ_MAX_DISPLACEMENT_RAD 0.05f
#endif

#define MOTOR_CALIB_LDQ_SWEEP_MAX_POINTS 16u

#ifndef MOTOR_CALIB_POLE_PAIRS
#define MOTOR_CALIB_POLE_PAIRS 15
#endif

#ifndef MOTOR_CALIB_ENCODER_OFFSET_FIXED
#define MOTOR_CALIB_ENCODER_OFFSET_FIXED 1
#endif
#if MOTOR_CALIB_LDQ_TEST && !MOTOR_CALIB_ENCODER_OFFSET_FIXED
#error "MOTOR_CALIB_LDQ_TEST precisa de MOTOR_CALIB_ENCODER_OFFSET_FIXED=1 (o ensaio usa o offset antes da varredura)"
#endif

#ifndef MOTOR_CALIB_ENCODER_LOCK_TICKS
#define MOTOR_CALIB_ENCODER_LOCK_TICKS 8000u
#endif

#ifndef MOTOR_CALIB_ENCODER_SCAN_RANGE_RAD
#define MOTOR_CALIB_ENCODER_SCAN_RANGE_RAD (2.0f * 3.14159265f)
#endif

#ifndef MOTOR_CALIB_ENCODER_SCAN_DURATION_TICKS
#define MOTOR_CALIB_ENCODER_SCAN_DURATION_TICKS 32000u
#endif

#ifndef MOTOR_CALIB_L_MIN_PLAUSIBLE_H
#define MOTOR_CALIB_L_MIN_PLAUSIBLE_H 1e-6f
#endif
#ifndef MOTOR_CALIB_L_MAX_PLAUSIBLE_H
#define MOTOR_CALIB_L_MAX_PLAUSIBLE_H 1e-2f
#endif

#ifndef MOTOR_CALIB_SATURATION_EPS
#define MOTOR_CALIB_SATURATION_EPS 0.001f
#endif

typedef struct
{
    float rsOhm;
    float lHenry;
    float encoderOffsetRad;

    float ldHenry;
    float lqHenry;
    float ldqThetaElecRad;
} MotorCalib_Results;

typedef struct
{
    float voltA, voltB, voltC;
    float dutyA, dutyB, dutyC;
} MotorCalib_AppliedOutputs;

void MotorCalib_Init(void);

void MotorCalib_Start(void);

void MotorCalib_OnControlTick(float ib, float ic, float vbus);

void MotorCalib_SetEncoderAngle(float angle_rad, bool valid);

bool MotorCalib_IsDone(void);

bool MotorCalib_HasError(void);

MotorCalib_Results MotorCalib_GetResults(void);

typedef struct
{
    uint8_t axis;
    float biasA;
    float iMeanA;
    float henry;
} MotorCalib_LdqPoint;

uint32_t MotorCalib_GetLdqSweepCount(void);
bool MotorCalib_GetLdqSweepPoint(uint32_t index, MotorCalib_LdqPoint* out);
MotorCalib_AppliedOutputs MotorCalib_GetAppliedOutputs(void);

#endif
