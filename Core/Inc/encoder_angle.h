

#ifndef ENCODER_ANGLE_H
#define ENCODER_ANGLE_H

#include <stdbool.h>
#include <stdint.h>

#ifndef ENCODER_ANGLE_INVERT_DIRECTION

#define ENCODER_ANGLE_INVERT_DIRECTION 1
#endif

#ifndef ENCODER_ANGLE_COMP_ENABLE
#define ENCODER_ANGLE_COMP_ENABLE 1
#endif

#include "encoder_angle_coeffs.h"

float EncoderAngle_Compensate(float mechAngleRad);

bool EncoderAngle_DecodeFrame(uint16_t rawFrame, float* angle_rad, bool* ef);

float EncoderAngle_AverageRaw(const uint16_t* raws, uint8_t n);

float EncoderAngle_RawToAngle(float rawCounts);

#define ENCODER_ANGLE_BURST_MAX 8

uint8_t EncoderAngle_BurstToAngle(const uint16_t* frames, uint8_t n, float* angle_rad,
                                  bool* lastEf);

bool EncoderAngle_DecodeRegister(uint16_t rawFrame, uint16_t* data, bool* ef);

typedef struct
{
    uint8_t agc;
    bool magLow;
    bool magHigh;
    bool cordicOverflow;
    bool offsetLoopReady;
} EncoderAngle_Diag;

EncoderAngle_Diag EncoderAngle_ParseDiag(uint16_t diaagcData);

bool EncoderAngle_DiagSignalOk(const EncoderAngle_Diag* diag);

#ifndef ENCODER_ANGLE_RUN_VELOCITY_LPF_POLES
#define ENCODER_ANGLE_RUN_VELOCITY_LPF_POLES 2
#endif
#ifndef ENCODER_ANGLE_RUN_VELOCITY_LPF_ALPHA
#define ENCODER_ANGLE_RUN_VELOCITY_LPF_ALPHA 0.0985f
#endif
#if (ENCODER_ANGLE_RUN_VELOCITY_LPF_POLES != 1) && (ENCODER_ANGLE_RUN_VELOCITY_LPF_POLES != 2)
#error "ENCODER_ANGLE_RUN_VELOCITY_LPF_POLES deve ser 1 ou 2"
#endif

#ifndef ENCODER_ANGLE_RUN_VELOCITY_WINDOW
#define ENCODER_ANGLE_RUN_VELOCITY_WINDOW 8
#endif
#if (ENCODER_ANGLE_RUN_VELOCITY_WINDOW < 1) || (ENCODER_ANGLE_RUN_VELOCITY_WINDOW > 64)
#error "ENCODER_ANGLE_RUN_VELOCITY_WINDOW deve estar entre 1 e 64"
#endif

typedef struct
{
    float lastAngleRad;

    float angleHistRad[ENCODER_ANGLE_RUN_VELOCITY_WINDOW];

    float dtHistSec[ENCODER_ANGLE_RUN_VELOCITY_WINDOW];
    uint8_t histHead;
    uint8_t histCount;
    float velocityStage1RadPerSec;
    float velocityRadPerSec;

    uint8_t lpfPoles;
    bool hasLastAngle;
} EncoderAngle_RunState;

void EncoderAngle_RunStateInit(EncoderAngle_RunState* state);

void EncoderAngle_RunStateUpdate(EncoderAngle_RunState* state, float newAngleRad, float dtSec);

void EncoderAngle_RunStateSetPoles(EncoderAngle_RunState* state, uint8_t poles);

#endif
