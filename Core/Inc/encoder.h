

#ifndef ENCODER_H
#define ENCODER_H

#include <stdbool.h>
#include <stdint.h>

#include "encoder_angle.h"

void Encoder_Init(void);

bool Encoder_ReadAngle(float* angle_rad);

uint32_t Encoder_GetErrorCount(void);

bool Encoder_GetLastEf(void);

#ifndef ENCODER_RUN_DT_S

#define ENCODER_RUN_DT_S (1.0f / 8000.0f)
#endif

#ifndef ENCODER_OVERSAMPLE

#define ENCODER_OVERSAMPLE 1
#endif
#if (ENCODER_OVERSAMPLE < 1) || (ENCODER_OVERSAMPLE > ENCODER_ANGLE_BURST_MAX)
#error "ENCODER_OVERSAMPLE deve estar entre 1 e ENCODER_ANGLE_BURST_MAX"
#endif

#ifndef ENCODER_ARM_BURST_TIMEOUT_US

#define ENCODER_ARM_BURST_TIMEOUT_US 200u
#endif

#ifndef ENCODER_BURST_USE_LAST

#define ENCODER_BURST_USE_LAST 0
#endif

#ifndef ENCODER_JITTER_TEST

#define ENCODER_JITTER_TEST 0
#endif

#ifndef ENCODER_CS_HIGH_MIN_NS

#define ENCODER_CS_HIGH_MIN_NS 400u
#endif

void Encoder_BeginRunSampling(void);

void Encoder_OnControlTick(void);

float Encoder_GetRunAngleRad(void);

float Encoder_GetRunVelocityRadPerSec(void);

void Encoder_SetVelocityLpfPoles(uint8_t poles);

#define ENCODER_VELOCITY_SOURCE_WINDOW  0
#define ENCODER_VELOCITY_SOURCE_PLL     1
#define ENCODER_VELOCITY_SOURCE_PLL_FF  2
#ifndef ENCODER_VELOCITY_SOURCE
#define ENCODER_VELOCITY_SOURCE ENCODER_VELOCITY_SOURCE_PLL_FF
#endif
#if (ENCODER_VELOCITY_SOURCE < 0) || (ENCODER_VELOCITY_SOURCE > ENCODER_VELOCITY_SOURCE_PLL_FF)
#error "ENCODER_VELOCITY_SOURCE deve ser 0 (janela), 1 (PLL) ou 2 (PLL+ff)"
#endif

#ifndef ENCODER_PLL_FF_INERTIA_KGM2
#define ENCODER_PLL_FF_INERTIA_KGM2 SPEED_LOOP_INERTIA_KGM2
#endif

void Encoder_SetRunIq(float iqA);

void Encoder_SetVelocitySource(uint8_t source);

uint32_t Encoder_GetRunStaleTicks(void);

uint32_t Encoder_GetBurstOverrunCount(void);

#if ENCODER_JITTER_TEST

float Encoder_GetJitterDiagUs(void);
#endif

#ifndef ENCODER_SPI3_RESERVE_TIMEOUT_US

#define ENCODER_SPI3_RESERVE_TIMEOUT_US 20u
#endif

bool Encoder_ReserveSpi3ForBlockingAccess(void);

void Encoder_ReleaseSpi3(void);

#endif
