

#ifndef SPEED_LOOP_H
#define SPEED_LOOP_H

#include "current_loop.h"
#include "motor_calib.h"

#ifndef SPEED_LOOP_INERTIA_KGM2
#define SPEED_LOOP_INERTIA_KGM2 0.02729f
#endif

#define SPEED_LOOP_KT_NM_PER_A (1.5f * (float)MOTOR_CALIB_POLE_PAIRS * CURRENT_LOOP_LAMBDA_M_WB)

#ifndef SPEED_LOOP_TAU_S
#define SPEED_LOOP_TAU_S (10.0f * CURRENT_LOOP_TAU_S)
#endif

#ifndef SPEED_LOOP_FC_HZ
#define SPEED_LOOP_FC_HZ (1.0f / (2.0f * 3.14159265358979323846f * SPEED_LOOP_TAU_S))
#endif

#ifndef SPEED_LOOP_DT_S
#define SPEED_LOOP_DT_S CURRENT_LOOP_DT_S
#endif

#ifndef SPEED_LOOP_IQ_MAX_A
#define SPEED_LOOP_IQ_MAX_A 10.0f
#endif

#ifdef FOC_PLANT_FLUX_SCALE
#define SPEED_LOOP_OUT_SCALE FOC_PLANT_FLUX_SCALE
#define SPEED_LOOP_OUT_MAX_A (FOC_PLANT_FLUX_SCALE * SPEED_LOOP_IQ_MAX_A)
#else
#define SPEED_LOOP_OUT_SCALE 1.0f
#define SPEED_LOOP_OUT_MAX_A SPEED_LOOP_IQ_MAX_A
#endif

#ifndef SPEED_LOOP_FLUX_ALTERNATE
#define SPEED_LOOP_FLUX_ALTERNATE 0
#endif
#ifndef SPEED_LOOP_FLUX_ALT_ODD
#define SPEED_LOOP_FLUX_ALT_ODD 1.3f
#endif
#ifndef SPEED_LOOP_FLUX_ALT_EVEN
#define SPEED_LOOP_FLUX_ALT_EVEN 0.7f
#endif
#if SPEED_LOOP_FLUX_ALTERNATE && defined(FOC_PLANT_FLUX_SCALE)
#error "SPEED_LOOP_FLUX_ALTERNATE e FOC_PLANT_FLUX_SCALE sao exclusivas"
#endif

#ifndef SPEED_LOOP_FLUX_ALT_STEPS
#define SPEED_LOOP_FLUX_ALT_STEPS 2
#endif
#if SPEED_LOOP_FLUX_ALT_STEPS != 2 && SPEED_LOOP_FLUX_ALT_STEPS != 3
#error "SPEED_LOOP_FLUX_ALT_STEPS deve ser 2 ou 3"
#endif

#include <stdint.h>

static inline float SpeedLoop_FluxScaleForRun(uint32_t runNumber)
{
#if SPEED_LOOP_FLUX_ALT_STEPS == 3
    const uint32_t k = runNumber % 3u;
    return (k == 1u) ? SPEED_LOOP_FLUX_ALT_EVEN : (k == 2u) ? 1.0f : SPEED_LOOP_FLUX_ALT_ODD;
#else
    return (runNumber & 1u) ? SPEED_LOOP_FLUX_ALT_ODD : SPEED_LOOP_FLUX_ALT_EVEN;
#endif
}

#define SPEED_LOOP_CONTROLLER_PI 0
#define SPEED_LOOP_CONTROLLER_PID 1
#define SPEED_LOOP_CONTROLLER_FUZZY 2
#define SPEED_LOOP_CONTROLLER_FUZZY_S1 3
#ifndef SPEED_LOOP_CONTROLLER
#define SPEED_LOOP_CONTROLLER SPEED_LOOP_CONTROLLER_PI
#endif
#if SPEED_LOOP_CONTROLLER < 0 || SPEED_LOOP_CONTROLLER > 3
#error "SPEED_LOOP_CONTROLLER deve ser PI (0), PID (1), FUZZY (2) ou FUZZY_S1 (3)"
#endif

#ifndef SPEED_LOOP_FUZZY_E_MAX_RADS
#define SPEED_LOOP_FUZZY_E_MAX_RADS (100.0f * 2.0f * 3.14159265358979323846f / 60.0f)
#endif

#ifndef SPEED_LOOP_FUZZY_SLOPE
#define SPEED_LOOP_FUZZY_SLOPE 1.5f
#endif

#ifndef SPEED_LOOP_FUZZY_SLOPE_UNIT
#define SPEED_LOOP_FUZZY_SLOPE_UNIT 1.0f
#endif

#ifndef SPEED_LOOP_PID_TAU_D_S
#define SPEED_LOOP_PID_TAU_D_S CURRENT_LOOP_TAU_S
#endif

#ifndef SPEED_LOOP_PID_ALPHA
#define SPEED_LOOP_PID_ALPHA 0.05f
#endif

#include <stdint.h>

void SpeedLoop_Init(void);

void SpeedLoop_SetController(uint8_t controller);

uint8_t SpeedLoop_GetController(void);

#if SPEED_LOOP_FLUX_ALTERNATE

void SpeedLoop_SetFluxScale(float scale);
#endif

void SpeedLoop_Reset(void);

float SpeedLoop_Step(float omegaRef, float omega);

#endif
