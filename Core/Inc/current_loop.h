

#ifndef CURRENT_LOOP_H
#define CURRENT_LOOP_H

#include <stdbool.h>

#ifndef CURRENT_LOOP_RS_OHM
#define CURRENT_LOOP_RS_OHM 0.254f
#endif
#ifndef CURRENT_LOOP_LD_H
#define CURRENT_LOOP_LD_H 0.756e-3f
#endif
#ifndef CURRENT_LOOP_LQ_H
#define CURRENT_LOOP_LQ_H 0.936e-3f
#endif
#ifndef CURRENT_LOOP_LAMBDA_M_WB
#define CURRENT_LOOP_LAMBDA_M_WB 0.0221f
#endif

#ifndef CURRENT_LOOP_TAU_S
#define CURRENT_LOOP_TAU_S 1e-3f
#endif

#ifndef CURRENT_LOOP_DT_S
#define CURRENT_LOOP_DT_S (1.0f / 8000.0f)
#endif

#ifndef CURRENT_LOOP_FF_ENABLE
#define CURRENT_LOOP_FF_ENABLE 1
#endif

#ifndef CURRENT_LOOP_VMAX_CAP_V
#define CURRENT_LOOP_VMAX_CAP_V 0.0f
#endif

typedef struct
{
    float idRef, iqRef;
    float id, iq;
    float omegaE;
    float vbus;
    float vLimit;
} CurrentLoop_Input;

typedef struct
{
    float vd, vq;
    bool saturated;
} CurrentLoop_Output;

void CurrentLoop_Init(void);

void CurrentLoop_Reset(void);

void CurrentLoop_Step(const CurrentLoop_Input* in, CurrentLoop_Output* out);

float CurrentLoop_VoltageCeiling(float vbus);

#endif
