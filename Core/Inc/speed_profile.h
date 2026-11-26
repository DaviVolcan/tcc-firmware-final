

#ifndef SPEED_PROFILE_H
#define SPEED_PROFILE_H

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    SPEED_PROFILE_SMALL = 0,
    SPEED_PROFILE_LARGE = 1,
} SpeedProfile_Mode;

#ifndef SPEED_PROFILE_MODE
#define SPEED_PROFILE_MODE SPEED_PROFILE_SMALL
#endif

#define SPEED_PROFILE_RPM_TO_RADS (2.0f * 3.14159265358979323846f / 60.0f)
#ifndef SPEED_PROFILE_SMALL_LOW_RADS
#define SPEED_PROFILE_SMALL_LOW_RADS (150.0f * SPEED_PROFILE_RPM_TO_RADS)
#endif
#ifndef SPEED_PROFILE_SMALL_HIGH_RADS
#define SPEED_PROFILE_SMALL_HIGH_RADS (250.0f * SPEED_PROFILE_RPM_TO_RADS)
#endif
#ifndef SPEED_PROFILE_LARGE_RADS
#define SPEED_PROFILE_LARGE_RADS (500.0f * SPEED_PROFILE_RPM_TO_RADS)
#endif

#ifndef SPEED_PROFILE_SMALL_STEP_RADS
#define SPEED_PROFILE_SMALL_STEP_RADS (10.0f * SPEED_PROFILE_RPM_TO_RADS)
#endif

#ifndef SPEED_PROFILE_WINDOW_TICKS
#define SPEED_PROFILE_WINDOW_TICKS 16000u
#endif
#ifndef SPEED_PROFILE_SETTLE_TICKS
#define SPEED_PROFILE_SETTLE_TICKS 8000u
#endif
#ifndef SPEED_PROFILE_REST_TICKS
#define SPEED_PROFILE_REST_TICKS 2400u
#endif
#ifndef SPEED_PROFILE_STOP_TICKS
#define SPEED_PROFILE_STOP_TICKS 8000u
#endif

#ifndef SPEED_PROFILE_PAUSE_TICKS
#define SPEED_PROFILE_PAUSE_TICKS 0u
#endif

#ifndef SPEED_PROFILE_LPF_COMPARE
#define SPEED_PROFILE_LPF_COMPARE 0
#endif

#ifndef SPEED_PROFILE_PASSES
#define SPEED_PROFILE_PASSES (SPEED_PROFILE_LPF_COMPARE ? 2 : 1)
#endif
#if SPEED_PROFILE_PASSES < 1 || SPEED_PROFILE_PASSES > 5
#error "SPEED_PROFILE_PASSES deve ser de 1 a 5"
#endif

void SpeedProfile_Init(void);

void SpeedProfile_Start(SpeedProfile_Mode mode);

float SpeedProfile_OnControlTick(void);

bool SpeedProfile_IsDone(void);

uint8_t SpeedProfile_GetPass(void);

uint32_t SpeedProfile_GetStepIndex(void);
uint32_t SpeedProfile_TicksToNextStep(void);

bool SpeedProfile_IsOutputOff(void);

#endif
