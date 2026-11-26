

#ifndef STEP_CAPTURE_H
#define STEP_CAPTURE_H

#include <stdbool.h>
#include <stdint.h>

#include "current_profile.h"
#include "telemetry.h"

#ifndef STEP_CAPTURE_ENABLE
#define STEP_CAPTURE_ENABLE 1
#endif

#ifndef STEP_CAPTURE_PRE_TICKS
#define STEP_CAPTURE_PRE_TICKS 8u
#endif

#ifndef STEP_CAPTURE_POST_TICKS
#define STEP_CAPTURE_POST_TICKS 120u
#endif

#ifndef STEP_CAPTURE_MAX_WINDOWS
#define STEP_CAPTURE_MAX_WINDOWS 9u
#endif

#define STEP_CAPTURE_WINDOW_SAMPLES (STEP_CAPTURE_PRE_TICKS + STEP_CAPTURE_POST_TICKS)

void StepCapture_Init(void);

void StepCapture_Reset(void);

void StepCapture_OnTick(uint32_t tick, uint32_t ticksToNext, const CurrentProfile_Command* cmd,
                        float id, float iq, float vd, float vq);

bool StepCapture_NextDumpRecord(Telemetry_Signals* out, uint32_t* tick);

uint32_t StepCapture_WindowCount(void);

#endif
