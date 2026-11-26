

#ifndef SPEED_CAPTURE_H
#define SPEED_CAPTURE_H

#include <stdbool.h>
#include <stdint.h>

#include "telemetry.h"

#ifndef SPEED_CAPTURE_ENABLE
#define SPEED_CAPTURE_ENABLE 0
#endif

#ifndef SPEED_CAPTURE_PRE_TICKS
#define SPEED_CAPTURE_PRE_TICKS 2400u
#endif
#ifndef SPEED_CAPTURE_POST_TICKS
#define SPEED_CAPTURE_POST_TICKS 5600u
#endif

#ifndef SPEED_CAPTURE_STEP_INDEX
#define SPEED_CAPTURE_STEP_INDEX 2u
#endif

#define SPEED_CAPTURE_WINDOW_SAMPLES (SPEED_CAPTURE_PRE_TICKS + SPEED_CAPTURE_POST_TICKS)

#define SPEED_CAPTURE_OMEGA_SCALE 500.0f
#define SPEED_CAPTURE_IQ_SCALE    1000.0f

void SpeedCapture_Init(void);

void SpeedCapture_Reset(void);

void SpeedCapture_OnTick(uint32_t tick, uint32_t stepIndex, uint32_t ticksToNext, float omegaRef,
                         float omegaMech, float encAngle, float iqRef);

bool SpeedCapture_NextDumpRecord(Telemetry_Signals* out, uint32_t* tick, bool inRun);

uint32_t SpeedCapture_MissedWindows(void);

#endif
