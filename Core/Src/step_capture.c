#include "step_capture.h"

#include <string.h>

_Static_assert(CURRENT_PROFILE_FREE_PULSE_TICKS >= STEP_CAPTURE_WINDOW_SAMPLES,
               "janela da step_capture maior que o pulso livre do current_profile");

typedef struct
{
    uint32_t firstTick;
    uint32_t count;
    float idRefBefore, iqRefBefore;
    float idRefAfter, iqRefAfter;
} StepCapture_Header;

typedef struct
{
    float id, iq, vd, vq;
} StepCapture_Sample;

static StepCapture_Header headers[STEP_CAPTURE_MAX_WINDOWS];
static StepCapture_Sample samples[STEP_CAPTURE_MAX_WINDOWS][STEP_CAPTURE_WINDOW_SAMPLES];
static uint32_t closedWindows;
static bool windowOpen;
static uint32_t dumpWindow;
static uint32_t dumpSample;

void StepCapture_Init(void)
{
    StepCapture_Reset();
}

void StepCapture_Reset(void)
{
    closedWindows = 0u;
    windowOpen = false;
    dumpWindow = 0u;
    dumpSample = 0u;
}

void StepCapture_OnTick(uint32_t tick, uint32_t ticksToNext, const CurrentProfile_Command* cmd,
                        float id, float iq, float vd, float vq)
{
#if !STEP_CAPTURE_ENABLE
    (void)tick; (void)ticksToNext; (void)cmd; (void)id; (void)iq; (void)vd; (void)vq;
    return;
#else
    if (!windowOpen)
    {
        if (ticksToNext != STEP_CAPTURE_PRE_TICKS || closedWindows >= STEP_CAPTURE_MAX_WINDOWS)
        {
            return;
        }
        StepCapture_Header* h = &headers[closedWindows];
        h->firstTick = tick;
        h->count = 0u;
        h->idRefBefore = cmd->idRef;
        h->iqRefBefore = cmd->iqRef;

        h->idRefAfter = cmd->idRef;
        h->iqRefAfter = cmd->iqRef;
        windowOpen = true;
    }

    StepCapture_Header* h = &headers[closedWindows];
    if (h->count == STEP_CAPTURE_PRE_TICKS)
    {
        h->idRefAfter = cmd->idRef;
        h->iqRefAfter = cmd->iqRef;
    }
    samples[closedWindows][h->count] = (StepCapture_Sample){id, iq, vd, vq};
    if (++h->count >= STEP_CAPTURE_WINDOW_SAMPLES)
    {
        closedWindows++;
        windowOpen = false;
    }
#endif
}

uint32_t StepCapture_WindowCount(void)
{
    return closedWindows + ((windowOpen && headers[closedWindows].count > 0u) ? 1u : 0u);
}

bool StepCapture_NextDumpRecord(Telemetry_Signals* out, uint32_t* tick)
{
    while (dumpWindow < StepCapture_WindowCount())
    {
        const StepCapture_Header* h = &headers[dumpWindow];
        if (dumpSample < h->count)
        {
            const StepCapture_Sample* s = &samples[dumpWindow][dumpSample];
            memset(out, 0, sizeof(*out));
            out->measuredD = s->id;
            out->measuredQ = s->iq;
            out->vd = s->vd;
            out->vq = s->vq;
            const bool after = (dumpSample >= STEP_CAPTURE_PRE_TICKS);
            out->idRef = after ? h->idRefAfter : h->idRefBefore;
            out->iqRef = after ? h->iqRefAfter : h->iqRefBefore;
            *tick = h->firstTick + dumpSample;
            dumpSample++;
            return true;
        }
        dumpWindow++;
        dumpSample = 0u;
    }
    return false;
}
