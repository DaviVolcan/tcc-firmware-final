#include "speed_capture.h"

#include <string.h>

#include "motor_calib.h"
#include "speed_profile.h"

#define SPEED_CAPTURE_TWO_PI 6.28318530717958647692f

_Static_assert(SPEED_CAPTURE_POST_TICKS <= SPEED_PROFILE_WINDOW_TICKS,
               "janela da speed_capture maior que o patamar do perfil");
_Static_assert(SPEED_CAPTURE_PRE_TICKS <= SPEED_PROFILE_WINDOW_TICKS,
               "pre-gatilho da speed_capture maior que o patamar anterior");
_Static_assert(SPEED_CAPTURE_STEP_INDEX >= 1u, "o patamar gravado precisa de um anterior");

#if SPEED_CAPTURE_ENABLE

typedef enum
{
    SPEED_CAPTURE_FREE = 0,
    SPEED_CAPTURE_RECORDING,
    SPEED_CAPTURE_READY,
} SpeedCapture_State;

typedef struct
{
    int16_t omega;
    uint16_t angle;
    int16_t iqRef;
} SpeedCapture_Sample;

static volatile uint8_t state;
static uint32_t firstTick;
static uint32_t count;
static float omegaRefBefore;
static float omegaRefAfter;
static SpeedCapture_Sample samples[SPEED_CAPTURE_WINDOW_SAMPLES];
static uint32_t dumpSample;
static volatile uint32_t missed;

static int16_t SpeedCapture_ToI16(float x)
{
    if (x > 32767.0f)
    {
        return INT16_MAX;
    }
    if (x < -32768.0f)
    {
        return INT16_MIN;
    }
    return (int16_t)(x >= 0.0f ? x + 0.5f : x - 0.5f);
}

static uint16_t SpeedCapture_AngleToU16(float a)
{
    float turns = a / SPEED_CAPTURE_TWO_PI;
    turns -= (float)(int32_t)turns;
    if (turns < 0.0f)
    {
        turns += 1.0f;
    }

    return (uint16_t)((uint32_t)(turns * 65536.0f + 0.5f) & 0xFFFFu);
}
#endif

void SpeedCapture_Init(void)
{
    SpeedCapture_Reset();
}

void SpeedCapture_Reset(void)
{
#if SPEED_CAPTURE_ENABLE
    count = 0u;
    dumpSample = 0u;
    missed = 0u;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    state = SPEED_CAPTURE_FREE;
#endif
}

void SpeedCapture_OnTick(uint32_t tick, uint32_t stepIndex, uint32_t ticksToNext, float omegaRef,
                         float omegaMech, float encAngle, float iqRef)
{
#if !SPEED_CAPTURE_ENABLE
    (void)tick; (void)stepIndex; (void)ticksToNext; (void)omegaRef;
    (void)omegaMech; (void)encAngle; (void)iqRef;
#else
    if (state != SPEED_CAPTURE_RECORDING)
    {
        if (stepIndex + 1u != SPEED_CAPTURE_STEP_INDEX || ticksToNext != SPEED_CAPTURE_PRE_TICKS)
        {
            return;
        }
        if (state != SPEED_CAPTURE_FREE)
        {
            missed++;
            return;
        }
        firstTick = tick;
        count = 0u;
        omegaRefBefore = omegaRef;

        omegaRefAfter = omegaRef;
        state = SPEED_CAPTURE_RECORDING;
    }

    if (count == SPEED_CAPTURE_PRE_TICKS)
    {
        omegaRefAfter = omegaRef;
    }
    samples[count] = (SpeedCapture_Sample){
        SpeedCapture_ToI16(omegaMech * SPEED_CAPTURE_OMEGA_SCALE),
        SpeedCapture_AngleToU16(encAngle),
        SpeedCapture_ToI16(iqRef * SPEED_CAPTURE_IQ_SCALE),
    };
    if (++count >= SPEED_CAPTURE_WINDOW_SAMPLES)
    {
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        state = SPEED_CAPTURE_READY;
    }
#endif
}

uint32_t SpeedCapture_MissedWindows(void)
{
#if SPEED_CAPTURE_ENABLE
    return missed;
#else
    return 0u;
#endif
}

bool SpeedCapture_NextDumpRecord(Telemetry_Signals* out, uint32_t* tick, bool inRun)
{
#if SPEED_CAPTURE_ENABLE
    uint8_t st = state;

    if (st != SPEED_CAPTURE_READY && !(st == SPEED_CAPTURE_RECORDING && !inRun))
    {
        return false;
    }
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    if (dumpSample >= count)
    {
        dumpSample = 0u;
        state = SPEED_CAPTURE_FREE;
        return false;
    }
    const SpeedCapture_Sample* s = &samples[dumpSample];
    memset(out, 0, sizeof(*out));
    out->omegaE = (float)MOTOR_CALIB_POLE_PAIRS * ((float)s->omega / SPEED_CAPTURE_OMEGA_SCALE);
    out->encAngle = (float)s->angle * (SPEED_CAPTURE_TWO_PI / 65536.0f);
    out->iqRef = (float)s->iqRef / SPEED_CAPTURE_IQ_SCALE;
    out->omegaRef = (dumpSample >= SPEED_CAPTURE_PRE_TICKS) ? omegaRefAfter : omegaRefBefore;
    *tick = firstTick + dumpSample;
    if (++dumpSample >= count)
    {

        dumpSample = 0u;
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        state = SPEED_CAPTURE_FREE;
    }
    return true;
#else
    (void)out;
    (void)tick;
    (void)inRun;
    return false;
#endif
}
