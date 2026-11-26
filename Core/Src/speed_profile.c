#include "speed_profile.h"

typedef struct
{
    float omegaRef;
    uint32_t ticks;
    bool outputOff;
} SpeedProfile_Step;

static const SpeedProfile_Step smallSteps[] = {
    {SPEED_PROFILE_SMALL_LOW_RADS, SPEED_PROFILE_SETTLE_TICKS, false},
    {SPEED_PROFILE_SMALL_HIGH_RADS, SPEED_PROFILE_WINDOW_TICKS, false},
    {SPEED_PROFILE_SMALL_HIGH_RADS + SPEED_PROFILE_SMALL_STEP_RADS, SPEED_PROFILE_WINDOW_TICKS, false},
    {0.0f, SPEED_PROFILE_STOP_TICKS, false},
#if SPEED_PROFILE_PAUSE_TICKS > 0
    {0.0f, SPEED_PROFILE_PAUSE_TICKS, true},
#endif
};

static const SpeedProfile_Step largeSteps[] = {
    {0.0f, SPEED_PROFILE_REST_TICKS, false},
    {SPEED_PROFILE_LARGE_RADS, SPEED_PROFILE_WINDOW_TICKS, false},
    {0.0f, SPEED_PROFILE_STOP_TICKS, false},
};

static const SpeedProfile_Step* steps;
static uint32_t stepCount;
static uint32_t stepIndex;
static uint32_t tickInStep;
static uint8_t pass;
static bool outputOff;

static bool done = true;

void SpeedProfile_Init(void)
{
    steps = smallSteps;
    stepCount = 0u;
    stepIndex = 0u;
    tickInStep = 0u;
    pass = 0u;
    outputOff = false;
    done = true;
}

void SpeedProfile_Start(SpeedProfile_Mode mode)
{
    if (mode == SPEED_PROFILE_LARGE)
    {
        steps = largeSteps;
        stepCount = sizeof(largeSteps) / sizeof(largeSteps[0]);
    }
    else
    {
        steps = smallSteps;
        stepCount = sizeof(smallSteps) / sizeof(smallSteps[0]);
    }
    stepIndex = 0u;
    tickInStep = 0u;
    pass = 0u;
    outputOff = false;
    done = false;
}

float SpeedProfile_OnControlTick(void)
{
    if (done)
    {
        outputOff = false;
        return 0.0f;
    }

    const SpeedProfile_Step* s = &steps[stepIndex];
    float omegaRef = s->omegaRef;
    outputOff = s->outputOff;

    if (++tickInStep >= s->ticks)
    {
        tickInStep = 0u;
        if (++stepIndex >= stepCount)
        {
            if (pass + 1u < SPEED_PROFILE_PASSES)
            {
                pass++;
                stepIndex = 0u;
            }
            else
            {
                done = true;
            }
        }
    }
    return omegaRef;
}

bool SpeedProfile_IsDone(void)
{
    return done;
}

uint8_t SpeedProfile_GetPass(void)
{
    return pass;
}

bool SpeedProfile_IsOutputOff(void)
{
    return outputOff;
}

uint32_t SpeedProfile_GetStepIndex(void)
{
    return stepIndex;
}

uint32_t SpeedProfile_TicksToNextStep(void)
{
    if (done)
    {
        return UINT32_MAX;
    }
    return steps[stepIndex].ticks - tickInStep;
}
