#include "current_profile.h"

#include <math.h>

typedef struct
{
    float idRef;
    float iqRef;
    float vLimit;
    uint32_t ticks;
} CurrentProfile_Step;

static const CurrentProfile_Step lockedSteps[] = {
    {0.0f, 0.0f, 0.0f, CURRENT_PROFILE_STEP_TICKS},
    {CURRENT_PROFILE_LOCKED_STEP_A, 0.0f, 0.0f, CURRENT_PROFILE_STEP_TICKS},
    {0.0f, 0.0f, 0.0f, CURRENT_PROFILE_STEP_TICKS},
    {0.0f, CURRENT_PROFILE_LOCKED_STEP_A, 0.0f, CURRENT_PROFILE_STEP_TICKS},
    {0.0f, 0.0f, 0.0f, CURRENT_PROFILE_STEP_TICKS},
    {0.0f, -CURRENT_PROFILE_LOCKED_STEP_A, 0.0f, CURRENT_PROFILE_STEP_TICKS},
    {0.0f, 0.0f, 0.0f, CURRENT_PROFILE_STEP_TICKS},
    {0.0f, CURRENT_PROFILE_AW_REF_A, CURRENT_PROFILE_AW_VLIMIT_V, CURRENT_PROFILE_STEP_TICKS},
    {0.0f, CURRENT_PROFILE_AW_RELEASE_A, CURRENT_PROFILE_AW_VLIMIT_V, CURRENT_PROFILE_STEP_TICKS},
    {0.0f, 0.0f, 0.0f, CURRENT_PROFILE_STEP_TICKS},
};

static const CurrentProfile_Step freeSteps[] = {
    {0.0f, 0.0f, 0.0f, CURRENT_PROFILE_STEP_TICKS},
    {0.0f, CURRENT_PROFILE_FREE_IQ_A, 0.0f, CURRENT_PROFILE_FREE_PULSE_TICKS},
    {0.0f, -CURRENT_PROFILE_FREE_IQ_A, 0.0f, CURRENT_PROFILE_FREE_PULSE_TICKS},
    {0.0f, 0.0f, 0.0f, CURRENT_PROFILE_STEP_TICKS},
};

static const CurrentProfile_Step inertiaSteps[] = {
    {0.0f, 0.0f, 0.0f, CURRENT_PROFILE_STEP_TICKS},
    {0.0f, CURRENT_PROFILE_INERTIA_IQ_A, 0.0f, CURRENT_PROFILE_INERTIA_ACCEL_TICKS},
    {0.0f, 0.0f, 0.0f, CURRENT_PROFILE_INERTIA_COAST_TICKS},
    {0.0f, -CURRENT_PROFILE_INERTIA_IQ_A, 0.0f, CURRENT_PROFILE_INERTIA_ACCEL_TICKS},
    {0.0f, 0.0f, 0.0f, CURRENT_PROFILE_INERTIA_COAST_TICKS},
};

static const CurrentProfile_Step sustainSteps[] = {
    {0.0f, 0.0f, 0.0f, CURRENT_PROFILE_STEP_TICKS},
    {0.0f, CURRENT_PROFILE_SUSTAIN_IQ_A, 0.0f, CURRENT_PROFILE_SUSTAIN_TICKS},
    {0.0f, 0.0f, 0.0f, CURRENT_PROFILE_STEP_TICKS},
};

static const CurrentProfile_Step brakeSteps[] = {
    {0.0f, 0.0f, 0.0f, CURRENT_PROFILE_STEP_TICKS},
    {0.0f, CURRENT_PROFILE_BRAKE_IQ_A, 0.0f, CURRENT_PROFILE_BRAKE_ACCEL_TICKS},
    {0.0f, -CURRENT_PROFILE_BRAKE_IQ_A, 0.0f, CURRENT_PROFILE_BRAKE_DECEL_TICKS},
    {0.0f, 0.0f, 0.0f, CURRENT_PROFILE_STEP_TICKS},
};

static const CurrentProfile_Step ldlqSteps[] = {
    {0.0f, 0.0f, 0.0f, CURRENT_PROFILE_STEP_TICKS},
    {CURRENT_PROFILE_LDLQ_STEP_A, 0.0f, 0.0f, CURRENT_PROFILE_STEP_TICKS},
    {0.0f, 0.0f, 0.0f, CURRENT_PROFILE_STEP_TICKS},
    {-CURRENT_PROFILE_LDLQ_STEP_A, 0.0f, 0.0f, CURRENT_PROFILE_STEP_TICKS},
    {0.0f, 0.0f, 0.0f, CURRENT_PROFILE_STEP_TICKS},
    {0.0f, CURRENT_PROFILE_LDLQ_STEP_A, 0.0f, CURRENT_PROFILE_STEP_TICKS},
    {0.0f, 0.0f, 0.0f, CURRENT_PROFILE_STEP_TICKS},
    {0.0f, -CURRENT_PROFILE_LDLQ_STEP_A, 0.0f, CURRENT_PROFILE_STEP_TICKS},
    {0.0f, 0.0f, 0.0f, CURRENT_PROFILE_STEP_TICKS},
};

static const CurrentProfile_Step* steps = lockedSteps;
static uint32_t stepCount = 0u;
static CurrentProfile_Mode activeMode = CURRENT_PROFILE_LOCKED;
static uint32_t stepIndex = 0u;
static uint32_t tickInStep = 0u;
static bool done = true;
static bool fault = false;
static bool thetaRefCaptured = false;
static float thetaRef = 0.0f;

void CurrentProfile_Init(void)
{
    steps = lockedSteps;
    stepCount = 0u;
    activeMode = CURRENT_PROFILE_LOCKED;
    stepIndex = 0u;
    tickInStep = 0u;
    done = true;
    fault = false;
    thetaRefCaptured = false;
}

void CurrentProfile_Start(CurrentProfile_Mode mode)
{
    activeMode = mode;
    if (mode == CURRENT_PROFILE_FREE)
    {
        steps = freeSteps;
        stepCount = (uint32_t)(sizeof(freeSteps) / sizeof(freeSteps[0]));
    }
    else if (mode == CURRENT_PROFILE_INERTIA)
    {
        steps = inertiaSteps;
        stepCount = (uint32_t)(sizeof(inertiaSteps) / sizeof(inertiaSteps[0]));
    }
    else if (mode == CURRENT_PROFILE_SUSTAIN)
    {
        steps = sustainSteps;
        stepCount = (uint32_t)(sizeof(sustainSteps) / sizeof(sustainSteps[0]));
    }
    else if (mode == CURRENT_PROFILE_BRAKE)
    {
        steps = brakeSteps;
        stepCount = (uint32_t)(sizeof(brakeSteps) / sizeof(brakeSteps[0]));
    }
    else if (mode == CURRENT_PROFILE_LDLQ)
    {
        steps = ldlqSteps;
        stepCount = (uint32_t)(sizeof(ldlqSteps) / sizeof(ldlqSteps[0]));
    }
    else
    {
        steps = lockedSteps;
        stepCount = (uint32_t)(sizeof(lockedSteps) / sizeof(lockedSteps[0]));
    }
    stepIndex = 0u;
    tickInStep = 0u;
    fault = false;
    thetaRefCaptured = false;
    done = false;
}

CurrentProfile_Command CurrentProfile_OnControlTick(float thetaMech, float omegaMech)
{
    CurrentProfile_Command cmd = {0.0f, 0.0f, 0.0f};
    if (done)
    {
        return cmd;
    }

    if (activeMode == CURRENT_PROFILE_LOCKED || activeMode == CURRENT_PROFILE_LDLQ)
    {
        if (!thetaRefCaptured)
        {
            thetaRef = thetaMech;
            thetaRefCaptured = true;
        }

        const float pi = 3.14159265358979f;
        float d = thetaMech - thetaRef;
        while (d > pi)
        {
            d -= 2.0f * pi;
        }
        while (d <= -pi)
        {
            d += 2.0f * pi;
        }
        if (fabsf(d) > CURRENT_PROFILE_LOCKED_MAX_DISPLACEMENT_RAD)
        {
            fault = true;
            done = true;
            return cmd;
        }
    }

    (void)omegaMech;

    const CurrentProfile_Step* s = &steps[stepIndex];
    cmd.idRef = s->idRef;
    cmd.iqRef = s->iqRef;
    cmd.vLimit = s->vLimit;

    if (++tickInStep >= s->ticks)
    {
        tickInStep = 0u;
        if (++stepIndex >= stepCount)
        {
            done = true;
        }
    }
    return cmd;
}

bool CurrentProfile_IsDone(void)
{
    return done;
}

bool CurrentProfile_HasFault(void)
{
    return fault;
}

uint32_t CurrentProfile_TicksToNextStep(void)
{
    if (done || stepIndex + 1u >= stepCount || activeMode == CURRENT_PROFILE_SUSTAIN)
    {
        return UINT32_MAX;
    }
    return steps[stepIndex].ticks - tickInStep;
}
