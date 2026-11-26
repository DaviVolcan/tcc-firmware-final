#include "openloop_vf.h"

#include <math.h>
#include <stdint.h>

#define OPENLOOP_VF_TWO_PI (2.0f * 3.14159265f)

#define OPENLOOP_VF_SPEED_STEP (OPENLOOP_VF_RAMP_RATE_RADPS2 * OPENLOOP_VF_DT_S)
#define OPENLOOP_VF_HOLD_TICKS ((uint32_t)(OPENLOOP_VF_HOLD_DURATION_S / OPENLOOP_VF_DT_S))

typedef enum
{
    VF_RAMP_UP_CW = 0,
    VF_HOLD_CW,
    VF_RAMP_DOWN_CW,
    VF_RAMP_UP_CCW,
    VF_HOLD_CCW,
    VF_RAMP_DOWN_CCW,
    VF_DONE,
} OpenloopVf_SubState;

static OpenloopVf_SubState subState;
static float speedCmd;
static float thetaCmd;
static uint32_t holdTickCount;

static float StepTowards(float current, float target, float step)
{
    if (current < target)
    {
        current += step;
        if (current > target) { current = target; }
    }
    else if (current > target)
    {
        current -= step;
        if (current < target) { current = target; }
    }
    return current;
}

void OpenloopVf_Init(void)
{
    subState = VF_DONE;
    speedCmd = 0.0f;
    thetaCmd = 0.0f;
    holdTickCount = 0u;
}

void OpenloopVf_Start(void)
{
    subState = VF_RAMP_UP_CW;
    speedCmd = 0.0f;
    thetaCmd = 0.0f;
    holdTickCount = 0u;
}

OpenloopVf_Command OpenloopVf_OnControlTick(void)
{
    switch (subState)
    {
        case VF_RAMP_UP_CW:
            speedCmd = StepTowards(speedCmd, OPENLOOP_VF_TARGET_ELEC_SPEED_RADPS, OPENLOOP_VF_SPEED_STEP);
            if (speedCmd >= OPENLOOP_VF_TARGET_ELEC_SPEED_RADPS)
            {
                subState = VF_HOLD_CW;
                holdTickCount = 0u;
            }
            break;

        case VF_HOLD_CW:
            if (++holdTickCount >= OPENLOOP_VF_HOLD_TICKS)
            {
                subState = VF_RAMP_DOWN_CW;
            }
            break;

        case VF_RAMP_DOWN_CW:
            speedCmd = StepTowards(speedCmd, 0.0f, OPENLOOP_VF_SPEED_STEP);
            if (speedCmd <= 0.0f)
            {
                subState = VF_RAMP_UP_CCW;
            }
            break;

        case VF_RAMP_UP_CCW:
            speedCmd = StepTowards(speedCmd, -OPENLOOP_VF_TARGET_ELEC_SPEED_RADPS, OPENLOOP_VF_SPEED_STEP);
            if (speedCmd <= -OPENLOOP_VF_TARGET_ELEC_SPEED_RADPS)
            {
                subState = VF_HOLD_CCW;
                holdTickCount = 0u;
            }
            break;

        case VF_HOLD_CCW:
            if (++holdTickCount >= OPENLOOP_VF_HOLD_TICKS)
            {
                subState = VF_RAMP_DOWN_CCW;
            }
            break;

        case VF_RAMP_DOWN_CCW:
            speedCmd = StepTowards(speedCmd, 0.0f, OPENLOOP_VF_SPEED_STEP);
            if (speedCmd >= 0.0f)
            {
                subState = VF_DONE;
            }
            break;

        case VF_DONE:
        default:
            speedCmd = 0.0f;
            break;
    }

    thetaCmd += speedCmd * OPENLOOP_VF_DT_S;
    thetaCmd = fmodf(thetaCmd, OPENLOOP_VF_TWO_PI);
    if (thetaCmd < 0.0f)
    {
        thetaCmd += OPENLOOP_VF_TWO_PI;
    }

    OpenloopVf_Command cmd;
    cmd.thetaRad = thetaCmd;
    cmd.vqVolts = (subState == VF_DONE)
                      ? 0.0f
                      : (OPENLOOP_VF_BOOST_V + OPENLOOP_VF_KV_V_PER_RADPS * fabsf(speedCmd));
    return cmd;
}

bool OpenloopVf_IsDone(void)
{
    return subState == VF_DONE;
}
