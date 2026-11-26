

#ifndef OPENLOOP_VF_H
#define OPENLOOP_VF_H

#include <stdbool.h>

#ifndef OPENLOOP_VF_DT_S
#define OPENLOOP_VF_DT_S (1.0f / 8000.0f)
#endif

#ifndef OPENLOOP_VF_BOOST_V
#define OPENLOOP_VF_BOOST_V 1.0f
#endif

#ifndef OPENLOOP_VF_KV_V_PER_RADPS
#define OPENLOOP_VF_KV_V_PER_RADPS 0.04f
#endif

#ifndef OPENLOOP_VF_TARGET_ELEC_SPEED_RADPS
#define OPENLOOP_VF_TARGET_ELEC_SPEED_RADPS 100.0f
#endif

#ifndef OPENLOOP_VF_RAMP_RATE_RADPS2
#define OPENLOOP_VF_RAMP_RATE_RADPS2 200.0f
#endif

#ifndef OPENLOOP_VF_HOLD_DURATION_S
#define OPENLOOP_VF_HOLD_DURATION_S 2.0f
#endif

typedef struct
{
    float thetaRad;
    float vqVolts;
} OpenloopVf_Command;

void OpenloopVf_Init(void);

void OpenloopVf_Start(void);

OpenloopVf_Command OpenloopVf_OnControlTick(void);

bool OpenloopVf_IsDone(void);

#endif
