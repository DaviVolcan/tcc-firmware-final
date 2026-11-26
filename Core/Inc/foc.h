

#ifndef FOC_H
#define FOC_H

#include <stdbool.h>
#include <stdint.h>

#ifndef FOC_DECIMATION
#define FOC_DECIMATION 3
#endif

#define FOC_RUN_MODE_VF 0
#define FOC_RUN_MODE_CURRENT 1
#define FOC_RUN_MODE_SPEED 2
#ifndef FOC_RUN_MODE
#define FOC_RUN_MODE FOC_RUN_MODE_CURRENT
#endif

#ifndef FOC_VELOCITY_PLL_COMPARE
#define FOC_VELOCITY_PLL_COMPARE 0
#endif

#ifndef FOC_CONTROLLER_COMPARE
#define FOC_CONTROLLER_COMPARE 0
#endif

#ifndef FOC_ENCODER_STALE_MAX_TICKS
#define FOC_ENCODER_STALE_MAX_TICKS 4u
#endif

void Foc_Init(void);

void Foc_OnJeoc(void);

void Foc_Clarke(float ia, float ib, float* ialpha, float* ibeta);

void Foc_Park(float ialpha, float ibeta, float thetaRad, float* id, float* iq);

void Foc_InvPark(float vd, float vq, float thetaRad, float* valpha, float* vbeta);

typedef struct
{
    float a;
    float b;
    float c;
} Foc_PhaseVoltages;

Foc_PhaseVoltages Foc_Svpwm(float valpha, float vbeta, float vbus);

float Foc_ElecAngle(float mechRad, float offsetRad);

bool Foc_ConsumeEncoderFault(void);

typedef struct
{
    float thetaCmdRad;
    float voltA, voltB, voltC;
    float dutyA, dutyB, dutyC;
    float fromMeasurementAlpha, fromMeasurementBeta;
    float commandedAlpha, commandedBeta;
    float measuredD, measuredQ;

    float idRef, iqRef;
    float vd, vq;
    float omegaE;
    bool saturated;

    float omegaRef;
} Foc_RunDebug;

uint32_t Foc_GetTick(void);

Foc_RunDebug Foc_GetRunDebug(void);

#endif
