#include "encoder_angle.h"

#include <math.h>

#define AS5047P_FRAME_EF_MASK   (1u << 14)
#define AS5047P_FRAME_DATA_MASK 0x3FFFu
#define ENCODER_ANGLE_TWO_PI 6.283185307179586f
#define AS5047P_COUNTS      16384
#define AS5047P_HALF_COUNTS 8192

static bool AS5047P_ParityOk(uint16_t frame)
{
    return (__builtin_popcount(frame) % 2) == 0;
}

#if ENCODER_ANGLE_COMP_ENABLE
static const float compCoeffs[][2] = ENCODER_ANGLE_COMP_COEFFS;
#define ENCODER_ANGLE_COMP_HARMONICS (sizeof(compCoeffs) / sizeof(compCoeffs[0]))
#endif

float EncoderAngle_Compensate(float mechAngleRad)
{
#if ENCODER_ANGLE_COMP_ENABLE

    const float c1 = cosf(mechAngleRad);
    const float s1 = sinf(mechAngleRad);
    float ck = c1;
    float sk = s1;
    float err = 0.0f;
    for (uint32_t k = 0u; k < ENCODER_ANGLE_COMP_HARMONICS; k++)
    {
        err += compCoeffs[k][0] * ck + compCoeffs[k][1] * sk;
        const float cNext = ck * c1 - sk * s1;
        sk = sk * c1 + ck * s1;
        ck = cNext;
    }

    float corrected = mechAngleRad - err;
    if (corrected < 0.0f)
    {
        corrected += ENCODER_ANGLE_TWO_PI;
    }

    if (corrected >= ENCODER_ANGLE_TWO_PI)
    {
        corrected -= ENCODER_ANGLE_TWO_PI;
    }
    return corrected;
#else
    return mechAngleRad;
#endif
}

float EncoderAngle_RawToAngle(float rawCounts)
{
    float mechAngleRad = (rawCounts / (float)AS5047P_COUNTS) * ENCODER_ANGLE_TWO_PI;

    if (mechAngleRad >= ENCODER_ANGLE_TWO_PI)
    {
        mechAngleRad -= ENCODER_ANGLE_TWO_PI;
    }
#if ENCODER_ANGLE_INVERT_DIRECTION

    if (mechAngleRad != 0.0f)
    {
        mechAngleRad = ENCODER_ANGLE_TWO_PI - mechAngleRad;
    }
#endif
    return EncoderAngle_Compensate(mechAngleRad);
}

bool EncoderAngle_DecodeFrame(uint16_t rawFrame, float* angle_rad, bool* ef)
{
    uint16_t raw;
    if (!EncoderAngle_DecodeRegister(rawFrame, &raw, ef))
    {
        return false;
    }
    *angle_rad = EncoderAngle_RawToAngle((float)raw);
    return true;
}

float EncoderAngle_AverageRaw(const uint16_t* raws, uint8_t n)
{
    const int32_t ref = (int32_t)raws[0];
    int32_t sum = 0;
    for (uint8_t i = 1u; i < n; i++)
    {
        int32_t d = (int32_t)raws[i] - ref;
        if (d >= AS5047P_HALF_COUNTS)
        {
            d -= AS5047P_COUNTS;
        }
        else if (d < -AS5047P_HALF_COUNTS)
        {
            d += AS5047P_COUNTS;
        }
        sum += d;
    }
    float avg = (float)ref + (float)sum / (float)n;
    if (avg < 0.0f)
    {
        avg += (float)AS5047P_COUNTS;
    }
    if (avg >= (float)AS5047P_COUNTS)
    {
        avg -= (float)AS5047P_COUNTS;
    }
    return avg;
}

bool EncoderAngle_DecodeRegister(uint16_t rawFrame, uint16_t* data, bool* ef)
{
    *ef = (rawFrame & AS5047P_FRAME_EF_MASK) != 0u;
    if (!AS5047P_ParityOk(rawFrame) || *ef)
    {
        return false;
    }
    *data = rawFrame & AS5047P_FRAME_DATA_MASK;
    return true;
}

#define AS5047P_DIAAGC_MAGL (1u << 11)
#define AS5047P_DIAAGC_MAGH (1u << 10)
#define AS5047P_DIAAGC_COF  (1u << 9)
#define AS5047P_DIAAGC_LF   (1u << 8)
#define AS5047P_DIAAGC_AGC  0x00FFu

EncoderAngle_Diag EncoderAngle_ParseDiag(uint16_t diaagcData)
{
    EncoderAngle_Diag diag;
    diag.agc = (uint8_t)(diaagcData & AS5047P_DIAAGC_AGC);
    diag.magLow = (diaagcData & AS5047P_DIAAGC_MAGL) != 0u;
    diag.magHigh = (diaagcData & AS5047P_DIAAGC_MAGH) != 0u;
    diag.cordicOverflow = (diaagcData & AS5047P_DIAAGC_COF) != 0u;
    diag.offsetLoopReady = (diaagcData & AS5047P_DIAAGC_LF) != 0u;
    return diag;
}

bool EncoderAngle_DiagSignalOk(const EncoderAngle_Diag* diag)
{
    return diag->offsetLoopReady && !diag->magLow && !diag->magHigh && !diag->cordicOverflow;
}

uint8_t EncoderAngle_BurstToAngle(const uint16_t* frames, uint8_t n, float* angle_rad,
                                  bool* lastEf)
{
    uint16_t good[ENCODER_ANGLE_BURST_MAX];
    uint8_t goodCount = 0u;
    for (uint8_t i = 0u; i < n && i < ENCODER_ANGLE_BURST_MAX; i++)
    {
        uint16_t raw;
        if (EncoderAngle_DecodeRegister(frames[i], &raw, lastEf))
        {
            good[goodCount++] = raw;
        }
    }
    if (goodCount == 0u)
    {
        return 0u;
    }
    *angle_rad = EncoderAngle_RawToAngle(EncoderAngle_AverageRaw(good, goodCount));
    return goodCount;
}

void EncoderAngle_RunStateInit(EncoderAngle_RunState* state)
{
    state->lastAngleRad = 0.0f;
    state->velocityStage1RadPerSec = 0.0f;
    state->velocityRadPerSec = 0.0f;
    state->histHead = 0u;
    state->histCount = 0u;
    state->lpfPoles = ENCODER_ANGLE_RUN_VELOCITY_LPF_POLES;
    state->hasLastAngle = false;
}

void EncoderAngle_RunStateSetPoles(EncoderAngle_RunState* state, uint8_t poles)
{
    if (poles > 2u || poles == state->lpfPoles)
    {
        return;
    }
    if (poles == 2u)
    {
        state->velocityStage1RadPerSec = state->velocityRadPerSec;
    }
    state->lpfPoles = poles;
}

static void PushAngleHistory(EncoderAngle_RunState* state, float angleRad, float dtSec)
{
    uint8_t slot;
    if (state->histCount < ENCODER_ANGLE_RUN_VELOCITY_WINDOW)
    {
        slot = (uint8_t)((state->histHead + state->histCount) % ENCODER_ANGLE_RUN_VELOCITY_WINDOW);
        state->histCount++;
    }
    else
    {
        slot = state->histHead;
        state->histHead = (uint8_t)((state->histHead + 1u) % ENCODER_ANGLE_RUN_VELOCITY_WINDOW);
    }
    state->angleHistRad[slot] = angleRad;
    state->dtHistSec[slot] = dtSec;
}

static float WindowSpanSec(const EncoderAngle_RunState* state, float dtSec)
{
    float span = dtSec;
    for (uint8_t i = 1u; i < state->histCount; i++)
    {
        span += state->dtHistSec[(state->histHead + i) % ENCODER_ANGLE_RUN_VELOCITY_WINDOW];
    }
    return span;
}

void EncoderAngle_RunStateUpdate(EncoderAngle_RunState* state, float newAngleRad, float dtSec)
{
    if (!state->hasLastAngle)
    {
        state->lastAngleRad = newAngleRad;
        state->hasLastAngle = true;
        PushAngleHistory(state, newAngleRad, 0.0f);
        return;
    }

    float delta = newAngleRad - state->angleHistRad[state->histHead];
    while (delta > 3.14159265f)  { delta -= ENCODER_ANGLE_TWO_PI; }
    while (delta < -3.14159265f) { delta += ENCODER_ANGLE_TWO_PI; }

    float instVelocity = delta / WindowSpanSec(state, dtSec);
    PushAngleHistory(state, newAngleRad, dtSec);
    if (state->lpfPoles == 0u)
    {

        state->velocityStage1RadPerSec = instVelocity;
        state->velocityRadPerSec = instVelocity;
    }
    else if (state->lpfPoles == 2u)
    {
        state->velocityStage1RadPerSec += ENCODER_ANGLE_RUN_VELOCITY_LPF_ALPHA *
                                           (instVelocity - state->velocityStage1RadPerSec);
        state->velocityRadPerSec += ENCODER_ANGLE_RUN_VELOCITY_LPF_ALPHA *
                                     (state->velocityStage1RadPerSec - state->velocityRadPerSec);
    }
    else
    {
        state->velocityRadPerSec += ENCODER_ANGLE_RUN_VELOCITY_LPF_ALPHA *
                                     (instVelocity - state->velocityRadPerSec);
    }
    state->lastAngleRad = newAngleRad;
}
