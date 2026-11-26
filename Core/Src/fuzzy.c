

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize("O2")
#endif

#include "fuzzy.h"

#include "fuzzy_table.h"

static float Sat1(float x)
{
    return x > 1.0f ? 1.0f : (x < -1.0f ? -1.0f : x);
}

static float Min(float a, float b)
{
    return a < b ? a : b;
}

static float Max(float a, float b)
{
    return a > b ? a : b;
}

static int SatIndex(int k)
{
    return k < 0 ? 0 : (k > 6 ? 6 : k);
}

float Fuzzy_Infer(float en, float den)
{
    float p = (Sat1(en) + 1.0f) * 3.0f;
    float q = (Sat1(den) + 1.0f) * 3.0f;
    int i = (int)p;
    int j = (int)q;
    if (i > 5) i = 5;
    if (j > 5) j = 5;
    float a = p - (float)i;
    float b = q - (float)j;

    float strength[3] = {
        Min(1.0f - a, 1.0f - b),
        Max(Min(1.0f - a, b), Min(a, 1.0f - b)),
        Min(a, b),
    };
    int first = i + j - 3;
    int index[3] = {SatIndex(first), SatIndex(first + 1), SatIndex(first + 2)};
    if (index[0] == index[1])
    {
        strength[1] = Max(strength[0], strength[1]);
        strength[0] = 0.0f;
    }
    if (index[1] == index[2])
    {
        strength[2] = Max(strength[1], strength[2]);
        strength[1] = 0.0f;
    }

    float area = 0.0f;
    float moment = 0.0f;
    int previous = -2;
    float previousHeight = 0.0f;
    for (int n = 0; n < 3; n++)
    {
        float h = strength[n];
        if (h <= 0.0f) continue;
        float c = (float)(index[n] - 3) * (1.0f / 3.0f);

        float ar = h * (2.0f - h);
        if (index[n] == 0 || index[n] == 6)
        {
            ar *= 0.5f;
            float inward = (1.0f / 3.0f) * h * (0.5f - 0.5f * h + h * h * (1.0f / 6.0f));
            moment += c * ar + (index[n] == 0 ? inward : -inward);
        }
        else
        {
            moment += c * ar;
        }
        area += ar;

        if (index[n] == previous + 1)
        {
            float m = Min(Min(h, previousHeight), 0.5f);
            float overlap = m * (1.0f - m);
            area -= overlap;
            moment -= (c - 1.0f / 6.0f) * overlap;
        }
        previous = index[n];
        previousHeight = h;
    }

    return moment / area;
}

float Fuzzy_InferTable(float en, float den)
{
    const float scale = 0.5f * (float)(FUZZY_TABLE_N - 1);
    float fa = (Sat1(en) + 1.0f) * scale;
    float fb = (Sat1(den) + 1.0f) * scale;
    int i = (int)fa;
    int j = (int)fb;
    if (i > FUZZY_TABLE_N - 2)
    {
        i = FUZZY_TABLE_N - 2;
    }
    if (j > FUZZY_TABLE_N - 2)
    {
        j = FUZZY_TABLE_N - 2;
    }
    float u = fa - (float)i;
    float v = fb - (float)j;
    const float* row0 = &FuzzyTable_Values[i * FUZZY_TABLE_N + j];
    const float* row1 = row0 + FUZZY_TABLE_N;
    return (1.0f - u) * ((1.0f - v) * row0[0] + v * row0[1]) + u * ((1.0f - v) * row1[0] + v * row1[1]);
}

void FuzzyPi_Init(FuzzyPi_State* fz, float ge, float gde, float gu)
{
    fz->ge = ge;
    fz->gde = gde;
    fz->gu = gu;
    FuzzyPi_Reset(fz);
}

void FuzzyPi_Reset(FuzzyPi_State* fz)
{
    fz->ePrev = 0.0f;
    fz->havePrev = false;
    fz->out = 0.0f;
}

float FuzzyPi_Update(FuzzyPi_State* fz, float error, float outMin, float outMax)
{
    float de = fz->havePrev ? error - fz->ePrev : 0.0f;
    fz->ePrev = error;
    fz->havePrev = true;
    float out = fz->out + fz->gu * Fuzzy_Infer(fz->ge * error, fz->gde * de);
    out = out > outMax ? outMax : (out < outMin ? outMin : out);
    fz->out = out;
    return out;
}
