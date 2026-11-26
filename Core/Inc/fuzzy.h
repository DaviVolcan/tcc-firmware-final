

#ifndef FUZZY_H
#define FUZZY_H

#include <stdbool.h>

float Fuzzy_Infer(float en, float den);

float Fuzzy_InferTable(float en, float den);

typedef struct
{
    float ge;
    float gde;
    float gu;
    float ePrev;
    bool havePrev;
    float out;
} FuzzyPi_State;

void FuzzyPi_Init(FuzzyPi_State* fz, float ge, float gde, float gu);

void FuzzyPi_Reset(FuzzyPi_State* fz);

float FuzzyPi_Update(FuzzyPi_State* fz, float error, float outMin, float outMax);

#endif
