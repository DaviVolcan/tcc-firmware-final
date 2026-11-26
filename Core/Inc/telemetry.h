#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stdbool.h>
#include <stdint.h>

#define TELEMETRY_RECORD_VERSION 9u
#define TELEMETRY_MAGIC          (0xC3A55A00u | TELEMETRY_RECORD_VERSION)

#define TELEMETRY_DUMP_FLAG  0x80u
#define TELEMETRY_DUMP_MAGIC (TELEMETRY_MAGIC | TELEMETRY_DUMP_FLAG)

#define TELEMETRY_RECORD_SIZE 133u

typedef struct
{
    float ib;
    float ic;
    float vbus;
    float m0Temp;
    float auxTemp;
    uint8_t  state;
    uint8_t  faultCause;
    uint16_t fault_sr1;
    uint32_t fault_cnt;
    float    encAngle;
    uint8_t  encEf;
    uint32_t encErrCount;

    float dutyA;
    float dutyB;
    float dutyC;
    float voltA;
    float voltB;
    float voltC;

    float thetaCmdRad;
    float thetaEncElecRad;

    float fromMeasurementAlpha;
    float fromMeasurementBeta;
    float commandedAlpha;
    float commandedBeta;
    float measuredD;
    float measuredQ;

    float idRef;
    float iqRef;
    float vd;
    float vq;
    float omegaE;
    uint8_t saturated;

    float brakeDuty;

    float omegaRef;
    uint16_t runNumber;
    uint8_t controller;

} Telemetry_Signals;

void Telemetry_Init(void);

void Telemetry_Sample(const Telemetry_Signals* sig, uint32_t seq, bool isDump);

#endif
