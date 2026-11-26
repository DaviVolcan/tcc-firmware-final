#include "telemetry.h"

#include <string.h>

#include "rtt_transport.h"

#ifndef TELEMETRY_DECIMATION
#define TELEMETRY_DECIMATION 1
#endif

static uint32_t decimationCount;

void Telemetry_Init(void)
{

}

static void Telemetry_PackFloat32LE(uint8_t* buf, float v)
{
    uint32_t bits;
    memcpy(&bits, &v, sizeof(bits));
    buf[0] = (uint8_t)(bits & 0xFFu);
    buf[1] = (uint8_t)((bits >> 8) & 0xFFu);
    buf[2] = (uint8_t)((bits >> 16) & 0xFFu);
    buf[3] = (uint8_t)((bits >> 24) & 0xFFu);
}

static void Telemetry_PackUint16LE(uint8_t* buf, uint16_t v)
{
    buf[0] = (uint8_t)(v & 0xFFu);
    buf[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static void Telemetry_PackUint32LE(uint8_t* buf, uint32_t v)
{
    buf[0] = (uint8_t)(v & 0xFFu);
    buf[1] = (uint8_t)((v >> 8) & 0xFFu);
    buf[2] = (uint8_t)((v >> 16) & 0xFFu);
    buf[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static void Telemetry_BuildRttRecord(uint8_t* frame, const Telemetry_Signals* sig, uint32_t seq,
                                     uint32_t magic)
{
    Telemetry_PackUint32LE(&frame[0], magic);
    Telemetry_PackUint32LE(&frame[4], seq);
    Telemetry_PackFloat32LE(&frame[8], sig->ib);
    Telemetry_PackFloat32LE(&frame[12], sig->ic);
    Telemetry_PackFloat32LE(&frame[16], sig->vbus);
    Telemetry_PackFloat32LE(&frame[20], sig->encAngle);
    Telemetry_PackFloat32LE(&frame[24], sig->dutyA);
    Telemetry_PackFloat32LE(&frame[28], sig->dutyB);
    Telemetry_PackFloat32LE(&frame[32], sig->dutyC);
    Telemetry_PackFloat32LE(&frame[36], sig->voltA);
    Telemetry_PackFloat32LE(&frame[40], sig->voltB);
    Telemetry_PackFloat32LE(&frame[44], sig->voltC);
    Telemetry_PackFloat32LE(&frame[48], sig->m0Temp);
    Telemetry_PackFloat32LE(&frame[52], sig->auxTemp);
    frame[56] = sig->state;
    frame[57] = sig->faultCause;
    frame[58] = sig->encEf;
    Telemetry_PackUint16LE(&frame[59], sig->fault_sr1);
    Telemetry_PackUint32LE(&frame[61], sig->fault_cnt);
    Telemetry_PackUint32LE(&frame[65], sig->encErrCount);
    Telemetry_PackFloat32LE(&frame[69], sig->thetaCmdRad);
    Telemetry_PackFloat32LE(&frame[73], sig->thetaEncElecRad);
    Telemetry_PackFloat32LE(&frame[77], sig->fromMeasurementAlpha);
    Telemetry_PackFloat32LE(&frame[81], sig->fromMeasurementBeta);
    Telemetry_PackFloat32LE(&frame[85], sig->commandedAlpha);
    Telemetry_PackFloat32LE(&frame[89], sig->commandedBeta);
    Telemetry_PackFloat32LE(&frame[93], sig->measuredD);
    Telemetry_PackFloat32LE(&frame[97], sig->measuredQ);
    Telemetry_PackFloat32LE(&frame[101], sig->idRef);
    Telemetry_PackFloat32LE(&frame[105], sig->iqRef);
    Telemetry_PackFloat32LE(&frame[109], sig->vd);
    Telemetry_PackFloat32LE(&frame[113], sig->vq);
    Telemetry_PackFloat32LE(&frame[117], sig->omegaE);
    frame[121] = sig->saturated;
    Telemetry_PackFloat32LE(&frame[122], sig->brakeDuty);
    Telemetry_PackFloat32LE(&frame[126], sig->omegaRef);
    Telemetry_PackUint16LE(&frame[130], sig->runNumber);
    frame[132] = sig->controller;
}

void Telemetry_Sample(const Telemetry_Signals* sig, uint32_t seq, bool isDump)
{
    if (!isDump)
    {
        if (++decimationCount < TELEMETRY_DECIMATION)
        {
            return;
        }
        decimationCount = 0;
    }

    uint8_t frame[TELEMETRY_RECORD_SIZE];
    Telemetry_BuildRttRecord(frame, sig, seq, isDump ? TELEMETRY_DUMP_MAGIC : TELEMETRY_MAGIC);
    (void)RttTransport_Send(frame, sizeof(frame));
}
