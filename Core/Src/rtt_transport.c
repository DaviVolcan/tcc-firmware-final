#include "rtt_transport.h"

#include "SEGGER_RTT.h"

_Static_assert(RTT_TRANSPORT_CHANNEL < SEGGER_RTT_MAX_NUM_UP_BUFFERS,
               "RTT_TRANSPORT_CHANNEL fora do numero de up-buffers configurado");

static uint8_t rttUpBuffer[RTT_TRANSPORT_BUFFER_SIZE];

void RttTransport_Init(void)
{
    SEGGER_RTT_ConfigUpBuffer(RTT_TRANSPORT_CHANNEL, "TelemetryBin", rttUpBuffer,
                               sizeof(rttUpBuffer), SEGGER_RTT_MODE_NO_BLOCK_SKIP);
}

bool RttTransport_Send(const uint8_t* data, uint16_t len)
{
    return SEGGER_RTT_Write(RTT_TRANSPORT_CHANNEL, data, len) == len;
}
