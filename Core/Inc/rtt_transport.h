
#ifndef RTT_TRANSPORT_H
#define RTT_TRANSPORT_H

#include <stdbool.h>
#include <stdint.h>

#ifndef RTT_TRANSPORT_CHANNEL
#define RTT_TRANSPORT_CHANNEL 2u
#endif

#ifndef RTT_TRANSPORT_BUFFER_SIZE
#define RTT_TRANSPORT_BUFFER_SIZE 8192u
#endif

void RttTransport_Init(void);

bool RttTransport_Send(const uint8_t* data, uint16_t len);

#endif
