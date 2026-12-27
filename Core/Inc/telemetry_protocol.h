#ifndef TELEMETRY_PROTOCOL_H
#define TELEMETRY_PROTOCOL_H

#include "sensor_data.h"

enum { TELEMETRY_VERSION = 2, TELEMETRY_TYPE = 1,
       TELEMETRY_PAYLOAD_SIZE = 64, TELEMETRY_FRAME_SIZE = 73 };

uint16_t Telemetry_Crc16(const uint8_t *data, unsigned length);
void Telemetry_Encode(const SensorSnapshot_t *s, uint16_t sequence,
                      uint8_t frame[TELEMETRY_FRAME_SIZE]);

#endif
