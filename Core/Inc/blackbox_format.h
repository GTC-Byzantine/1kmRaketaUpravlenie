#ifndef BLACKBOX_FORMAT_H
#define BLACKBOX_FORMAT_H

#include "sensor_data.h"
#include "telemetry_protocol.h"

#include <stdbool.h>
#include <stdint.h>

enum {
    BLACKBOX_HEADER_SIZE    = 16,
    BLACKBOX_FORMAT_VERSION = 1,
    BLACKBOX_RECORD_SIZE    = TELEMETRY_FRAME_SIZE,
    BLACKBOX_QUEUE_CAPACITY = 64,
    BLACKBOX_WRITE_BATCH    = 7,
    BLACKBOX_FLAG_PAIRED_WAV = 1U << 0
};

typedef struct {
    uint8_t slots[BLACKBOX_QUEUE_CAPACITY][BLACKBOX_RECORD_SIZE];
    uint32_t head;
    uint32_t tail;
    uint32_t dropped;
    uint16_t next_seq;
} BlackboxQueue_t;

void Blackbox_Header(uint8_t out[BLACKBOX_HEADER_SIZE],
                     uint16_t period_ms, uint16_t flags,
                     uint32_t start_uptime_ms);

void BlackboxQueue_Reset(BlackboxQueue_t *q);
bool BlackboxQueue_Push(BlackboxQueue_t *q, const SensorSnapshot_t *snapshot);
unsigned BlackboxQueue_Count(const BlackboxQueue_t *q);
unsigned BlackboxQueue_PopChunk(BlackboxQueue_t *q, uint8_t *out,
                                unsigned max_records);

#endif
