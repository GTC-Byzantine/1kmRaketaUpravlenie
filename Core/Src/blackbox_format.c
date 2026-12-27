#include "blackbox_format.h"

#include <string.h>

static void le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static void le32(uint8_t *p, uint32_t v)
{
    le16(p, (uint16_t)v);
    le16(p + 2, (uint16_t)(v >> 16));
}

void Blackbox_Header(uint8_t out[BLACKBOX_HEADER_SIZE],
                     uint16_t period_ms, uint16_t flags,
                     uint32_t start_uptime_ms)
{
    out[0] = 'R';
    out[1] = 'K';
    out[2] = 'L';
    out[3] = 'G';
    out[4] = BLACKBOX_FORMAT_VERSION;
    out[5] = TELEMETRY_VERSION;
    le16(out + 6, BLACKBOX_RECORD_SIZE);
    le16(out + 8, period_ms);
    le16(out + 10, flags);
    le32(out + 12, start_uptime_ms);
}

void BlackboxQueue_Reset(BlackboxQueue_t *q)
{
    q->head = 0;
    q->tail = 0;
    q->dropped = 0;
    q->next_seq = 0;
}

unsigned BlackboxQueue_Count(const BlackboxQueue_t *q)
{
    return (unsigned)(q->head - q->tail);
}

bool BlackboxQueue_Push(BlackboxQueue_t *q, const SensorSnapshot_t *snapshot)
{
    const uint16_t seq = q->next_seq++;
    if (q->head - q->tail >= BLACKBOX_QUEUE_CAPACITY) {
        ++q->dropped;
        return false;
    }
    Telemetry_Encode(snapshot, seq,
                     q->slots[q->head % BLACKBOX_QUEUE_CAPACITY]);
    ++q->head;
    return true;
}

unsigned BlackboxQueue_PopChunk(BlackboxQueue_t *q, uint8_t *out,
                                unsigned max_records)
{
    unsigned count = 0;
    while (count < max_records && q->tail != q->head) {
        memcpy(out + count * BLACKBOX_RECORD_SIZE,
               q->slots[q->tail % BLACKBOX_QUEUE_CAPACITY],
               BLACKBOX_RECORD_SIZE);
        ++q->tail;
        ++count;
    }
    return count;
}
