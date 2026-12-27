#include "telemetry_protocol.h"

uint16_t Telemetry_Crc16(const uint8_t *data, unsigned length)
{
    uint16_t crc = 0xffffU;
    while (length-- != 0U) {
        crc ^= (uint16_t)((uint16_t)*data++ << 8);
        for (unsigned bit = 0; bit < 8; ++bit) {
            const uint16_t poly = (crc & 0x8000U) ? 0x1021U : 0U;
            crc = (uint16_t)((uint16_t)(crc << 1) ^ poly);
        }
    }
    return crc;
}

static void put16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static void put32(uint8_t *p, uint32_t v)
{
    put16(p, (uint16_t)v);
    put16(p + 2, (uint16_t)(v >> 16));
}

void Telemetry_Encode(const SensorSnapshot_t *s, uint16_t sequence,
                      uint8_t frame[TELEMETRY_FRAME_SIZE])
{
    frame[0] = 0xa5;
    frame[1] = 0x5a;
    frame[2] = TELEMETRY_VERSION;
    frame[3] = TELEMETRY_TYPE;
    put16(frame + 4, sequence);
    frame[6] = TELEMETRY_PAYLOAD_SIZE;

    uint8_t *p = frame + 7;
    put32(p, s->uptime_ms);
    put16(p + 4, s->valid);
    p[6] = s->record_switch_closed;
    p[7] = s->recording_state;
    p[8] = s->fix_quality;
    p[9] = s->satellites;
    for (unsigned i = 0; i < 3; ++i) {
        put16(p + 10 + 2 * i, (uint16_t)s->accel_mg[i]);
        put16(p + 16 + 2 * i, (uint16_t)s->gyro_deci_dps[i]);
        put16(p + 24 + 2 * i, (uint16_t)s->mag_deci_ut[i]);
    }
    put16(p + 22, (uint16_t)s->imu_centi_c);
    put32(p + 30, s->ms5607_pa);
    put16(p + 34, (uint16_t)s->ms5607_centi_c);
    put32(p + 36, s->lps28_pa);
    put16(p + 40, (uint16_t)s->lps28_centi_c);
    put32(p + 42, (uint32_t)s->latitude_e7);
    put32(p + 46, (uint32_t)s->longitude_e7);
    put32(p + 50, (uint32_t)s->gps_altitude_cm);
    put16(p + 54, s->gps_speed_cm_s);
    put16(p + 56, s->mic_rms_pcm);
    put16(p + 58, s->mic_peak_pcm);
    put32(p + 60, s->radio_dropped);
    put16(p + TELEMETRY_PAYLOAD_SIZE,
          Telemetry_Crc16(frame + 2, TELEMETRY_PAYLOAD_SIZE + 5));
}
