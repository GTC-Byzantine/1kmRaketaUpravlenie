#include "blackbox_format.h"
#include "telemetry_protocol.h"
#include "wav_format.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static void test_telemetry(void)
{
    const SensorSnapshot_t input = {
        .uptime_ms = 0x12345678, .valid = 0xff,
        .record_switch_closed = 1, .recording_state = RECORD_ACTIVE,
        .fix_quality = 2, .satellites = 12,
        .accel_mg = {-1000, 2, 3}, .gyro_deci_dps = {4, -5, 6},
        .imu_centi_c = -100, .mag_deci_ut = {7, 8, -9},
        .ms5607_pa = 100000, .ms5607_centi_c = 2000,
        .lps28_pa = 100001, .lps28_centi_c = 2001,
        .latitude_e7 = -10000000, .longitude_e7 = 20000000,
        .gps_altitude_cm = -250, .gps_speed_cm_s = 42,
        .mic_rms_pcm = 123, .mic_peak_pcm = 32768, .radio_dropped = 3
    };
    const uint8_t expected[] = {
        0xa5, 0x5a, 2, 1, 0x34, 0x12, 64,
        0x78, 0x56, 0x34, 0x12, 0xff, 0, 1, 1, 2, 12,
        0x18, 0xfc, 2, 0, 3, 0, 4, 0, 0xfb, 0xff, 6, 0,
        0x9c, 0xff, 7, 0, 8, 0, 0xf7, 0xff,
        0xa0, 0x86, 1, 0, 0xd0, 7, 0xa1, 0x86, 1, 0, 0xd1, 7,
        0x80, 0x69, 0x67, 0xff, 0x00, 0x2d, 0x31, 0x01,
        0x06, 0xff, 0xff, 0xff, 42, 0, 123, 0, 0, 0x80, 3, 0, 0, 0
    };
    uint8_t frame[TELEMETRY_FRAME_SIZE];
    Telemetry_Encode(&input, 0x1234, frame);
    assert(sizeof frame == sizeof expected + 2);
    assert(memcmp(frame, expected, sizeof expected) == 0);
    assert(Telemetry_Crc16((const uint8_t *)"123456789", 9) == 0x29b1);
    uint16_t crc = (uint16_t)(frame[71] | frame[72] << 8);
    assert(crc == Telemetry_Crc16(expected + 2, sizeof expected - 2));
    frame[10] ^= 1;
    assert(crc != Telemetry_Crc16(frame + 2, 69));
}

static void test_wav(void)
{
    const uint8_t expected[] = {
        'R','I','F','F', 0x24, 2, 0, 0, 'W','A','V','E',
        'f','m','t',' ', 16, 0, 0, 0, 1, 0, 1, 0,
        0x80, 0x3e, 0, 0, 0, 0x7d, 0, 0, 2, 0, 16, 0,
        'd','a','t','a', 0, 2, 0, 0
    };
    uint8_t header[WAV_HEADER_SIZE];
    Wav_Header(header, 16000, 512);
    assert(sizeof header == sizeof expected);
    assert(memcmp(header, expected, sizeof expected) == 0);
}

static void test_blackbox(const char *sample_path)
{
    const uint8_t expected_hdr[BLACKBOX_HEADER_SIZE] = {
        'R','K','L','G',
        1, 2,
        73, 0,
        20, 0,
        1, 0,
        0x10, 0x27, 0x00, 0x00
    };
    uint8_t hdr[BLACKBOX_HEADER_SIZE];
    Blackbox_Header(hdr, 20, BLACKBOX_FLAG_PAIRED_WAV, 10000U);
    assert(memcmp(hdr, expected_hdr, sizeof hdr) == 0);

    BlackboxQueue_t q;
    BlackboxQueue_Reset(&q);
    assert(BlackboxQueue_Count(&q) == 0U);

    SensorSnapshot_t s = {0};
    s.valid = SENSOR_IMU | SENSOR_MS5607 | SENSOR_LPS28 | SENSOR_GPS_POSITION;
    s.record_switch_closed = 1;
    s.recording_state = RECORD_ACTIVE;
    s.accel_mg[2] = 1000;
    s.ms5607_pa = 100470;
    s.ms5607_centi_c = 2150;
    s.lps28_pa = 100465;
    s.lps28_centi_c = 2160;
    s.latitude_e7 = 457413560;
    s.longitude_e7 = 1266298000;
    s.gps_altitude_cm = 13980;
    s.satellites = 12;
    s.fix_quality = 1;

    /* Fill past capacity to verify overflow accounting. */
    for (unsigned i = 0; i < BLACKBOX_QUEUE_CAPACITY + 5U; ++i) {
        s.uptime_ms = 10000U + i * 20U;
        bool pushed = BlackboxQueue_Push(&q, &s);
        assert(pushed == (i < BLACKBOX_QUEUE_CAPACITY));
    }
    assert(BlackboxQueue_Count(&q) == BLACKBOX_QUEUE_CAPACITY);
    assert(q.dropped == 5U);

    /* Pop in 7-frame batches, verifying seq monotonicity and CRC16. */
    uint8_t chunk[BLACKBOX_WRITE_BATCH * BLACKBOX_RECORD_SIZE];
    unsigned total = 0;
    FILE *fp = sample_path ? fopen(sample_path, "wb") : NULL;
    if (fp) {
        assert(fwrite(hdr, 1, sizeof hdr, fp) == sizeof hdr);
    }
    while (BlackboxQueue_Count(&q) > 0U) {
        unsigned n = BlackboxQueue_PopChunk(&q, chunk, BLACKBOX_WRITE_BATCH);
        assert(n > 0U && n <= BLACKBOX_WRITE_BATCH);
        for (unsigned j = 0; j < n; ++j) {
            const uint8_t *f = chunk + j * BLACKBOX_RECORD_SIZE;
            assert(f[0] == 0xa5 && f[1] == 0x5a && f[2] == 2 && f[3] == 1 && f[6] == 64);
            uint16_t seq = (uint16_t)(f[4] | ((uint16_t)f[5] << 8));
            uint16_t crc = (uint16_t)(f[71] | ((uint16_t)f[72] << 8));
            assert(seq == total);
            assert(crc == Telemetry_Crc16(f + 2, 69));
            ++total;
        }
        if (fp) {
            assert(fwrite(chunk, 1, n * BLACKBOX_RECORD_SIZE, fp) == n * BLACKBOX_RECORD_SIZE);
        }
    }
    assert(total == BLACKBOX_QUEUE_CAPACITY);

    /* Verify wrap-around pushes still advance sequence cleanly (past the 5 dropped). */
    s.uptime_ms = 20000U;
    assert(BlackboxQueue_Push(&q, &s));
    unsigned n = BlackboxQueue_PopChunk(&q, chunk, BLACKBOX_WRITE_BATCH);
    assert(n == 1U);
    uint16_t wrap_seq = (uint16_t)(chunk[4] | ((uint16_t)chunk[5] << 8));
    assert(wrap_seq == BLACKBOX_QUEUE_CAPACITY + 5U);
    if (fp) {
        assert(fwrite(chunk, 1, BLACKBOX_RECORD_SIZE, fp) == BLACKBOX_RECORD_SIZE);
        /* Append a simulated 19-byte truncated tail (power-loss scenario). */
        assert(fwrite(chunk, 1, 19, fp) == 19);
        fclose(fp);
    }
}

int main(int argc, char **argv)
{
    const char *sample = (argc >= 3 && strcmp(argv[1], "--emit-sample") == 0)
                         ? argv[2] : NULL;
    test_telemetry();
    test_wav();
    test_blackbox(sample);
    puts("Telemetry, WAV, and Blackbox format tests passed.");
    return 0;
}
