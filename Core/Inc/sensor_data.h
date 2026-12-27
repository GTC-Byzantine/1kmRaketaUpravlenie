#ifndef SENSOR_DATA_H
#define SENSOR_DATA_H

#include <stdbool.h>
#include <stdint.h>

enum {
    SENSOR_IMU = 1U << 0,
    SENSOR_MAG = 1U << 1,
    SENSOR_MS5607 = 1U << 2,
    SENSOR_LPS28 = 1U << 3,
    SENSOR_GPS_POSITION = 1U << 4,
    SENSOR_GPS_ALTITUDE = 1U << 5,
    SENSOR_GPS_SPEED = 1U << 6,
    SENSOR_MIC = 1U << 7
};

typedef enum {
    RECORD_IDLE, RECORD_ACTIVE, RECORD_FULL, RECORD_STORAGE_ERROR,
    RECORD_MIC_ERROR
} RecordingState;

typedef struct {
    uint32_t uptime_ms;
    uint16_t valid;
    uint8_t record_switch_closed;
    uint8_t recording_state;
    uint8_t fix_quality;
    uint8_t satellites;
    int16_t accel_mg[3];
    int16_t gyro_deci_dps[3];
    int16_t imu_centi_c;
    int16_t mag_deci_ut[3];
    uint32_t ms5607_pa;
    int16_t ms5607_centi_c;
    uint32_t lps28_pa;
    int16_t lps28_centi_c;
    int32_t latitude_e7;
    int32_t longitude_e7;
    int32_t gps_altitude_cm;
    uint16_t gps_speed_cm_s;
    uint16_t mic_rms_pcm;
    uint16_t mic_peak_pcm;
    uint32_t radio_dropped;
    uint32_t imu_ms, mag_ms, ms5607_ms, lps28_ms;
    uint32_t gps_position_ms, gps_altitude_ms, gps_speed_ms, mic_ms;
    uint32_t audio_dropped_blocks;
    uint32_t blackbox_records;
    uint32_t blackbox_dropped;
    uint8_t blackbox_active;
} SensorSnapshot_t;

#endif
