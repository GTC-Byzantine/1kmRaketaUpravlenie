#ifndef GPS_M9N_H
#define GPS_M9N_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

typedef struct {
    double latitude_deg;
    double longitude_deg;
    float altitude_m;
    float speed_kmh;

    uint8_t fix_quality;
    uint8_t satellites;
    uint8_t position_valid;
    uint8_t speed_valid;
    uint8_t altitude_valid;
    uint32_t position_ms, altitude_ms, speed_ms;
} GPS_Data_t;

/* Diagnostic counters are useful for separating a GNSS no-fix condition from
 * a UART wiring, baud-rate, or parser problem. */
typedef struct {
    uint32_t rx_bytes;
    uint32_t rx_overruns;
    uint32_t nmea_sentences;
    uint32_t checksum_errors;
    uint32_t gga_sentences;
    uint32_t rmc_sentences;
    uint8_t last_gga_fix_quality;
    uint8_t last_gga_satellites;
    uint8_t last_rmc_active;
} GPS_Diagnostics_t;

HAL_StatusTypeDef GPS_Init(UART_HandleTypeDef *huart);
HAL_StatusTypeDef GPS_RequestColdStart(void);
void GPS_RxCpltCallback(UART_HandleTypeDef *huart);
void GPS_ErrorCallback(UART_HandleTypeDef *huart);
void GPS_Poll(void);
uint8_t GPS_GetData(GPS_Data_t *out);
void GPS_GetDiagnostics(GPS_Diagnostics_t *out);

#endif
