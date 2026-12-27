#include "gps_m9n.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define GPS_RX_SIZE          4096u
#define GPS_RX_MASK          (GPS_RX_SIZE - 1u)
#define GPS_LINE_SIZE        160u
#define GPS_DATA_TIMEOUT_MS  6000u

static UART_HandleTypeDef *gps_uart;
static uint8_t rx_byte;

static uint8_t rx_buffer[GPS_RX_SIZE];
static volatile uint16_t rx_head;
static volatile uint16_t rx_tail;

static char line[GPS_LINE_SIZE];
static uint16_t line_length;

static GPS_Data_t gps_data;
static GPS_Diagnostics_t gps_diagnostics;
static uint8_t position_raw_valid;
static uint8_t speed_raw_valid;
static uint8_t altitude_raw_valid;
static uint32_t position_tick;
static uint32_t speed_tick;
static uint32_t altitude_tick;

/* UBX-CFG-RST: clear navigation backup data and perform a controlled
 * software reset. navBbrMask=0xFFFF, resetMode=0x02 (controlled reset). */
static const uint8_t ubx_cold_start[] = {
    0xB5U, 0x62U, 0x06U, 0x04U, 0x04U, 0x00U,
    0xFFU, 0xFFU, 0x02U, 0x00U, 0x0EU, 0x61U
};

static int hex_nibble(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

static int is_sentence(const char *id, const char *suffix)
{
    size_t length = strlen(id);

    return length >= 5 &&
           strcmp(id + length - 3, suffix) == 0;
}

static int parse_coordinate(const char *value,
                            const char *hemisphere,
                            uint8_t is_latitude,
                            double *degrees_out)
{
    if (value[0] < '0' || value[0] > '9' ||
        hemisphere[0] == '\0' || hemisphere[1] != '\0') {
        return 0;
    }

    if (is_latitude) {
        if (hemisphere[0] != 'N' && hemisphere[0] != 'S') return 0;
    } else {
        if (hemisphere[0] != 'E' && hemisphere[0] != 'W') return 0;
    }

    char *end;
    double raw = strtod(value, &end);
    if (*end != '\0' || !isfinite(raw) || raw < 0 || raw >= 18100) return 0;
    int degrees = (int)(raw / 100.0);
    double minutes = raw - degrees * 100.0;
    int max_degrees = is_latitude ? 90 : 180;

    if (minutes < 0.0f || minutes >= 60.0f ||
        degrees > max_degrees ||
        (degrees == max_degrees && minutes > 0.0f)) {
        return 0;
    }

    double result = degrees + minutes / 60.0;
    if (hemisphere[0] == 'S' || hemisphere[0] == 'W') {
        result = -result;
    }

    *degrees_out = result;
    return 1;
}

static void parse_sentence(char *sentence)
{
    if (sentence[0] != '$') return;

    char *star = strchr(sentence, '*');
    if (star == NULL || star[1] == '\0' || star[2] == '\0') return;

    int high = hex_nibble(star[1]);
    int low = hex_nibble(star[2]);
    if (high < 0 || low < 0) return;

    uint8_t checksum = 0;
    for (char *p = sentence + 1; p < star; ++p) {
        checksum ^= (uint8_t)*p;
    }

    if (checksum != (uint8_t)((high << 4) | low)) {
        gps_diagnostics.checksum_errors++;
        return;
    }

    gps_diagnostics.nmea_sentences++;

    *star = '\0';

    char *field[20];
    uint8_t field_count = 1;
    field[0] = sentence + 1;

    for (char *p = sentence + 1; *p != '\0'; ++p) {
        if (*p == ',') {
            *p = '\0';

            if (field_count >= 20) return;
            field[field_count++] = p + 1;
        }
    }

    if (is_sentence(field[0], "GGA") && field_count >= 10) {
        gps_diagnostics.gga_sentences++;
        int quality = atoi(field[6]);
        int satellites = atoi(field[7]);

        gps_data.fix_quality = (quality > 0 && quality <= 255)
                             ? (uint8_t)quality : 0;
        gps_data.satellites = (satellites > 0 && satellites <= 255)
                            ? (uint8_t)satellites : 0;
        gps_diagnostics.last_gga_fix_quality = gps_data.fix_quality;
        gps_diagnostics.last_gga_satellites = gps_data.satellites;

        altitude_raw_valid = 0;
        if (gps_data.fix_quality == 0) {
            position_raw_valid = 0;
            return;
        }

        double latitude;
        double longitude;

        if (!parse_coordinate(field[2], field[3], 1, &latitude) ||
            !parse_coordinate(field[4], field[5], 0, &longitude)) {
            position_raw_valid = 0;
            return;
        }

        gps_data.latitude_deg = latitude;
        gps_data.longitude_deg = longitude;
        position_raw_valid = 1;
        position_tick = HAL_GetTick();
        char *end;
        double altitude = strtod(field[9], &end);
        if (end != field[9] && *end == '\0' && isfinite(altitude) &&
            altitude >= -20000 && altitude <= 100000 &&
            field_count >= 11 && strcmp(field[10], "M") == 0) {
            gps_data.altitude_m = (float)altitude;
            altitude_raw_valid = 1;
            altitude_tick = position_tick;
        }
    } else if (is_sentence(field[0], "RMC") && field_count >= 8) {
        gps_diagnostics.rmc_sentences++;
        gps_diagnostics.last_rmc_active = (field[2][0] == 'A') ? 1U : 0U;
        if (field[2][0] != 'A') {
            position_raw_valid = 0;
            speed_raw_valid = 0;
            altitude_raw_valid = 0;
            return;
        }

        double latitude;
        double longitude;

        if (!parse_coordinate(field[3], field[4], 1, &latitude) ||
            !parse_coordinate(field[5], field[6], 0, &longitude)) {
            position_raw_valid = 0;
            speed_raw_valid = 0;
            return;
        }

        gps_data.latitude_deg = latitude;
        gps_data.longitude_deg = longitude;
        position_raw_valid = 1;
        position_tick = HAL_GetTick();

        char *end;
        double knots = strtod(field[7], &end);
        if (end != field[7] && *end == '\0' && isfinite(knots) && knots >= 0) {
            gps_data.speed_kmh = (float)(knots * 1.852);
            speed_raw_valid = 1;
            speed_tick = HAL_GetTick();
        } else {
            speed_raw_valid = 0;
        }
    }
}

static void feed_byte(uint8_t byte)
{
    if (byte == '$') {
        line_length = 0;
        line[line_length++] = '$';
        return;
    }

    if (line_length == 0 || byte == '\r') return;

    if (byte == '\n') {
        line[line_length] = '\0';
        parse_sentence(line);
        line_length = 0;
        return;
    }

    if (line_length < GPS_LINE_SIZE - 1u) {
        line[line_length++] = (char)byte;
    } else {
        line_length = 0;
    }
}

HAL_StatusTypeDef GPS_Init(UART_HandleTypeDef *huart)
{
    if (huart == NULL) return HAL_ERROR;

    gps_uart = huart;
    rx_head = 0;
    rx_tail = 0;
    line_length = 0;
    position_raw_valid = 0;
    speed_raw_valid = 0;
    altitude_raw_valid = 0;
    memset(&gps_data, 0, sizeof(gps_data));
    memset(&gps_diagnostics, 0, sizeof(gps_diagnostics));

    return HAL_UART_Receive_IT(gps_uart, &rx_byte, 1);
}

HAL_StatusTypeDef GPS_RequestColdStart(void)
{
    HAL_StatusTypeDef status;

    if (gps_uart == NULL) return HAL_ERROR;

    /* USART2 must be wired to both GPS TXD and GPS RXD for this command. */
    status = HAL_UART_Transmit(gps_uart, (uint8_t *)ubx_cold_start,
                               (uint16_t)sizeof(ubx_cold_start), 100U);
    if (status != HAL_OK) return status;

    /* Invalidate the previous fix immediately; new NMEA data will repopulate
     * the fields after the receiver restarts and acquires a new position. */
    __disable_irq();
    position_raw_valid = 0U;
    speed_raw_valid = 0U;
    altitude_raw_valid = 0U;
    gps_data.position_valid = 0U;
    gps_data.speed_valid = 0U;
    gps_data.fix_quality = 0U;
    gps_data.satellites = 0U;
    rx_tail = rx_head;
    line_length = 0U;
    __enable_irq();

    return HAL_OK;
}

void GPS_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != gps_uart) return;

    uint16_t next = (uint16_t)((rx_head + 1u) & GPS_RX_MASK);

    if (next != rx_tail) {
        rx_buffer[rx_head] = rx_byte;
        rx_head = next;
    } else {
        gps_diagnostics.rx_overruns++;
    }

    gps_diagnostics.rx_bytes++;

    (void)HAL_UART_Receive_IT(gps_uart, &rx_byte, 1);
}

void GPS_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == gps_uart && huart->RxState == HAL_UART_STATE_READY) {
        (void)HAL_UART_Receive_IT(gps_uart, &rx_byte, 1);
    }
}

void GPS_Poll(void)
{
    while (rx_tail != rx_head) {
        uint8_t byte = rx_buffer[rx_tail];
        rx_tail = (uint16_t)((rx_tail + 1u) & GPS_RX_MASK);
        feed_byte(byte);
    }
}

uint8_t GPS_GetData(GPS_Data_t *out)
{
    if (out == NULL) return 0;

    *out = gps_data;

    uint32_t now = HAL_GetTick();
    out->position_valid =
        position_raw_valid &&
        ((uint32_t)(now - position_tick) <= GPS_DATA_TIMEOUT_MS);

    out->speed_valid =
        speed_raw_valid &&
        ((uint32_t)(now - speed_tick) <= GPS_DATA_TIMEOUT_MS);
    out->altitude_valid = out->position_valid && altitude_raw_valid &&
        ((uint32_t)(now - altitude_tick) <= GPS_DATA_TIMEOUT_MS);
    out->position_ms = position_tick;
    out->altitude_ms = altitude_tick;
    out->speed_ms = speed_tick;

    return out->position_valid;
}

void GPS_GetDiagnostics(GPS_Diagnostics_t *out)
{
    if (out == NULL) return;

    __disable_irq();
    *out = gps_diagnostics;
    __enable_irq();
}
