#include "acquisition_app.h"
#include "acquisition_config.h"
#include "audio_recorder.h"
#include "gps_m9n.h"
#include "icm45686.h"
#include "lps28dfw.h"
#include "mmc5983ma.h"
#include "ms5611.h"
#include "telemetry_protocol.h"

typedef struct {
    uint32_t last_ms;
    uint16_t interval_ms;
    bool initialized;
} SensorPoll;

enum { RETRY_MS = 1500 };
static SensorPoll slots[] = {{0, 10, false}, {0, 100, false},
                             {0, 100, false}, {0, 50, false}};
static unsigned next_slot;
static I2C_HandleTypeDef *i2c1, *i2c2;
static UART_HandleTypeDef *gps_port, *radio_port;
static LPS28DFW_Handle_t lps;
static MS5611_Handle_t ms;
static SensorSnapshot_t data;
static SensorSnapshot_t published;
static uint32_t switch_since, last_telemetry, last_blackbox;
static bool switch_sample, switch_closed, ready;
static uint16_t sequence;
static uint8_t tx_frame[TELEMETRY_FRAME_SIZE];

static int32_t rounded(double v)
{
    return (int32_t)(v + (v >= 0 ? 0.5 : -0.5));
}

static bool initialize_sensor(unsigned index)
{
    switch (index) {
    case 0:
        return ICM45686_Init(i2c2, ICM45686_I2C_ADDRESS_SA0_LOW, 100, 16,
                             100, 2000) == HAL_OK ||
               ICM45686_Init(i2c2, ICM45686_I2C_ADDRESS_SA0_HIGH, 100, 16,
                             100, 2000) == HAL_OK;
    case 1:
        return MMC5983MA_Init(i2c1) == HAL_OK;
    case 2:
        return MS5611_Init(&ms, i2c1, MS5611_I2C_ADDR_CSB_HIGH,
                           MS5611_OSR_1024) == HAL_OK ||
               MS5611_Init(&ms, i2c1, MS5611_I2C_ADDR_CSB_LOW,
                           MS5611_OSR_1024) == HAL_OK;
    default:
        return LPS28DFW_Init(&lps, i2c2, LPS28DFW_I2C_ADDR_SA0_LOW,
                            LPS28DFW_FS_1260_HPA, LPS28DFW_ODR_25HZ,
                            LPS28DFW_AVG_4) == HAL_OK ||
               LPS28DFW_Init(&lps, i2c2, LPS28DFW_I2C_ADDR_SA0_HIGH,
                            LPS28DFW_FS_1260_HPA, LPS28DFW_ODR_25HZ,
                            LPS28DFW_AVG_4) == HAL_OK;
    }
}

static HAL_StatusTypeDef sample_sensor(unsigned index)
{
    switch (index) {
    case 0: {
        ICM45686_Data_t v;
        HAL_StatusTypeDef result = ICM45686_ReadData(&v);
        if (result != HAL_OK) return result;
        for (unsigned axis = 0; axis < 3; ++axis) {
            data.accel_mg[axis] = (int16_t)rounded(v.accel_g[axis] * 1000.0);
            data.gyro_deci_dps[axis] = (int16_t)rounded(v.gyro_dps[axis] * 10.0);
        }
        data.imu_centi_c = (int16_t)rounded(v.temperature_c * 100.0);
        data.imu_ms = HAL_GetTick();
        return HAL_OK;
    }
    case 1: {
        MMC5983MA_Data_t v;
        HAL_StatusTypeDef result = MMC5983MA_ReadMagneticField(&v);
        if (result != HAL_OK) return result;
        data.mag_deci_ut[0] = (int16_t)rounded(v.x_uT * 10.0);
        data.mag_deci_ut[1] = (int16_t)rounded(v.y_uT * 10.0);
        data.mag_deci_ut[2] = (int16_t)rounded(v.z_uT * 10.0);
        data.mag_ms = HAL_GetTick();
        return HAL_OK;
    }
    case 2: {
        MS5611_Data_t v;
        HAL_StatusTypeDef result = MS5611_Read(&ms, &v);
        if (result != HAL_OK) return result;
        if (v.pressure_mbar_x100 <= 0 ||
            v.temperature_c_x100 < INT16_MIN || v.temperature_c_x100 > INT16_MAX) {
            return HAL_ERROR;
        }
        data.ms5607_pa = (uint32_t)v.pressure_mbar_x100;
        data.ms5607_centi_c = (int16_t)v.temperature_c_x100;
        data.ms5607_ms = HAL_GetTick();
        return HAL_OK;
    }
    default: {
        LPS28DFW_Data_t v;
        HAL_StatusTypeDef result = LPS28DFW_Read(&lps, &v);
        if (result != HAL_OK) return result;
        if (!v.pressure_data_available || !v.temperature_data_available) {
            return HAL_BUSY;
        }
        if (v.raw_pressure <= 0) return HAL_ERROR;
        data.lps28_pa = (uint32_t)rounded(v.pressure_hpa * 100.0);
        data.lps28_centi_c = v.raw_temperature;
        data.lps28_ms = HAL_GetTick();
        return HAL_OK;
    }
    }
}

static void poll_i2c(uint32_t now)
{
    for (unsigned searched = 0; searched < 4; ++searched) {
        const unsigned i = next_slot;
        next_slot = (next_slot + 1U) % 4U;
        SensorPoll *slot = &slots[i];
        const uint16_t mask = (uint16_t)(1U << i);
        if (now - slot->last_ms < (slot->initialized ? slot->interval_ms : RETRY_MS)) {
            continue;
        }
        slot->last_ms = now;
        if (!slot->initialized) {
            slot->initialized = initialize_sensor(i);
            return;
        }
        HAL_StatusTypeDef result = sample_sensor(i);
        if (result == HAL_OK) {
            data.valid |= mask;
        } else if (result != HAL_BUSY || i != 3) {
            slot->initialized = false;
            data.valid &= (uint16_t)~mask;
        }
        return;
    }
}

static void update_gps(void)
{
    GPS_Data_t v;
    GPS_Poll();
    (void)GPS_GetData(&v);
    data.valid &= (uint16_t)~(SENSOR_GPS_POSITION | SENSOR_GPS_ALTITUDE | SENSOR_GPS_SPEED);
    if (v.position_valid) {
        data.valid |= SENSOR_GPS_POSITION;
        data.latitude_e7 = rounded(v.latitude_deg * 10000000.0);
        data.longitude_e7 = rounded(v.longitude_deg * 10000000.0);
        data.gps_position_ms = v.position_ms;
    }
    if (v.altitude_valid) {
        data.valid |= SENSOR_GPS_ALTITUDE;
        data.gps_altitude_cm = rounded(v.altitude_m * 100.0);
        data.gps_altitude_ms = v.altitude_ms;
    }
    if (v.speed_valid && v.speed_kmh <= UINT16_MAX * 0.036) {
        data.valid |= SENSOR_GPS_SPEED;
        data.gps_speed_cm_s = (uint16_t)rounded(v.speed_kmh / 0.036);
        data.gps_speed_ms = v.speed_ms;
    }
    data.fix_quality = v.fix_quality;
    data.satellites = v.satellites;
}

static void update_switch(uint32_t now)
{
    bool closed = HAL_GPIO_ReadPin(RECORD_SW_GPIO_Port, RECORD_SW_Pin) == GPIO_PIN_RESET;
    if (closed != switch_sample) {
        switch_sample = closed;
        switch_since = now;
    } else if (now - switch_since >= RECORD_SWITCH_DEBOUNCE_MS) {
        switch_closed = switch_sample;
    }
    data.record_switch_closed = switch_closed;
}

static void log_blackbox(uint32_t now)
{
    uint32_t slots_elapsed = (now - last_blackbox) / BLACKBOX_PERIOD_MS;
    if (slots_elapsed == 0) return;
    last_blackbox += slots_elapsed * BLACKBOX_PERIOD_MS;
    AudioRecorder_LogSnapshot(&data);
}

static void publish(uint32_t now)
{
    uint32_t slots_elapsed = (now - last_telemetry) / TELEMETRY_PERIOD_MS;
    if (slots_elapsed == 0) return;
    last_telemetry += slots_elapsed * TELEMETRY_PERIOD_MS;
    sequence = (uint16_t)(sequence + slots_elapsed);
    data.radio_dropped += slots_elapsed - 1U;
    Acquisition_OnSnapshot(&data);
    const GPIO_PinState idle = LORA_AUX_IDLE_HIGH ? GPIO_PIN_SET : GPIO_PIN_RESET;
    if (radio_port->gState != HAL_UART_STATE_READY ||
        (LORA_USE_AUX && HAL_GPIO_ReadPin(LORA_AUX_GPIO_Port, LORA_AUX_Pin) != idle)) {
        ++data.radio_dropped;
        return;
    }
    Telemetry_Encode(&data, sequence, tx_frame);
    if (HAL_UART_Transmit_IT(radio_port, tx_frame, sizeof tx_frame) != HAL_OK) {
        ++data.radio_dropped;
    }
}

void Acquisition_Init(I2C_HandleTypeDef *bus1, I2C_HandleTypeDef *bus2,
                      UART_HandleTypeDef *gps, UART_HandleTypeDef *radio,
                      I2S_HandleTypeDef *mic, SD_HandleTypeDef *sd)
{
    i2c1 = bus1;
    i2c2 = bus2;
    gps_port = gps;
    radio_port = radio;
    (void)GPS_Init(gps_port);
    AudioRecorder_Init(mic, sd);
    last_telemetry = HAL_GetTick();
    last_blackbox = last_telemetry;
    for (unsigned i = 0; i < 4; ++i) slots[i].last_ms = last_telemetry - RETRY_MS;
}

void Acquisition_Poll(void)
{
    uint32_t now = HAL_GetTick();
    update_switch(now);
    update_gps();
    AudioRecorder_Poll(now, switch_closed);
    poll_i2c(HAL_GetTick());
    AudioRecorder_Read(&data);
    now = HAL_GetTick();
    if (now - data.imu_ms > 100U) data.valid &= (uint16_t)~SENSOR_IMU;
    if (now - data.mag_ms > 500U) data.valid &= (uint16_t)~SENSOR_MAG;
    if (now - data.ms5607_ms > 500U) data.valid &= (uint16_t)~SENSOR_MS5607;
    if (now - data.lps28_ms > 250U) data.valid &= (uint16_t)~SENSOR_LPS28;
    data.uptime_ms = now;
    {
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        published = data;
        ready = true;
        __set_PRIMASK(primask);
    }
    log_blackbox(now);
    publish(now);
}

bool SensorManager_GetSnapshot(SensorSnapshot_t *out)
{
    if (out == NULL) return false;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const bool ok = ready;
    if (ok) {
        *out = published;
    }
    __set_PRIMASK(primask);
    return ok;
}

__weak void Acquisition_OnSnapshot(const SensorSnapshot_t *snapshot)
{
    (void)snapshot;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart == gps_port) GPS_RxCpltCallback(uart);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart == gps_port) GPS_ErrorCallback(uart);
}
