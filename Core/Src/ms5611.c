#include "ms5611.h"

/*
 * The GY-63 module under test is populated with an MS5607-02BA03-compatible
 * sensor.  The public MS5611_* API is kept for project compatibility, but the
 * pressure compensation below uses the MS5607-02BA03 equations (datasheet
 * pages 8-9).  The temperature equation is common to both devices.
 */

#define MS5611_CMD_RESET       0x1EU
#define MS5611_CMD_ADC_READ    0x00U
#define MS5611_CMD_CONV_D1     0x40U
#define MS5611_CMD_CONV_D2     0x50U
#define MS5611_CMD_PROM_READ   0xA0U
#define MS5611_TIMEOUT_MS      100U

static uint32_t conversion_delay_ms(MS5611_Osr_t osr)
{
    switch (osr) {
    case MS5611_OSR_256:  return 1U;
    case MS5611_OSR_512:  return 2U;
    case MS5611_OSR_1024: return 3U;
    case MS5611_OSR_2048: return 5U;
    case MS5611_OSR_4096: return 10U;
    default: return 10U;
    }
}

static HAL_StatusTypeDef send_command(MS5611_Handle_t *dev, uint8_t command)
{
    return HAL_I2C_Master_Transmit(dev->hi2c,
                                   (uint16_t)(dev->address_7bit << 1),
                                   &command, 1U, MS5611_TIMEOUT_MS);
}

static HAL_StatusTypeDef read_bytes(MS5611_Handle_t *dev, uint8_t *data, uint16_t length)
{
    return HAL_I2C_Master_Receive(dev->hi2c,
                                  (uint16_t)(dev->address_7bit << 1),
                                  data, length, MS5611_TIMEOUT_MS);
}

static HAL_StatusTypeDef ms5611_reset(MS5611_Handle_t *dev)
{
    if ((dev == NULL) || (dev->hi2c == NULL)) return HAL_ERROR;
    return send_command(dev, MS5611_CMD_RESET);
}

/* CRC-4 algorithm from the MS5611 datasheet (PROM word 7 contains CRC nibble). */
static uint8_t ms5611_check_crc(const uint16_t prom[8])
{
    uint16_t n_prom[8];
    uint8_t crc_read;
    uint8_t crc = 0U;
    uint16_t n_rem = 0U;
    uint8_t cnt;

    if (prom == NULL) return 0U;
    for (cnt = 0U; cnt < 8U; ++cnt) n_prom[cnt] = prom[cnt];
    crc_read = (uint8_t)(n_prom[7] & 0x000FU);
    n_prom[7] &= 0xFF00U;
    for (cnt = 0U; cnt < 16U; ++cnt) {
        if ((cnt & 1U) == 0U) n_rem ^= (uint16_t)(n_prom[cnt >> 1] >> 8);
        else                  n_rem ^= (uint16_t)(n_prom[cnt >> 1] & 0x00FFU);
        for (uint8_t bit = 8U; bit > 0U; --bit) {
            if (n_rem & 0x8000U) n_rem = (uint16_t)((n_rem << 1) ^ 0x3000U);
            else                 n_rem <<= 1;
        }
    }
    crc = (uint8_t)((n_rem >> 12) & 0x0FU);
    return (crc == crc_read) ? 1U : 0U;
}

static HAL_StatusTypeDef ms5611_read_prom(MS5611_Handle_t *dev)
{
    HAL_StatusTypeDef status;
    uint8_t bytes[2];

    if ((dev == NULL) || (dev->hi2c == NULL)) return HAL_ERROR;
    for (uint8_t i = 0U; i < 8U; ++i) {
        status = send_command(dev, (uint8_t)(MS5611_CMD_PROM_READ + (2U * i)));
        if (status != HAL_OK) return status;
        status = read_bytes(dev, bytes, 2U);
        if (status != HAL_OK) return status;
        dev->prom[i] = (uint16_t)(((uint16_t)bytes[0] << 8) | bytes[1]);
    }
    dev->prom_crc_ok = ms5611_check_crc(dev->prom);
    return dev->prom_crc_ok ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef MS5611_Init(MS5611_Handle_t *dev,
                              I2C_HandleTypeDef *hi2c,
                              uint8_t address_7bit,
                              MS5611_Osr_t osr)
{
    HAL_StatusTypeDef status;
    if ((dev == NULL) || (hi2c == NULL) ||
        ((address_7bit != MS5611_I2C_ADDR_CSB_HIGH) &&
         (address_7bit != MS5611_I2C_ADDR_CSB_LOW))) return HAL_ERROR;
    dev->hi2c = hi2c;
    dev->address_7bit = address_7bit;
    dev->osr = osr;
    dev->prom_crc_ok = 0U;
    status = ms5611_reset(dev);
    if (status != HAL_OK) return status;
    HAL_Delay(3U); /* reset reloads the calibration PROM */
    return ms5611_read_prom(dev);
}

static HAL_StatusTypeDef read_adc(MS5611_Handle_t *dev, uint8_t command, uint32_t *value)
{
    HAL_StatusTypeDef status;
    uint8_t bytes[3];
    if ((dev == NULL) || (value == NULL)) return HAL_ERROR;
    status = send_command(dev, command);
    if (status != HAL_OK) return status;
    HAL_Delay(conversion_delay_ms(dev->osr));
    status = send_command(dev, MS5611_CMD_ADC_READ);
    if (status != HAL_OK) return status;
    status = read_bytes(dev, bytes, 3U);
    if (status != HAL_OK) return status;
    *value = ((uint32_t)bytes[0] << 16) |
             ((uint32_t)bytes[1] << 8) | bytes[2];
    return HAL_OK;
}

HAL_StatusTypeDef MS5611_Read(MS5611_Handle_t *dev, MS5611_Data_t *data)
{
    HAL_StatusTypeDef status;
    int64_t d_t, off, sens, temp;
    int64_t t2 = 0, off2 = 0, sens2 = 0;
    if ((dev == NULL) || (data == NULL) || !dev->prom_crc_ok) return HAL_ERROR;
    status = read_adc(dev, (uint8_t)(MS5611_CMD_CONV_D1 + dev->osr), &data->raw_pressure);
    if (status != HAL_OK) return status;
    status = read_adc(dev, (uint8_t)(MS5611_CMD_CONV_D2 + dev->osr), &data->raw_temperature);
    if (status != HAL_OK) return status;

    d_t = (int64_t)data->raw_temperature - ((int64_t)dev->prom[5] * 256LL);
    temp = 2000LL + (d_t * (int64_t)dev->prom[6]) / 8388608LL;
    off = ((int64_t)dev->prom[2] * 131072LL) +
          ((int64_t)dev->prom[4] * d_t) / 64LL;
    sens = ((int64_t)dev->prom[1] * 65536LL) +
           ((int64_t)dev->prom[3] * d_t) / 128LL;
    if (temp < 2000LL) {
        int64_t delta = temp - 2000LL;
        t2 = (d_t * d_t) / 2147483648LL;
        off2 = 61LL * delta * delta / 16LL;
        sens2 = 2LL * delta * delta;
        if (temp < -1500LL) {
            int64_t cold_delta = temp + 1500LL;
            off2 += 15LL * cold_delta * cold_delta;
            sens2 += 8LL * cold_delta * cold_delta;
        }
    }
    temp -= t2;
    off -= off2;
    sens -= sens2;
    int64_t pressure_x100 =
        ((int64_t)data->raw_pressure * sens / 2097152LL - off) / 32768LL;
    data->temperature_c_x100 = (int32_t)temp;
    data->pressure_mbar_x100 = (int32_t)pressure_x100;
    data->temperature_c = (float)temp / 100.0f;
    data->pressure_mbar = (float)pressure_x100 / 100.0f;
    return HAL_OK;
}

HAL_StatusTypeDef MS5611_ReadPressureTemperature(MS5611_Handle_t *dev,
                                                  float *pressure_mbar,
                                                  float *temperature_c)
{
    MS5611_Data_t data;
    HAL_StatusTypeDef status;
    if ((pressure_mbar == NULL) || (temperature_c == NULL)) return HAL_ERROR;
    status = MS5611_Read(dev, &data);
    if (status == HAL_OK) {
        *pressure_mbar = data.pressure_mbar;
        *temperature_c = data.temperature_c;
    }
    return status;
}









