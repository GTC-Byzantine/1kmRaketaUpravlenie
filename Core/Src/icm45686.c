#include "icm45686.h"

#define ICM45686_REG_ACCEL_DATA_X1  0x00U
#define ICM45686_REG_TEMP_DATA1     0x0CU
#define ICM45686_REG_PWR_MGMT0      0x10U
#define ICM45686_REG_ACCEL_CONFIG0  0x1BU
#define ICM45686_REG_GYRO_CONFIG0   0x1CU
#define ICM45686_REG_WHO_AM_I       0x72U
#define ICM45686_REG_REG_MISC2      0x7FU
#define ICM45686_WHO_AM_I_VALUE     0xE9U
#define ICM45686_I2C_TIMEOUT_MS     100U
#define ICM45686_STARTUP_DELAY_MS   2U

static I2C_HandleTypeDef *icm45686_i2c;
static uint16_t icm45686_address;
static uint16_t icm45686_accel_fsr_g;
static uint16_t icm45686_gyro_fsr_dps;

static HAL_StatusTypeDef read_registers(uint8_t reg, uint8_t *data, uint16_t length)
{
    if ((icm45686_i2c == NULL) || (data == NULL) || (length == 0U))
    {
        return HAL_ERROR;
    }

    return HAL_I2C_Mem_Read(icm45686_i2c,
                            icm45686_address,
                            reg,
                            I2C_MEMADD_SIZE_8BIT,
                            data,
                            length,
                            ICM45686_I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef write_register(uint8_t reg, uint8_t value)
{
    if (icm45686_i2c == NULL)
    {
        return HAL_ERROR;
    }

    return HAL_I2C_Mem_Write(icm45686_i2c,
                             icm45686_address,
                             reg,
                             I2C_MEMADD_SIZE_8BIT,
                             &value,
                             1U,
                             ICM45686_I2C_TIMEOUT_MS);
}

static uint8_t odr_code(uint16_t odr_hz)
{
    switch (odr_hz)
    {
        case 6400U: return 0x03U;
        case 3200U: return 0x04U;
        case 1600U: return 0x05U;
        case 800U:  return 0x06U;
        case 400U:  return 0x07U;
        case 200U:  return 0x08U;
        case 100U:  return 0x09U;
        case 50U:   return 0x0AU;
        case 25U:   return 0x0BU;
        case 12U:
        case 13U:   return 0x0CU;
        case 6U:    return 0x0DU;
        case 3U:    return 0x0EU;
        case 1U:    return 0x0FU;
        default:    return 0x09U;
    }
}

static uint8_t accel_fsr_code(uint16_t fsr_g)
{
    switch (fsr_g)
    {
        case 2U:  return 0x04U;
        case 4U:  return 0x03U;
        case 8U:  return 0x02U;
        case 16U: return 0x01U;
        case 32U: return 0x00U;
        default:  return 0x01U;
    }
}

static uint8_t gyro_fsr_code(uint16_t fsr_dps)
{
    switch (fsr_dps)
    {
        case 4000U: return 0x00U;
        case 2000U: return 0x01U;
        case 1000U: return 0x02U;
        case 500U:  return 0x03U;
        case 250U:  return 0x04U;
        case 125U:  return 0x05U;
        case 62U:
        case 63U:   return 0x06U;
        case 31U:
        case 32U:   return 0x07U;
        case 15U:
        case 16U:   return 0x08U;
        default:    return 0x01U;
    }
}

static uint16_t accel_sensitivity(uint16_t fsr_g)
{
    switch (fsr_g)
    {
        case 2U: return 16384U;
        case 4U: return 8192U;
        case 8U: return 4096U;
        case 16U: return 2048U;
        case 32U: return 1024U;
        default: return 2048U;
    }
}

static float gyro_sensitivity(uint16_t fsr_dps)
{
    switch (fsr_dps)
    {
        case 4000U: return 8.2f;
        case 2000U: return 16.4f;
        case 1000U: return 32.8f;
        case 500U:  return 65.5f;
        case 250U:  return 131.0f;
        case 125U:  return 262.0f;
        case 62U:
        case 63U:   return 524.0f;
        case 31U:
        case 32U:   return 1048.0f;
        case 15U:
        case 16U:   return 2096.0f;
        default:    return 16.4f;
    }
}

HAL_StatusTypeDef ICM45686_ReadWhoAmI(uint8_t *who_am_i)
{
    if (who_am_i == NULL)
    {
        return HAL_ERROR;
    }
    return read_registers(ICM45686_REG_WHO_AM_I, who_am_i, 1U);
}

HAL_StatusTypeDef ICM45686_SoftReset(void)
{
    HAL_StatusTypeDef status = write_register(ICM45686_REG_REG_MISC2, 0x02U);
    if (status == HAL_OK)
    {
        HAL_Delay(ICM45686_STARTUP_DELAY_MS);
    }
    return status;
}

HAL_StatusTypeDef ICM45686_SetAccelConfig(uint16_t odr_hz, uint16_t fsr_g)
{
    HAL_StatusTypeDef status;
    uint8_t value = (uint8_t)((accel_fsr_code(fsr_g) << 4) | odr_code(odr_hz));
    status = write_register(ICM45686_REG_ACCEL_CONFIG0, value);
    if (status == HAL_OK)
    {
        icm45686_accel_fsr_g = (fsr_g == 2U || fsr_g == 4U || fsr_g == 8U || fsr_g == 16U || fsr_g == 32U) ? fsr_g : 16U;
    }
    return status;
}

HAL_StatusTypeDef ICM45686_SetGyroConfig(uint16_t odr_hz, uint16_t fsr_dps)
{
    HAL_StatusTypeDef status;
    uint8_t value = (uint8_t)((gyro_fsr_code(fsr_dps) << 4) | odr_code(odr_hz));
    status = write_register(ICM45686_REG_GYRO_CONFIG0, value);
    if (status == HAL_OK)
    {
        icm45686_gyro_fsr_dps = (fsr_dps == 4000U || fsr_dps == 2000U || fsr_dps == 1000U || fsr_dps == 500U || fsr_dps == 250U || fsr_dps == 125U || fsr_dps == 62U || fsr_dps == 63U || fsr_dps == 31U || fsr_dps == 32U || fsr_dps == 15U || fsr_dps == 16U) ? fsr_dps : 2000U;
    }
    return status;
}

HAL_StatusTypeDef ICM45686_Init(I2C_HandleTypeDef *hi2c,
                                uint16_t i2c_address,
                                uint16_t accel_odr_hz,
                                uint16_t accel_fsr_g,
                                uint16_t gyro_odr_hz,
                                uint16_t gyro_fsr_dps)
{
    uint8_t who_am_i = 0U;
    HAL_StatusTypeDef status;

    if (hi2c == NULL || (i2c_address != ICM45686_I2C_ADDRESS_SA0_LOW && i2c_address != ICM45686_I2C_ADDRESS_SA0_HIGH))
    {
        return HAL_ERROR;
    }

    icm45686_i2c = hi2c;
    icm45686_address = i2c_address;
    icm45686_accel_fsr_g = 16U;
    icm45686_gyro_fsr_dps = 2000U;

    HAL_Delay(ICM45686_STARTUP_DELAY_MS);
    status = HAL_I2C_IsDeviceReady(icm45686_i2c, icm45686_address, 3U, ICM45686_I2C_TIMEOUT_MS);
    if (status != HAL_OK)
    {
        return status;
    }

    status = ICM45686_ReadWhoAmI(&who_am_i);
    if (status != HAL_OK || who_am_i != ICM45686_WHO_AM_I_VALUE)
    {
        return HAL_ERROR;
    }

    status = ICM45686_SoftReset();
    if (status != HAL_OK)
    {
        return status;
    }

    /* Low-noise mode for both sensors. */
    status = write_register(ICM45686_REG_PWR_MGMT0, 0x0FU);
    if (status != HAL_OK)
    {
        return status;
    }
    status = ICM45686_SetAccelConfig(accel_odr_hz, accel_fsr_g);
    if (status != HAL_OK)
    {
        return status;
    }
    status = ICM45686_SetGyroConfig(gyro_odr_hz, gyro_fsr_dps);
    if (status != HAL_OK)
    {
        return status;
    }

    HAL_Delay(70U);
    return HAL_OK;
}

HAL_StatusTypeDef ICM45686_ReadData(ICM45686_Data_t *data)
{
    uint8_t raw[14];
    HAL_StatusTypeDef status;
    uint16_t accel_lsb_per_g;
    float gyro_lsb_per_dps;

    if (data == NULL)
    {
        return HAL_ERROR;
    }

    status = read_registers(ICM45686_REG_ACCEL_DATA_X1, raw, sizeof(raw));
    if (status != HAL_OK)
    {
        return status;
    }

    /*
     * After reset the ICM-45686 outputs sensor data registers in little-endian
     * format: the lower byte comes first. SREG_CTRL defaults to 0x00.
     */
    data->accel_raw[0] = (int16_t)(((uint16_t)raw[1] << 8) | raw[0]);
    data->accel_raw[1] = (int16_t)(((uint16_t)raw[3] << 8) | raw[2]);
    data->accel_raw[2] = (int16_t)(((uint16_t)raw[5] << 8) | raw[4]);
    data->gyro_raw[0] = (int16_t)(((uint16_t)raw[7] << 8) | raw[6]);
    data->gyro_raw[1] = (int16_t)(((uint16_t)raw[9] << 8) | raw[8]);
    data->gyro_raw[2] = (int16_t)(((uint16_t)raw[11] << 8) | raw[10]);
    data->temperature_raw = (int16_t)(((uint16_t)raw[13] << 8) | raw[12]);

    accel_lsb_per_g = accel_sensitivity(icm45686_accel_fsr_g);
    gyro_lsb_per_dps = gyro_sensitivity(icm45686_gyro_fsr_dps);
    for (uint32_t axis = 0U; axis < 3U; ++axis)
    {
        data->accel_g[axis] = (float)data->accel_raw[axis] / (float)accel_lsb_per_g;
        data->gyro_dps[axis] = (float)data->gyro_raw[axis] / gyro_lsb_per_dps;
    }
    data->temperature_c = ((float)data->temperature_raw / 128.0f) + 25.0f;
    return HAL_OK;
}

