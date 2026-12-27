#include "mmc5983ma.h"

#define MMC5983MA_I2C_ADDRESS          (0x30U << 1)
#define MMC5983MA_REG_XOUT0             0x00U
#define MMC5983MA_REG_TOUT               0x07U
#define MMC5983MA_REG_STATUS             0x08U
#define MMC5983MA_REG_CONTROL0           0x09U
#define MMC5983MA_REG_CONTROL1           0x0AU
#define MMC5983MA_REG_CONTROL2           0x0BU
#define MMC5983MA_REG_PRODUCT_ID         0x2FU
#define MMC5983MA_PRODUCT_ID             0x30U
#define MMC5983MA_NULL_FIELD_COUNTS      131072L
#define MMC5983MA_COUNTS_PER_GAUSS       16384.0f
#define MMC5983MA_GAUSS_TO_MICROTESLA    100.0f
#define MMC5983MA_I2C_TIMEOUT_MS         100U
#define MMC5983MA_MEASUREMENT_TIMEOUT_MS 25U
#define MMC5983MA_STATUS_MEAS_DONE       0x01U
#define MMC5983MA_STATUS_TEMP_DONE       0x02U
#define MMC5983MA_COMMAND_MEASURE        0x01U
#define MMC5983MA_COMMAND_TEMPERATURE    0x02U
#define MMC5983MA_COMMAND_SET            0x08U
#define MMC5983MA_COMMAND_RESET          0x10U

static I2C_HandleTypeDef *mmc5983ma_i2c;

static HAL_StatusTypeDef write_register(uint8_t register_address, uint8_t value)
{
    if (mmc5983ma_i2c == NULL)
    {
        return HAL_ERROR;
    }

    return HAL_I2C_Mem_Write(mmc5983ma_i2c,
                             MMC5983MA_I2C_ADDRESS,
                             register_address,
                             I2C_MEMADD_SIZE_8BIT,
                             &value,
                             1U,
                             MMC5983MA_I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef read_registers(uint8_t register_address,
                                        uint8_t *data,
                                        uint16_t length)
{
    if ((mmc5983ma_i2c == NULL) || (data == NULL) || (length == 0U))
    {
        return HAL_ERROR;
    }

    return HAL_I2C_Mem_Read(mmc5983ma_i2c,
                            MMC5983MA_I2C_ADDRESS,
                            register_address,
                            I2C_MEMADD_SIZE_8BIT,
                            data,
                            length,
                            MMC5983MA_I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef wait_for_status(uint8_t status_mask)
{
    uint32_t start_tick = HAL_GetTick();
    uint8_t status = 0U;

    do
    {
        HAL_StatusTypeDef result = read_registers(MMC5983MA_REG_STATUS,
                                                  &status,
                                                  1U);
        if (result != HAL_OK)
        {
            return result;
        }

        if ((status & status_mask) != 0U)
        {
            return HAL_OK;
        }

        HAL_Delay(1U);
    } while ((uint32_t)(HAL_GetTick() - start_tick) <
             MMC5983MA_MEASUREMENT_TIMEOUT_MS);

    return HAL_TIMEOUT;
}

static HAL_StatusTypeDef read_raw_axes(uint32_t axes[3])
{
    uint8_t command = MMC5983MA_COMMAND_MEASURE;
    uint8_t sample[7];
    HAL_StatusTypeDef result;

    result = write_register(MMC5983MA_REG_CONTROL0, command);
    if (result != HAL_OK)
    {
        return result;
    }

    result = wait_for_status(MMC5983MA_STATUS_MEAS_DONE);
    if (result != HAL_OK)
    {
        return result;
    }

    result = read_registers(MMC5983MA_REG_XOUT0, sample, sizeof(sample));
    if (result != HAL_OK)
    {
        return result;
    }

    axes[0] = ((uint32_t)sample[0] << 10) |
              ((uint32_t)sample[1] << 2) |
              ((uint32_t)sample[6] >> 6);
    axes[1] = ((uint32_t)sample[2] << 10) |
              ((uint32_t)sample[3] << 2) |
              (((uint32_t)sample[6] >> 4) & 0x03U);
    axes[2] = ((uint32_t)sample[4] << 10) |
              ((uint32_t)sample[5] << 2) |
              (((uint32_t)sample[6] >> 2) & 0x03U);

    return HAL_OK;
}

static void store_single_sample(const uint32_t axes[3],
                                MMC5983MA_Data_t *data)
{
    data->raw_x = axes[0];
    data->raw_y = axes[1];
    data->raw_z = axes[2];

    data->x_counts = (int32_t)axes[0] - MMC5983MA_NULL_FIELD_COUNTS;
    data->y_counts = (int32_t)axes[1] - MMC5983MA_NULL_FIELD_COUNTS;
    data->z_counts = (int32_t)axes[2] - MMC5983MA_NULL_FIELD_COUNTS;

    data->x_uT = ((float)data->x_counts / MMC5983MA_COUNTS_PER_GAUSS) *
                 MMC5983MA_GAUSS_TO_MICROTESLA;
    data->y_uT = ((float)data->y_counts / MMC5983MA_COUNTS_PER_GAUSS) *
                 MMC5983MA_GAUSS_TO_MICROTESLA;
    data->z_uT = ((float)data->z_counts / MMC5983MA_COUNTS_PER_GAUSS) *
                 MMC5983MA_GAUSS_TO_MICROTESLA;
}

HAL_StatusTypeDef MMC5983MA_Init(I2C_HandleTypeDef *hi2c)
{
    uint8_t product_id = 0U;
    HAL_StatusTypeDef result;

    if (hi2c == NULL)
    {
        return HAL_ERROR;
    }

    mmc5983ma_i2c = hi2c;

    HAL_Delay(10U);

    result = HAL_I2C_IsDeviceReady(mmc5983ma_i2c,
                                   MMC5983MA_I2C_ADDRESS,
                                   3U,
                                   MMC5983MA_I2C_TIMEOUT_MS);
    if (result != HAL_OK)
    {
        return result;
    }

    result = read_registers(MMC5983MA_REG_PRODUCT_ID, &product_id, 1U);
    if (result != HAL_OK)
    {
        return result;
    }

    if (product_id != MMC5983MA_PRODUCT_ID)
    {
        return HAL_ERROR;
    }

    result = write_register(MMC5983MA_REG_CONTROL0, 0x00U);
    if (result != HAL_OK)
    {
        return result;
    }

    result = write_register(MMC5983MA_REG_CONTROL1, 0x00U);
    if (result != HAL_OK)
    {
        return result;
    }

    return write_register(MMC5983MA_REG_CONTROL2, 0x00U);
}

HAL_StatusTypeDef MMC5983MA_ReadMagneticField(MMC5983MA_Data_t *data)
{
    uint32_t axes[3];
    HAL_StatusTypeDef result;

    if (data == NULL)
    {
        return HAL_ERROR;
    }

    result = read_raw_axes(axes);
    if (result != HAL_OK)
    {
        return result;
    }

    store_single_sample(axes, data);
    return HAL_OK;
}

HAL_StatusTypeDef MMC5983MA_ReadMagneticFieldCompensated(MMC5983MA_Data_t *data)
{
    uint32_t set_axes[3];
    uint32_t reset_axes[3];
    HAL_StatusTypeDef set_result;
    HAL_StatusTypeDef reset_result;
    HAL_StatusTypeDef result;

    if (data == NULL)
    {
        return HAL_ERROR;
    }

    result = write_register(MMC5983MA_REG_CONTROL0, MMC5983MA_COMMAND_SET);
    if (result != HAL_OK)
    {
        return result;
    }

    set_result = read_raw_axes(set_axes);

    result = write_register(MMC5983MA_REG_CONTROL0, MMC5983MA_COMMAND_RESET);
    if (result != HAL_OK)
    {
        return result;
    }

    if (set_result != HAL_OK)
    {
        return set_result;
    }

    reset_result = read_raw_axes(reset_axes);
    if (reset_result != HAL_OK)
    {
        return reset_result;
    }

    data->raw_x = (set_axes[0] + reset_axes[0]) / 2U;
    data->raw_y = (set_axes[1] + reset_axes[1]) / 2U;
    data->raw_z = (set_axes[2] + reset_axes[2]) / 2U;

    data->x_counts = ((int32_t)set_axes[0] - (int32_t)reset_axes[0]) / 2;
    data->y_counts = ((int32_t)set_axes[1] - (int32_t)reset_axes[1]) / 2;
    data->z_counts = ((int32_t)set_axes[2] - (int32_t)reset_axes[2]) / 2;

    data->x_uT = ((float)data->x_counts / MMC5983MA_COUNTS_PER_GAUSS) *
                 MMC5983MA_GAUSS_TO_MICROTESLA;
    data->y_uT = ((float)data->y_counts / MMC5983MA_COUNTS_PER_GAUSS) *
                 MMC5983MA_GAUSS_TO_MICROTESLA;
    data->z_uT = ((float)data->z_counts / MMC5983MA_COUNTS_PER_GAUSS) *
                 MMC5983MA_GAUSS_TO_MICROTESLA;

    return HAL_OK;
}

HAL_StatusTypeDef MMC5983MA_ReadTemperature(float *temperature_c)
{
    uint8_t command = MMC5983MA_COMMAND_TEMPERATURE;
    uint8_t raw_temperature = 0U;
    HAL_StatusTypeDef result;

    if (temperature_c == NULL)
    {
        return HAL_ERROR;
    }

    result = write_register(MMC5983MA_REG_CONTROL0, command);
    if (result != HAL_OK)
    {
        return result;
    }

    result = wait_for_status(MMC5983MA_STATUS_TEMP_DONE);
    if (result != HAL_OK)
    {
        return result;
    }

    result = read_registers(MMC5983MA_REG_TOUT, &raw_temperature, 1U);
    if (result != HAL_OK)
    {
        return result;
    }

    *temperature_c = ((float)raw_temperature * 0.8f) - 75.0f;
    return HAL_OK;
}