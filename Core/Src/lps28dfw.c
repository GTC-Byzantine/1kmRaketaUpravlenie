#include "lps28dfw.h"

#define LPS28DFW_REG_WHO_AM_I      0x0FU
#define LPS28DFW_REG_CTRL_REG1     0x10U
#define LPS28DFW_REG_CTRL_REG2     0x11U
#define LPS28DFW_REG_CTRL_REG3     0x12U
#define LPS28DFW_REG_STATUS        0x27U
#define LPS28DFW_REG_PRESS_OUT_XL  0x28U
#define LPS28DFW_REG_TEMP_OUT_L    0x2BU
#define LPS28DFW_CTRL2_FS_MODE     0x40U
#define LPS28DFW_CTRL2_BDU         0x08U
#define LPS28DFW_CTRL2_SWRESET     0x04U
#define LPS28DFW_CTRL2_ONESHOT     0x01U
#define LPS28DFW_STATUS_T_DA       0x02U
#define LPS28DFW_STATUS_P_DA       0x01U
#define LPS28DFW_I2C_TIMEOUT_MS    100U

static uint16_t i2c_address(const LPS28DFW_Handle_t *dev)
{
    return (uint16_t)(dev->address_7bit << 1);
}

static HAL_StatusTypeDef read_reg(LPS28DFW_Handle_t *dev, uint8_t reg,
                                  uint8_t *data, uint16_t length)
{
    return HAL_I2C_Mem_Read(dev->hi2c, i2c_address(dev), reg,
                            I2C_MEMADD_SIZE_8BIT, data, length,
                            LPS28DFW_I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef write_reg(LPS28DFW_Handle_t *dev, uint8_t reg,
                                   uint8_t value)
{
    return HAL_I2C_Mem_Write(dev->hi2c, i2c_address(dev), reg,
                             I2C_MEMADD_SIZE_8BIT, &value, 1U,
                             LPS28DFW_I2C_TIMEOUT_MS);
}

HAL_StatusTypeDef LPS28DFW_ReadWhoAmI(LPS28DFW_Handle_t *dev, uint8_t *who_am_i)
{
    if ((dev == NULL) || (dev->hi2c == NULL) || (who_am_i == NULL)) return HAL_ERROR;
    return read_reg(dev, LPS28DFW_REG_WHO_AM_I, who_am_i, 1U);
}

HAL_StatusTypeDef LPS28DFW_Reset(LPS28DFW_Handle_t *dev)
{
    uint8_t value;
    uint32_t start;
    if ((dev == NULL) || (dev->hi2c == NULL)) return HAL_ERROR;
    if (write_reg(dev, LPS28DFW_REG_CTRL_REG2, LPS28DFW_CTRL2_SWRESET) != HAL_OK)
        return HAL_ERROR;
    start = HAL_GetTick();
    do {
        if (read_reg(dev, LPS28DFW_REG_CTRL_REG2, &value, 1U) != HAL_OK) return HAL_ERROR;
        if ((value & LPS28DFW_CTRL2_SWRESET) == 0U) return HAL_OK;
    } while ((HAL_GetTick() - start) < 100U);
    return HAL_TIMEOUT;
}

HAL_StatusTypeDef LPS28DFW_Init(LPS28DFW_Handle_t *dev,
                                I2C_HandleTypeDef *hi2c,
                                uint8_t address_7bit,
                                LPS28DFW_FullScale_t full_scale,
                                LPS28DFW_Odr_t odr,
                                LPS28DFW_Average_t average)
{
    HAL_StatusTypeDef status;
    uint8_t who;
    uint8_t ctrl2;
    if ((dev == NULL) || (hi2c == NULL) ||
        ((address_7bit != LPS28DFW_I2C_ADDR_SA0_LOW) &&
         (address_7bit != LPS28DFW_I2C_ADDR_SA0_HIGH))) return HAL_ERROR;
    /* The device needs up to 10 ms after power-up before registers are accessible. */
    HAL_Delay(10U);
    dev->hi2c = hi2c;
    dev->address_7bit = address_7bit;
    dev->full_scale = full_scale;
    dev->odr = odr;
    dev->average = average;
    status = LPS28DFW_ReadWhoAmI(dev, &who);
    if (status != HAL_OK) return status;
    if (who != LPS28DFW_WHO_AM_I_VALUE) return HAL_ERROR;
    status = LPS28DFW_Reset(dev);
    if (status != HAL_OK) return status;
    /* ODR[3:0] occupies bits 6:3; AVG occupies bits 2:0. */
    if ((uint8_t)odr > 0x08U || (uint8_t)average > 0x07U) return HAL_ERROR;
    status = write_reg(dev, LPS28DFW_REG_CTRL_REG1,
                       (uint8_t)(((uint8_t)odr << 3) | (uint8_t)average));
    if (status != HAL_OK) return status;
    ctrl2 = LPS28DFW_CTRL2_BDU |
            ((full_scale == LPS28DFW_FS_4060_HPA) ? LPS28DFW_CTRL2_FS_MODE : 0U);
    status = write_reg(dev, LPS28DFW_REG_CTRL_REG2, ctrl2);
    if (status != HAL_OK) return status;
    /* Keep register auto-increment enabled for multi-byte reads. */
    return write_reg(dev, LPS28DFW_REG_CTRL_REG3, 0x01U);
}

HAL_StatusTypeDef LPS28DFW_ReadStatus(LPS28DFW_Handle_t *dev, uint8_t *status)
{
    if ((dev == NULL) || (dev->hi2c == NULL) || (status == NULL)) return HAL_ERROR;
    return read_reg(dev, LPS28DFW_REG_STATUS, status, 1U);
}

HAL_StatusTypeDef LPS28DFW_OneShot(LPS28DFW_Handle_t *dev, uint32_t timeout_ms)
{
    uint8_t ctrl2;
    uint8_t status;
    uint32_t start;
    if ((dev == NULL) || (dev->hi2c == NULL)) return HAL_ERROR;
    if (dev->odr != LPS28DFW_ODR_ONE_SHOT) return HAL_OK;
    if (read_reg(dev, LPS28DFW_REG_CTRL_REG2, &ctrl2, 1U) != HAL_OK) return HAL_ERROR;
    if (write_reg(dev, LPS28DFW_REG_CTRL_REG2, (uint8_t)(ctrl2 | LPS28DFW_CTRL2_ONESHOT)) != HAL_OK)
        return HAL_ERROR;
    start = HAL_GetTick();
    do {
        if (LPS28DFW_ReadStatus(dev, &status) != HAL_OK) return HAL_ERROR;
        if ((status & LPS28DFW_STATUS_P_DA) != 0U) return HAL_OK;
    } while ((HAL_GetTick() - start) < timeout_ms);
    return HAL_TIMEOUT;
}

HAL_StatusTypeDef LPS28DFW_Read(LPS28DFW_Handle_t *dev, LPS28DFW_Data_t *data)
{
    HAL_StatusTypeDef status;
    uint8_t stat;
    uint8_t p[3];
    uint8_t t[2];
    int32_t raw_p;
    if ((dev == NULL) || (dev->hi2c == NULL) || (data == NULL)) return HAL_ERROR;
    status = LPS28DFW_OneShot(dev, 100U);
    if (status != HAL_OK) return status;
    status = LPS28DFW_ReadStatus(dev, &stat);
    if (status != HAL_OK) return status;
    /* Read pressure in its own transaction so PRESS_OUT_H is the last byte read
       while BDU is enabled, as required by the data sheet. */
    status = read_reg(dev, LPS28DFW_REG_PRESS_OUT_XL, p, 3U);
    if (status != HAL_OK) return status;
    status = read_reg(dev, LPS28DFW_REG_TEMP_OUT_L, t, 2U);
    if (status != HAL_OK) return status;
    raw_p = (int32_t)(((uint32_t)p[2] << 16) | ((uint32_t)p[1] << 8) | p[0]);
    if ((raw_p & 0x00800000L) != 0L) raw_p |= (int32_t)0xFF000000L;
    data->raw_pressure = raw_p;
    data->raw_temperature = (int16_t)(((uint16_t)t[1] << 8) | t[0]);
    data->pressure_hpa = (float)raw_p /
                        ((dev->full_scale == LPS28DFW_FS_4060_HPA) ? 2048.0f : 4096.0f);
    data->temperature_c = (float)data->raw_temperature / 100.0f;
    data->pressure_data_available = (uint8_t)((stat & LPS28DFW_STATUS_P_DA) != 0U);
    data->temperature_data_available = (uint8_t)((stat & LPS28DFW_STATUS_T_DA) != 0U);
    return HAL_OK;
}

HAL_StatusTypeDef LPS28DFW_ReadPressureTemperature(LPS28DFW_Handle_t *dev,
                                                   float *pressure_hpa,
                                                   float *temperature_c)
{
    LPS28DFW_Data_t data;
    HAL_StatusTypeDef status;
    if ((pressure_hpa == NULL) || (temperature_c == NULL)) return HAL_ERROR;
    status = LPS28DFW_Read(dev, &data);
    if (status == HAL_OK) {
        *pressure_hpa = data.pressure_hpa;
        *temperature_c = data.temperature_c;
    }
    return status;
}


