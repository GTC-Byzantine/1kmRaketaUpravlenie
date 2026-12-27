#ifndef MMC5983MA_H
#define MMC5983MA_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

typedef struct
{
    uint32_t raw_x;
    uint32_t raw_y;
    uint32_t raw_z;
    int32_t x_counts;
    int32_t y_counts;
    int32_t z_counts;
    float x_uT;
    float y_uT;
    float z_uT;
} MMC5983MA_Data_t;

HAL_StatusTypeDef MMC5983MA_Init(I2C_HandleTypeDef *hi2c);
HAL_StatusTypeDef MMC5983MA_ReadMagneticField(MMC5983MA_Data_t *data);
HAL_StatusTypeDef MMC5983MA_ReadMagneticFieldCompensated(MMC5983MA_Data_t *data);
HAL_StatusTypeDef MMC5983MA_ReadTemperature(float *temperature_c);

#endif