#ifndef LPS28DFW_H
#define LPS28DFW_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 7-bit addresses selected by SA0: GND -> 0x5C, VDD -> 0x5D. */
#define LPS28DFW_I2C_ADDR_SA0_LOW   0x5CU
#define LPS28DFW_I2C_ADDR_SA0_HIGH  0x5DU
#define LPS28DFW_WHO_AM_I_VALUE     0xB4U

typedef enum {
    LPS28DFW_FS_1260_HPA = 0U,
    LPS28DFW_FS_4060_HPA = 1U
} LPS28DFW_FullScale_t;

typedef enum {
    LPS28DFW_ODR_ONE_SHOT = 0x00U,
    LPS28DFW_ODR_1HZ      = 0x01U,
    LPS28DFW_ODR_4HZ      = 0x02U,
    LPS28DFW_ODR_10HZ     = 0x03U,
    LPS28DFW_ODR_25HZ     = 0x04U,
    LPS28DFW_ODR_50HZ     = 0x05U,
    LPS28DFW_ODR_75HZ     = 0x06U,
    LPS28DFW_ODR_100HZ    = 0x07U,
    LPS28DFW_ODR_200HZ    = 0x08U
} LPS28DFW_Odr_t;

typedef enum {
    LPS28DFW_AVG_4   = 0U,
    LPS28DFW_AVG_8   = 1U,
    LPS28DFW_AVG_16  = 2U,
    LPS28DFW_AVG_32  = 3U,
    LPS28DFW_AVG_64  = 4U,
    LPS28DFW_AVG_128 = 5U,
    LPS28DFW_AVG_512 = 7U
} LPS28DFW_Average_t;

typedef struct {
    int32_t raw_pressure;      /* signed 24-bit two's complement */
    int16_t raw_temperature;   /* signed 16-bit two's complement */
    float pressure_hpa;
    float temperature_c;
    uint8_t pressure_data_available;
    uint8_t temperature_data_available;
} LPS28DFW_Data_t;

typedef struct {
    I2C_HandleTypeDef *hi2c;
    uint8_t address_7bit;
    LPS28DFW_FullScale_t full_scale;
    LPS28DFW_Odr_t odr;
    LPS28DFW_Average_t average;
} LPS28DFW_Handle_t;

HAL_StatusTypeDef LPS28DFW_Init(LPS28DFW_Handle_t *dev,
                                I2C_HandleTypeDef *hi2c,
                                uint8_t address_7bit,
                                LPS28DFW_FullScale_t full_scale,
                                LPS28DFW_Odr_t odr,
                                LPS28DFW_Average_t average);
HAL_StatusTypeDef LPS28DFW_Reset(LPS28DFW_Handle_t *dev);
HAL_StatusTypeDef LPS28DFW_ReadWhoAmI(LPS28DFW_Handle_t *dev, uint8_t *who_am_i);
HAL_StatusTypeDef LPS28DFW_ReadStatus(LPS28DFW_Handle_t *dev, uint8_t *status);
HAL_StatusTypeDef LPS28DFW_OneShot(LPS28DFW_Handle_t *dev, uint32_t timeout_ms);
HAL_StatusTypeDef LPS28DFW_Read(LPS28DFW_Handle_t *dev, LPS28DFW_Data_t *data);
HAL_StatusTypeDef LPS28DFW_ReadPressureTemperature(LPS28DFW_Handle_t *dev,
                                                   float *pressure_hpa,
                                                   float *temperature_c);

#ifdef __cplusplus
}
#endif
#endif /* LPS28DFW_H */

