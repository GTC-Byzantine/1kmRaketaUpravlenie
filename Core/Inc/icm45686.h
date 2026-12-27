#ifndef ICM45686_H
#define ICM45686_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    int16_t accel_raw[3];
    int16_t gyro_raw[3];
    int16_t temperature_raw;
    float accel_g[3];
    float gyro_dps[3];
    float temperature_c;
} ICM45686_Data_t;

/* I2C address is 7-bit. SA0=0 gives 0x68, SA0=1 gives 0x69. */
#define ICM45686_I2C_ADDRESS_SA0_LOW  (0x68U << 1)
#define ICM45686_I2C_ADDRESS_SA0_HIGH (0x69U << 1)

HAL_StatusTypeDef ICM45686_Init(I2C_HandleTypeDef *hi2c,
                                uint16_t i2c_address,
                                uint16_t accel_odr_hz,
                                uint16_t accel_fsr_g,
                                uint16_t gyro_odr_hz,
                                uint16_t gyro_fsr_dps);
HAL_StatusTypeDef ICM45686_ReadData(ICM45686_Data_t *data);
HAL_StatusTypeDef ICM45686_ReadWhoAmI(uint8_t *who_am_i);
HAL_StatusTypeDef ICM45686_SetAccelConfig(uint16_t odr_hz, uint16_t fsr_g);
HAL_StatusTypeDef ICM45686_SetGyroConfig(uint16_t odr_hz, uint16_t fsr_dps);
HAL_StatusTypeDef ICM45686_SoftReset(void);

#ifdef __cplusplus
}
#endif

#endif
