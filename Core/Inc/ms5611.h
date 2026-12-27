#ifndef MS5611_H
#define MS5611_H

/*
 * Compatibility API for the GY-63 module.  The pressure compensation in
 * ms5611.c uses the MS5607-02BA03 equations because the tested GY-63 board
 * is populated with an MS5607-compatible sensor.
 */

#include "stm32f4xx_hal.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MS5611_I2C_ADDR_CSB_HIGH 0x76U  /* I2C 7-bit address, CSB = VDD */
#define MS5611_I2C_ADDR_CSB_LOW  0x77U  /* I2C 7-bit address, CSB = GND */

typedef enum {
    MS5611_OSR_256  = 0x00U,
    MS5611_OSR_512  = 0x02U,
    MS5611_OSR_1024 = 0x04U,
    MS5611_OSR_2048 = 0x06U,
    MS5611_OSR_4096 = 0x08U
} MS5611_Osr_t;

typedef struct {
    uint32_t raw_pressure;       /* D1, 24-bit ADC code */
    uint32_t raw_temperature;    /* D2, 24-bit ADC code */
    int32_t pressure_mbar_x100;  /* pressure in 0.01 mbar */
    int32_t temperature_c_x100;  /* temperature in 0.01 degC */
    float pressure_mbar;
    float temperature_c;
} MS5611_Data_t;

typedef struct {
    I2C_HandleTypeDef *hi2c;
    uint8_t address_7bit;
    uint16_t prom[8];
    uint8_t prom_crc_ok;
    MS5611_Osr_t osr;
} MS5611_Handle_t;

HAL_StatusTypeDef MS5611_Init(MS5611_Handle_t *dev,
                              I2C_HandleTypeDef *hi2c,
                              uint8_t address_7bit,
                              MS5611_Osr_t osr);
HAL_StatusTypeDef MS5611_Read(MS5611_Handle_t *dev, MS5611_Data_t *data);
HAL_StatusTypeDef MS5611_ReadPressureTemperature(MS5611_Handle_t *dev,
                                                  float *pressure_mbar,
                                                  float *temperature_c);

#ifdef __cplusplus
}
#endif
#endif /* MS5611_H */




