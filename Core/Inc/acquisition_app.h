#ifndef ACQUISITION_APP_H
#define ACQUISITION_APP_H

#include "main.h"
#include "sensor_data.h"

void Acquisition_Init(I2C_HandleTypeDef *bus1, I2C_HandleTypeDef *bus2,
                      UART_HandleTypeDef *gps, UART_HandleTypeDef *radio,
                      I2S_HandleTypeDef *mic, SD_HandleTypeDef *sd);
void Acquisition_Poll(void);

/* Main-loop API; returns a copy, independent of the next poll. */
bool SensorManager_GetSnapshot(SensorSnapshot_t *out);
void Acquisition_OnSnapshot(const SensorSnapshot_t *snapshot);

#endif
