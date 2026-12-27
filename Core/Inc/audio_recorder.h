#ifndef AUDIO_RECORDER_H
#define AUDIO_RECORDER_H

#include "sensor_data.h"
#include "main.h"

void AudioRecorder_Init(I2S_HandleTypeDef *mic, SD_HandleTypeDef *sd);
void AudioRecorder_Poll(uint32_t now, bool record);
void AudioRecorder_LogSnapshot(const SensorSnapshot_t *snapshot);
void AudioRecorder_Read(SensorSnapshot_t *snapshot);

#endif
