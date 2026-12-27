#ifndef WAV_FORMAT_H
#define WAV_FORMAT_H

#include <stdint.h>

enum { WAV_HEADER_SIZE = 44 };
void Wav_Header(uint8_t out[WAV_HEADER_SIZE], uint32_t rate, uint32_t data_bytes);

#endif
