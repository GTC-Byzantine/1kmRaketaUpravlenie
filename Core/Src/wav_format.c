#include "wav_format.h"

static void le32(uint8_t *p, uint32_t v)
{
    for (unsigned i = 0; i < 4; ++i) p[i] = (uint8_t)(v >> (8U * i));
}

void Wav_Header(uint8_t out[WAV_HEADER_SIZE], uint32_t rate, uint32_t data_bytes)
{
    const uint8_t header[WAV_HEADER_SIZE] = {
        'R', 'I', 'F', 'F', 0, 0, 0, 0, 'W', 'A', 'V', 'E',
        'f', 'm', 't', ' ', 16, 0, 0, 0, 1, 0, 1, 0,
        0, 0, 0, 0, 0, 0, 0, 0, 2, 0, 16, 0,
        'd', 'a', 't', 'a', 0, 0, 0, 0
    };
    for (unsigned i = 0; i < WAV_HEADER_SIZE; ++i) out[i] = header[i];
    le32(out + 4, 36U + data_bytes);
    le32(out + 24, rate);
    le32(out + 28, rate * 2U);
    le32(out + 40, data_bytes);
}
