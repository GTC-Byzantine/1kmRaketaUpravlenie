#include "audio_recorder.h"
#include "acquisition_config.h"
#include "audio_disk.h"
#include "blackbox_format.h"
#include "ff.h"
#include "wav_format.h"

#include <math.h>

enum { BLOCK_FRAMES = 256, HALF_WORDS = 4 * BLOCK_FRAMES,
       RING_BLOCKS = 64, SYNC_PERIOD_MS = 2000, MIC_MAX_AGE_MS = 100 };

static I2S_HandleTypeDef *input;
static uint16_t samples[2 * HALF_WORDS];
static int16_t ring[RING_BLOCKS][BLOCK_FRAMES];
static volatile uint32_t head, tail;
static volatile bool queue_on, mic_running;
static volatile uint32_t lost, mic_tick, mean_square;
static volatile uint16_t peak;
static volatile bool have_block;
static uint32_t last_mic_attempt;

static FATFS volume;
static bool mounted;
static FIL file;
static bool wav_opened;
static uint32_t written;

static FIL log_file;
static bool log_opened, log_accepting;
static uint32_t log_bytes, log_records;
static BlackboxQueue_t bb_queue;
static uint8_t bb_chunk[BLACKBOX_WRITE_BATCH * BLACKBOX_RECORD_SIZE];

static bool session, stopping;
static uint32_t last_sync;
static RecordingState status;

static void format_session_digits(char *path, unsigned number)
{
    unsigned digits = number;
    for (unsigned i = 0; i < 4U; ++i) {
        path[9U - i] = (char)('0' + digits % 10U);
        digits /= 10U;
    }
}

static void publish_block(unsigned half)
{
    if (!mic_running) return;
    const uint16_t *raw = samples + half * HALF_WORDS;
    uint32_t write_index = head;
    bool save = queue_on && write_index - tail < RING_BLOCKS;
    int16_t *dst = ring[write_index % RING_BLOCKS];
    uint64_t squares = 0;
    uint16_t max = 0;
    for (unsigned i = 0; i < BLOCK_FRAMES; ++i) {
        /* Philips I2S left slot, top 16 bits of the microphone's 24-bit word. */
        int16_t pcm = (int16_t)raw[4U * i];
        if (save) dst[i] = pcm;
        int32_t value = pcm;
        uint16_t absolute = (uint16_t)(value < 0 ? -value : value);
        if (absolute > max) max = absolute;
        squares += (uint32_t)(value * value);
    }
    mean_square = (uint32_t)(squares / BLOCK_FRAMES);
    peak = max;
    mic_tick = HAL_GetTick();
    have_block = true;
    if (save) {
        __DMB();
        head = write_index + 1;
    } else if (queue_on) {
        ++lost;
    }
}

void HAL_I2S_RxHalfCpltCallback(I2S_HandleTypeDef *handle)
{
    if (handle == input) publish_block(0);
}

void HAL_I2S_RxCpltCallback(I2S_HandleTypeDef *handle)
{
    if (handle == input) publish_block(1);
}

void HAL_I2S_ErrorCallback(I2S_HandleTypeDef *handle)
{
    if (handle == input) {
        mic_running = false;
        have_block = false;
    }
}

static void start_mic(uint32_t now)
{
    last_mic_attempt = now;
    have_block = false;
    mic_running = true;
    /* HAL counts 24-bit channel words; its DMA setup doubles that size. */
    if (HAL_I2S_Receive_DMA(input, samples, HALF_WORDS) != HAL_OK) {
        mic_running = false;
    }
}

static bool update_header(void)
{
    if (f_lseek(&file, 0) != FR_OK) return false;
    uint8_t header[WAV_HEADER_SIZE];
    UINT count;
    Wav_Header(header, MIC_SAMPLE_RATE_HZ, written);
    return f_write(&file, header, sizeof header, &count) == FR_OK &&
           count == sizeof header &&
           f_lseek(&file, WAV_HEADER_SIZE + written) == FR_OK &&
           f_sync(&file) == FR_OK;
}

static bool close_wav_file(void)
{
    queue_on = false;
    if (!wav_opened) return true;
    /* If f_write returned an odd short count, discard that partial sample. */
    bool ok = f_lseek(&file, WAV_HEADER_SIZE + written) == FR_OK;
    if (ok && f_size(&file) > WAV_HEADER_SIZE + written) {
        ok = f_truncate(&file) == FR_OK;
    }
    if (ok) ok = update_header();
    if (f_close(&file) != FR_OK) ok = false;
    wav_opened = false;
    return ok;
}

static void close_recording(RecordingState final_status)
{
    log_accepting = false;
    bool ok = close_wav_file();
    if (log_opened) {
        if (f_sync(&log_file) != FR_OK) ok = false;
        if (f_close(&log_file) != FR_OK) ok = false;
        log_opened = false;
    }
    if (mounted) {
        (void)f_mount(NULL, "0:", 0);
        mounted = false;
    }
    AudioDisk_UnbindMedia();
    if (!ok && final_status != RECORD_FULL) {
        final_status = RECORD_STORAGE_ERROR;
    }
    status = final_status;
}

static bool flush_blackbox_chunk(bool drain_partial)
{
    if (!log_opened) return true;
    const unsigned avail = BlackboxQueue_Count(&bb_queue);
    if (avail == 0U || (!drain_partial && avail < BLACKBOX_WRITE_BATCH)) {
        return true;
    }
    const unsigned n = BlackboxQueue_PopChunk(&bb_queue, bb_chunk,
                                              BLACKBOX_WRITE_BATCH);
    const unsigned bytes = n * BLACKBOX_RECORD_SIZE;
    if (log_bytes > UINT32_MAX - bytes) {
        close_recording(RECORD_FULL);
        return false;
    }
    UINT count = 0;
    FRESULT result = f_write(&log_file, bb_chunk, bytes, &count);
    if (result != FR_OK || count != bytes) {
        close_recording(result == FR_OK ? RECORD_FULL : RECORD_STORAGE_ERROR);
        return false;
    }
    log_bytes += bytes;
    log_records += n;
    return true;
}

static void open_recording(uint32_t now)
{
    if (f_mount(&volume, "0:", 1) != FR_OK) {
        close_recording(RECORD_STORAGE_ERROR);
        return;
    }
    mounted = true;

    char wav_path[] = "0:/REC0000.WAV";
    char log_path[] = "0:/LOG0000.BIN";
    bool found = false;
    for (unsigned number = 0; number < 10000U; ++number) {
        format_session_digits(wav_path, number);
        format_session_digits(log_path, number);
        FRESULT lr = f_stat(log_path, NULL);
        if (lr == FR_OK) continue;
        if (lr != FR_NO_FILE) {
            close_recording(RECORD_STORAGE_ERROR);
            return;
        }
        FRESULT wr = f_stat(wav_path, NULL);
        if (wr == FR_OK) continue;
        if (wr != FR_NO_FILE) {
            close_recording(RECORD_STORAGE_ERROR);
            return;
        }
        found = true;
        break;
    }
    if (!found) {
        close_recording(RECORD_FULL);
        return;
    }

    FRESULT result = f_open(&log_file, log_path, FA_CREATE_NEW | FA_WRITE);
    if (result != FR_OK) {
        close_recording(result == FR_DENIED ? RECORD_FULL : RECORD_STORAGE_ERROR);
        return;
    }
    log_opened = true;
    log_bytes = 0;
    log_records = 0;
    BlackboxQueue_Reset(&bb_queue);

    if (mic_running) {
        result = f_open(&file, wav_path, FA_CREATE_NEW | FA_WRITE);
        if (result != FR_OK) {
            close_recording(result == FR_DENIED ? RECORD_FULL : RECORD_STORAGE_ERROR);
            return;
        }
        wav_opened = true;
        written = 0;
        if (!update_header()) {
            close_recording(RECORD_STORAGE_ERROR);
            return;
        }
    }

    uint8_t bb_hdr[BLACKBOX_HEADER_SIZE];
    const uint16_t flags = wav_opened ? BLACKBOX_FLAG_PAIRED_WAV : 0U;
    Blackbox_Header(bb_hdr, BLACKBOX_PERIOD_MS, flags, now);
    UINT count = 0;
    result = f_write(&log_file, bb_hdr, sizeof bb_hdr, &count);
    if (result != FR_OK || count != sizeof bb_hdr || f_sync(&log_file) != FR_OK) {
        close_recording(result == FR_OK && count != sizeof bb_hdr
                        ? RECORD_FULL : RECORD_STORAGE_ERROR);
        return;
    }
    log_bytes = sizeof bb_hdr;
    last_sync = now;

    if (wav_opened) {
        tail = head;
        status = RECORD_ACTIVE;
        __DMB();
        queue_on = true;
    } else {
        /* Black-box sensor logging stays active even if the microphone is absent. */
        status = RECORD_MIC_ERROR;
    }
    log_accepting = true;
}

static void write_one_block(void)
{
    const uint32_t read_index = tail;
    if (read_index == head) return;
    __DMB();
    const unsigned bytes = sizeof ring[0];
    if (written > UINT32_MAX - WAV_HEADER_SIZE - bytes) {
        close_recording(RECORD_FULL);
        return;
    }
    UINT count = 0;
    FRESULT result = f_write(&file, ring[read_index % RING_BLOCKS], bytes, &count);
    written += count & ~1U;
    __DMB();
    tail = read_index + 1;
    if (result != FR_OK || count != bytes) {
        close_recording(result == FR_OK ? RECORD_FULL : RECORD_STORAGE_ERROR);
    }
}

void AudioRecorder_Init(I2S_HandleTypeDef *mic, SD_HandleTypeDef *sd)
{
    input = mic;
    AudioDisk_Bind(sd);
    start_mic(HAL_GetTick());
}

void AudioRecorder_LogSnapshot(const SensorSnapshot_t *snapshot)
{
    if (snapshot == NULL || !log_opened || !log_accepting) return;
    (void)BlackboxQueue_Push(&bb_queue, snapshot);
}

void AudioRecorder_Poll(uint32_t now, bool record)
{
    if (!mic_running && now - last_mic_attempt >= 1000U) {
        (void)HAL_I2S_DMAStop(input);
        start_mic(now);
    }
    if (!record || stopping) {
        queue_on = false;
        log_accepting = false;
        stopping = wav_opened || log_opened;
        if (wav_opened && tail != head) {
            write_one_block();
            return;
        }
        if (log_opened && BlackboxQueue_Count(&bb_queue) > 0U) {
            (void)flush_blackbox_chunk(true);
            return;
        }
        if (wav_opened || log_opened) close_recording(RECORD_IDLE);
        stopping = false;
        session = false;
        return;
    }
    if (!session) {
        session = true;
        open_recording(now);
    }
    if (!wav_opened && !log_opened) return;

    if (wav_opened) {
        const bool received = have_block;
        const uint32_t last_block = mic_tick;
        now = HAL_GetTick();
        if (!mic_running || (received && now - last_block > MIC_MAX_AGE_MS) ||
            (!received && now - last_mic_attempt > MIC_MAX_AGE_MS)) {
            /* Keep black-box sensor logging alive if only the microphone fails. */
            if (!close_wav_file()) {
                close_recording(RECORD_STORAGE_ERROR);
                return;
            }
            status = RECORD_MIC_ERROR;
        } else {
            write_one_block();
        }
    }

    if (log_opened) {
        if (!flush_blackbox_chunk(false)) return;
    }

    now = HAL_GetTick();
    if ((wav_opened || log_opened) && now - last_sync >= SYNC_PERIOD_MS) {
        last_sync = now;
        while (log_opened && BlackboxQueue_Count(&bb_queue) > 0U) {
            if (!flush_blackbox_chunk(true)) return;
        }
        if (log_opened && f_sync(&log_file) != FR_OK) {
            close_recording(RECORD_STORAGE_ERROR);
            return;
        }
        if (wav_opened && !update_header()) {
            close_recording(RECORD_STORAGE_ERROR);
            return;
        }
    }
}

void AudioRecorder_Read(SensorSnapshot_t *s)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const uint32_t square = mean_square;
    const uint16_t latest_peak = peak;
    const bool present = have_block;
    s->mic_ms = mic_tick;
    s->audio_dropped_blocks = lost;
    __set_PRIMASK(primask);
    s->recording_state = (uint8_t)status;
    s->blackbox_records = log_records;
    s->blackbox_dropped = bb_queue.dropped;
    s->blackbox_active = log_opened ? 1U : 0U;
    if (present && HAL_GetTick() - s->mic_ms <= MIC_MAX_AGE_MS) {
        s->valid |= SENSOR_MIC;
        s->mic_rms_pcm = (uint16_t)sqrtf((float)square);
        s->mic_peak_pcm = latest_peak;
    } else {
        s->valid &= (uint16_t)~SENSOR_MIC;
        s->mic_rms_pcm = 0;
        s->mic_peak_pcm = 0;
    }
}
