#include "main.h"
#include "diskio.h"
#include "audio_disk.h"

#include <stdbool.h>

static SD_HandleTypeDef *card;
static DSTATUS state = STA_NOINIT;
enum { SD_TIMEOUT_MS = 250, SECTOR_BYTES = 512 };

void AudioDisk_Bind(SD_HandleTypeDef *sd)
{
    card = sd;
    state = STA_NOINIT;
}

static bool wait_for_transfer(void)
{
    const uint32_t start = HAL_GetTick();
    do {
        HAL_SD_CardStateTypeDef status = HAL_SD_GetCardState(card);
        if (status == HAL_SD_CARD_TRANSFER) {
            return true;
        }
        if (status == HAL_SD_CARD_ERROR || status == HAL_SD_CARD_DISCONNECTED) {
            break;
        }
    } while (HAL_GetTick() - start < SD_TIMEOUT_MS);
    return false;
}

DSTATUS disk_initialize(BYTE drive)
{
    if (drive != 0 || card == NULL) {
        return STA_NOINIT;
    }
    if (state == 0) {
        return state;
    }
    card->Instance = SDIO;
    card->Init.ClockEdge = SDIO_CLOCK_EDGE_RISING;
    card->Init.ClockBypass = SDIO_CLOCK_BYPASS_DISABLE;
    card->Init.ClockPowerSave = SDIO_CLOCK_POWER_SAVE_DISABLE;
    card->Init.BusWide = SDIO_BUS_WIDE_1B;
    card->Init.HardwareFlowControl = SDIO_HARDWARE_FLOW_CONTROL_DISABLE;
    card->Init.ClockDiv = 2U;
    if (HAL_SD_Init(card) == HAL_OK &&
        HAL_SD_ConfigWideBusOperation(card, SDIO_BUS_WIDE_4B) == HAL_OK) {
        state = 0;
    } else {
        (void)HAL_SD_DeInit(card);
    }
    return state;
}

DSTATUS disk_status(BYTE drive)
{
    return drive == 0 ? state : STA_NOINIT;
}

DRESULT disk_read(BYTE drive, BYTE *buffer, DWORD sector, UINT count)
{
    if (drive != 0 || buffer == NULL || count == 0) return RES_PARERR;
    if (state != 0) return RES_NOTRDY;
    if (HAL_SD_ReadBlocks(card, buffer, sector, count, SD_TIMEOUT_MS) != HAL_OK ||
        !wait_for_transfer()) {
        return RES_ERROR;
    }
    return RES_OK;
}

DRESULT disk_write(BYTE drive, const BYTE *buffer, DWORD sector, UINT count)
{
    if (drive != 0 || buffer == NULL || count == 0) return RES_PARERR;
    if (state != 0) return RES_NOTRDY;
    /* The HAL only reads the source buffer, despite its non-const argument. */
    if (HAL_SD_WriteBlocks(card, (uint8_t *)buffer, sector, count,
                           SD_TIMEOUT_MS) != HAL_OK || !wait_for_transfer()) {
        return RES_ERROR;
    }
    return RES_OK;
}

DRESULT disk_ioctl(BYTE drive, BYTE cmd, void *buffer)
{
    if (drive != 0) return RES_PARERR;
    if (state != 0) return RES_NOTRDY;
    if (cmd == CTRL_SYNC) return wait_for_transfer() ? RES_OK : RES_ERROR;
    if (buffer == NULL) return RES_PARERR;
    switch (cmd) {
    case GET_SECTOR_COUNT:
        *(DWORD *)buffer = card->SdCard.LogBlockNbr;
        return RES_OK;
    case GET_SECTOR_SIZE:
        *(WORD *)buffer = SECTOR_BYTES;
        return RES_OK;
    case GET_BLOCK_SIZE:
        *(DWORD *)buffer = 1;
        return RES_OK;
    default:
        return RES_PARERR;
    }
}

void AudioDisk_UnbindMedia(void)
{
    if (card != NULL && card->State != HAL_SD_STATE_RESET) {
        (void)HAL_SD_DeInit(card);
    }
    state = STA_NOINIT;
}
