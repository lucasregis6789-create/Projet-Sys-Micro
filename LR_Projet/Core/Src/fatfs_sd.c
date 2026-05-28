#include "fatfs_sd.h"

/* Definitions des commandes MMC/SDC */
#define CMD0     (0x40+0)     /* GO_IDLE_STATE */
#define CMD1     (0x40+1)     /* SEND_OP_COND */
#define CMD8     (0x40+8)     /* SEND_IF_COND */
#define CMD9     (0x40+9)     /* SEND_CSD */
#define CMD10    (0x40+10)    /* SEND_CID */
#define CMD12    (0x40+12)    /* STOP_TRANSMISSION */
#define CMD16    (0x40+16)    /* SET_BLOCKLEN */
#define CMD17    (0x40+17)    /* READ_SINGLE_BLOCK */
#define CMD18    (0x40+18)    /* READ_MULTIPLE_BLOCK */
#define CMD23    (0x40+23)    /* SET_BLOCK_COUNT */
#define CMD24    (0x40+24)    /* WRITE_BLOCK */
#define CMD25    (0x40+25)    /* WRITE_MULTIPLE_BLOCK */
#define CMD41    (0x40+41)    /* SEND_OP_COND (ACMD) */
#define CMD55    (0x40+55)    /* APP_CMD */
#define CMD58    (0x40+58)    /* READ_OCR */

static volatile DSTATUS Stat = STA_NOINIT;
static uint8_t CardType;

static void SELECT(void) {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_RESET);
    HAL_Delay(1);
}

static void DESELECT(void) {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_SET);
    HAL_Delay(1);
}

static void SPI_TxByte(uint8_t data) {
    HAL_SPI_Transmit(&hspi1, &data, 1, 100);
}

static uint8_t SPI_RxByte(void) {
    uint8_t dummy = 0xFF, data;
    HAL_SPI_TransmitReceive(&hspi1, &dummy, &data, 1, 100);
    return data;
}

static void SPI_RxBytePtr(uint8_t *buff) {
    *buff = SPI_RxByte();
}

static uint8_t SD_ReadyWait(void) {
    uint8_t res;
    uint32_t tickstart = HAL_GetTick();
    do {
        res = SPI_RxByte();
    } while ((res != 0xFF) && ((HAL_GetTick() - tickstart) < 500));
    return res;
}

static void SD_PowerOn(void) {
    uint8_t args[6];
    uint32_t cnt = 0x1FFF;
    DESELECT();
    for(int i = 0; i < 10; i++) SPI_TxByte(0xFF);
    SELECT();
    args[0] = CMD0; args[1] = 0; args[2] = 0; args[3] = 0; args[4] = 0; args[5] = 0x95;
    for(int i=0; i<6; i++) SPI_TxByte(args[i]);
    while ((SPI_RxByte() != 0x01) && cnt) cnt--;
    DESELECT();
    SPI_TxByte(0XFF);
}

static uint8_t SD_RxDataBlock(BYTE *buff, UINT len) {
    uint8_t token;
    uint32_t tickstart = HAL_GetTick();
    do {
        token = SPI_RxByte();
    } while((token == 0xFF) && ((HAL_GetTick() - tickstart) < 200));
    if(token != 0xFE) return 0;
    while(len--) SPI_RxBytePtr(buff++);
    SPI_RxByte(); SPI_RxByte();
    return 1;
}

static uint8_t SD_TxDataBlock(const uint8_t *buff, BYTE token) {
    uint8_t resp = 0xFF, i = 0;
    if (SD_ReadyWait() != 0xFF) return 0;
    SPI_TxByte(token);
    if (token != 0xFD) {
        for(int j=0; j<512; j++) SPI_TxByte(buff[j]);
        SPI_RxByte(); SPI_RxByte();
        while (i <= 64) {
            resp = SPI_RxByte();
            if ((resp & 0x1F) == 0x05) break;
            i++;
        }
        uint32_t tickstart = HAL_GetTick();
        while ((SPI_RxByte() == 0) && ((HAL_GetTick() - tickstart) < 200));
    }
    if ((resp & 0x1F) == 0x05) return 1;
    return 0;
}

static BYTE SD_SendCmd(BYTE cmd, uint32_t arg) {
    uint8_t crc, res;
    if (SD_ReadyWait() != 0xFF) return 0xFF;
    SPI_TxByte(cmd);
    SPI_TxByte((uint8_t)(arg >> 24));
    SPI_TxByte((uint8_t)(arg >> 16));
    SPI_TxByte((uint8_t)(arg >> 8));
    SPI_TxByte((uint8_t)arg);
    if(cmd == CMD0) crc = 0x95;
    else if(cmd == CMD8) crc = 0x87;
    else crc = 1;
    SPI_TxByte(crc);
    if (cmd == CMD12) SPI_RxByte();
    uint8_t n = 10;
    do { res = SPI_RxByte(); } while ((res & 0x80) && --n);
    return res;
}

DSTATUS FATFS_SD_Init(void) {
    uint8_t n, type, ocr[4];
    if(Stat & STA_NODISK) return Stat;
    SD_PowerOn();
    SELECT();
    type = 0;
    if (SD_SendCmd(CMD0, 0) == 1) {
        uint32_t tickstart = HAL_GetTick();
        if (SD_SendCmd(CMD8, 0x1AA) == 1) {
            for (n = 0; n < 4; n++) ocr[n] = SPI_RxByte();
            if (ocr[2] == 0x01 && ocr[3] == 0xAA) {
                do {
                    if (SD_SendCmd(CMD55, 0) <= 1 && SD_SendCmd(CMD41, 1UL << 30) == 0) break;
                } while ((HAL_GetTick() - tickstart) < 1000);
                if (((HAL_GetTick() - tickstart) < 1000) && SD_SendCmd(CMD58, 0) == 0) {
                    for (n = 0; n < 4; n++) ocr[n] = SPI_RxByte();
                    type = (ocr[0] & 0x40) ? 12 : 4;
                }
            }
        } else {
            type = (SD_SendCmd(CMD55, 0) <= 1 && SD_SendCmd(CMD41, 0) <= 1) ? 2 : 1;
            do {
                if (type == 2) {
                    if (SD_SendCmd(CMD55, 0) <= 1 && SD_SendCmd(CMD41, 0) == 0) break;
                } else {
                    if (SD_SendCmd(CMD1, 0) == 0) break;
                }
            } while ((HAL_GetTick() - tickstart) < 1000);
            if (((HAL_GetTick() - tickstart) >= 1000) || SD_SendCmd(CMD16, 512) != 0) type = 0;
        }
    }
    CardType = type;
    DESELECT(); SPI_RxByte();
    if (type) Stat &= ~STA_NOINIT;
    return Stat;
}

DSTATUS FATFS_SD_Status(void) {
    return Stat;
}

DRESULT FATFS_SD_Read(BYTE* buff, DWORD sector, UINT count) {
    if (!count) return RES_PARERR;
    if (Stat & STA_NOINIT) return RES_NOTRDY;
    if (!(CardType & 8)) sector *= 512;
    SELECT();
    if (count == 1) {
        if ((SD_SendCmd(CMD17, sector) == 0) && SD_RxDataBlock(buff, 512)) count = 0;
    } else {
        if (SD_SendCmd(CMD18, sector) == 0) {
            do {
                if (!SD_RxDataBlock(buff, 512)) break;
                buff += 512;
            } while (--count);
            SD_SendCmd(CMD12, 0);
        }
    }
    DESELECT(); SPI_RxByte();
    return count ? RES_ERROR : RES_OK;
}

DRESULT FATFS_SD_Write(BYTE* buff, DWORD sector, UINT count) {
    if (!count) return RES_PARERR;
    if (Stat & STA_NOINIT) return RES_NOTRDY;
    if (Stat & STA_PROTECT) return RES_WRPRT;
    if (!(CardType & 8)) sector *= 512;
    SELECT();
    if (count == 1) {
        if ((SD_SendCmd(CMD24, sector) == 0) && SD_TxDataBlock(buff, 0xFE)) count = 0;
    } else {
        if (CardType & 2) { SD_SendCmd(CMD55, 0); SD_SendCmd(CMD23, count); }
        if (SD_SendCmd(CMD25, sector) == 0) {
            do {
                if(!SD_TxDataBlock(buff, 0xFC)) break;
                buff += 512;
            } while (--count);
            if(!SD_TxDataBlock(0, 0xFD)) count = 1;
        }
    }
    DESELECT(); SPI_RxByte();
    return count ? RES_ERROR : RES_OK;
}

DRESULT FATFS_SD_ioctl(BYTE ctrl, void *buff) {
    DRESULT res = RES_ERROR;
    if (Stat & STA_NOINIT) return RES_NOTRDY;
    SELECT();
    switch (ctrl) {
        case GET_SECTOR_COUNT:
            *(DWORD*)buff = 131072; // Dummy stat pour passer l'initialisation
            res = RES_OK;
            break;
        case GET_SECTOR_SIZE:
            *(WORD*)buff = 512;
            res = RES_OK;
            break;
        case CTRL_SYNC:
            if (SD_ReadyWait() == 0xFF) res = RES_OK;
            break;
        default: res = RES_PARERR;
    }
    DESELECT(); SPI_RxByte();
    return res;
}
