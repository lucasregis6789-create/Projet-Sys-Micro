#ifndef __FATFS_SD_H
#define __FATFS_SD_H

#include "stm32l4xx_hal.h"
#include "diskio.h"

extern SPI_HandleTypeDef hspi1;

/* ================================================================= */
/* CONFIGURATION DU MATÉRIEL (À MODIFIER SELON VOTRE CÂBLAGE)        */
/* Exemple : Si CS est sur D2 (PA12), laissez GPIOA et GPIO_PIN_12   */
/* ================================================================= */
#define SD_CS_PORT GPIOA
#define SD_CS_PIN  GPIO_PIN_12
/* ================================================================= */

// Fonctions appelées par user_diskio.c
DSTATUS FATFS_SD_Init(void);
DSTATUS FATFS_SD_Status(void);
DRESULT FATFS_SD_Read(BYTE *buff, DWORD sector, UINT count);
DRESULT FATFS_SD_Write(BYTE *buff, DWORD sector, UINT count);
DRESULT FATFS_SD_ioctl(BYTE cmd, void *buff);

#endif
