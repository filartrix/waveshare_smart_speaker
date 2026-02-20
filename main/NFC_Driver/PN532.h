#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

/*****************************************************************************
 *  PN532 NFC Reader – UART driver for ESP32-S3
 *
 *  Wiring (HSU / UART mode – set SEL0 = LOW, SEL1 = LOW on the module):
 *      PN532 TX   →  ESP32 GPIO 44   (PN532_UART_RX_PIN — ESP receives)
 *      PN532 RX   →  ESP32 GPIO 43   (PN532_UART_TX_PIN — ESP transmits)
 *      PN532 VCC  →  3.3 V
 *      PN532 GND  →  GND
 *
 *  UART: 115200 baud, 8N1 (PN532 HSU default)
 *****************************************************************************/

/* --- Pin & UART config (change here if you need different pins) --- */
#define PN532_UART_NUM      1           /* UART1 (UART0 is the debug console) */
#define PN532_UART_TX_PIN   43          /* ESP32 TX → PN532 RX */
#define PN532_UART_RX_PIN   44          /* ESP32 RX ← PN532 TX */
#define PN532_UART_BAUD     115200

#define PN532_MAX_UID_LEN   7   /* ISO 14443-A UID can be 4, 7, or 10 bytes */

/* UID read from a tag */
typedef struct {
    uint8_t uid[PN532_MAX_UID_LEN];
    uint8_t uid_len;
} nfc_uid_t;

/*========================================================================
 *  TAG-TO-FOLDER MAPPING
 *
 *  Each entry maps an NFC tag UID to a folder name on the SD card.
 *  The folder_name must match one of the subdirectory names under /sdcard
 *  (case-sensitive, no leading slash).
 *
 *  When an *unknown* tag is scanned the UID is printed on the serial
 *  monitor so you can copy it into the table in PN532.c.
 *========================================================================*/
typedef struct {
    uint8_t  uid[PN532_MAX_UID_LEN];
    uint8_t  uid_len;
    char     folder_name[50];
} nfc_tag_mapping_t;

/* Driver API */
esp_err_t   PN532_Init(void);
bool        PN532_ReadPassiveTarget(nfc_uid_t *uid);
const char* PN532_LookupFolder(const nfc_uid_t *uid);

/* FreeRTOS task – polls for tags and triggers folder playback */
void NFC_Task(void *parameter);
