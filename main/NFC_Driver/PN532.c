#include "PN532.h"
#include "LVGL_Music.h"

#include "driver/uart.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>

static const char *TAG = "PN532";

/*==========================================================================
 *  PN532 UART (HSU) framing constants
 *==========================================================================*/
#define PN532_PREAMBLE      0x00
#define PN532_STARTCODE1    0x00
#define PN532_STARTCODE2    0xFF
#define PN532_POSTAMBLE     0x00
#define PN532_HOSTTOPN532   0xD4
#define PN532_PN532TOHOST   0xD5

/* PN532 commands used here */
#define PN532_CMD_GETFIRMWAREVERSION    0x02
#define PN532_CMD_SAMCONFIGURATION      0x14
#define PN532_CMD_INLISTPASSIVETARGET   0x4A

#define PN532_UART_BUF_SIZE  256

static bool pn532_initialised = false;

/*==========================================================================
 *  TAG-TO-FOLDER MAPPING TABLE  –  EDIT THIS!
 *
 *  Scan a tag while the serial monitor is open.  The UID will be printed
 *  as hex bytes, e.g. "04:A1:2B:3C".  Copy those bytes into a new row
 *  below and set folder_name to the SD-card subdirectory that should play.
 *
 *  Example
 *  -------
 *  { .uid = {0x04, 0xA1, 0x2B, 0x3C},        .uid_len = 4, .folder_name = "Rock"    },
 *  { .uid = {0x04, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66}, .uid_len = 7, .folder_name = "Jazz" },
 *==========================================================================*/
static const nfc_tag_mapping_t tag_map[] = {
    /* >>> ADD YOUR MAPPINGS HERE <<< */
    // { .uid = {0x04, 0xAB, 0xCD, 0xEF}, .uid_len = 4, .folder_name = "MyFolder" },
    {.uid = {0x23, 0x51, 0xD3, 0xAD}, .uid_len = 4, .folder_name = "01 Maja Geburt" },
    { .uid = {0xC3, 0x57, 0x1C, 0xAE}, .uid_len = 4, .folder_name = "02 Der Schmetterlingsball" },
    { .uid = {0xE3, 0x1E, 0x22, 0xAE}, .uid_len = 4, .folder_name = "03 Willi zieht aus" },
    { .uid = {0xC3, 0xE0, 0xCF, 0xAE}, .uid_len = 4, .folder_name = "04 Majas Kuchenrezept" },
    { .uid = {0xB3, 0xDD, 0xF6, 0xAD}, .uid_len = 4, .folder_name = "05 Die falsche Wespe" },
    { .uid = {0x03, 0x62, 0x31, 0x15}, .uid_len = 4, .folder_name = "02-Regenbogenfisch" },
    { .uid = {0xF3, 0x43, 0x1B, 0x17}, .uid_len = 4, .folder_name = "05-Kinderlied" },
    { .uid = {0xA3, 0xAA, 0x60, 0x15}, .uid_len = 4, .folder_name = "06-Fiha2" },
    { .uid = {0x83, 0x28, 0x50, 0xAE}, .uid_len = 4, .folder_name = "07-AliBaba" },
    { .uid = {0x83, 0x6D, 0x62, 0xAE}, .uid_len = 4, .folder_name = "08-Lupo_capretti" }, 
    { .uid = {0x83, 0x0A, 0x60, 0xAE}, .uid_len = 4, .folder_name = "09-Cappuccetto" },
    { .uid = {0xA3, 0x74, 0xC3, 0xAD}, .uid_len = 4, .folder_name = "10-Cenerentola" }, 
    { .uid = {0x33, 0xF1, 0xA0, 0x15}, .uid_len = 4, .folder_name = "11-Vivaldi" },
    { .uid = {0x33, 0x4E, 0xF2, 0x16}, .uid_len = 4, .folder_name = "12-Slovak" },
    { .uid = {0xD3, 0x50, 0x24, 0xAE}, .uid_len = 4, .folder_name = "13-Fiha" }, 
    { .uid = {0xC3, 0xDA, 0x66, 0x17}, .uid_len = 4, .folder_name = "14-Weinachtslied" },
    { .uid = {0x03, 0x1E, 0xC5, 0xAD}, .uid_len = 4, .folder_name = "23-Oceania_1" },     
};
#define TAG_MAP_COUNT  (sizeof(tag_map) / sizeof(tag_map[0]))

/*==========================================================================
 *  Low-level UART helpers
 *
 *  The PN532 HSU (High Speed UART) protocol uses the same frame format as
 *  I2C/SPI but without the leading ready-status byte.  Frames go straight
 *  on the wire:
 *
 *    [preamble] [startcode1] [startcode2] [LEN] [LCS] [TFI] [DATA…] [DCS] [postamble]
 *
 *  After sending a command the PN532 replies with a 6-byte ACK frame,
 *  then (after processing) a response frame.
 *==========================================================================*/

/* Initialise UART1 for PN532 communication */
static esp_err_t pn532_uart_init(void)
{
    uart_config_t uart_config = {
        .baud_rate  = PN532_UART_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t ret;
    ret = uart_param_config(PN532_UART_NUM, &uart_config);
    if (ret != ESP_OK) return ret;
    ret = uart_set_pin(PN532_UART_NUM,
                       PN532_UART_TX_PIN, PN532_UART_RX_PIN,
                       UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (ret != ESP_OK) return ret;
    ret = uart_driver_install(PN532_UART_NUM,
                              PN532_UART_BUF_SIZE, 0,
                              0, NULL, 0);
    return ret;
}

/* Send a command frame to the PN532 over UART.
 *   cmd      – command byte(s) (first byte is the command code)
 *   cmd_len  – number of bytes in cmd[]
 */
static esp_err_t pn532_write_command(const uint8_t *cmd, uint8_t cmd_len)
{
    /* Flush any stale data in the RX buffer */
    uart_flush_input(PN532_UART_NUM);

    uint8_t frame[cmd_len + 8];
    uint8_t len = cmd_len + 1;               /* +1 for TFI byte */

    frame[0] = PN532_PREAMBLE;
    frame[1] = PN532_STARTCODE1;
    frame[2] = PN532_STARTCODE2;
    frame[3] = len;
    frame[4] = (uint8_t)(~len + 1);          /* LCS */
    frame[5] = PN532_HOSTTOPN532;             /* TFI */

    uint8_t sum = PN532_HOSTTOPN532;
    for (uint8_t i = 0; i < cmd_len; i++) {
        frame[6 + i] = cmd[i];
        sum += cmd[i];
    }
    frame[6 + cmd_len] = (uint8_t)(~sum + 1);  /* DCS */
    frame[7 + cmd_len] = PN532_POSTAMBLE;

    int written = uart_write_bytes(PN532_UART_NUM, (const char *)frame, cmd_len + 8);
    if (written < 0) {
        ESP_LOGE(TAG, "UART write failed");
        return ESP_FAIL;
    }
    return ESP_OK;
}

/* Read exactly `len` bytes from the UART with a timeout.
 * Returns the number of bytes actually read. */
static int pn532_uart_read(uint8_t *buf, int len, uint32_t timeout_ms)
{
    return uart_read_bytes(PN532_UART_NUM, buf, len,
                           pdMS_TO_TICKS(timeout_ms));
}

/* Read an ACK frame (6 bytes): 00 00 FF 00 FF 00 */
static bool pn532_read_ack(uint32_t timeout_ms)
{
    uint8_t ack[6];
    int n = pn532_uart_read(ack, 6, timeout_ms);
    if (n < 6) {
        ESP_LOGE(TAG, "ACK read timeout (got %d bytes)", n);
        return false;
    }
    if (ack[0] != 0x00 || ack[1] != 0x00 || ack[2] != 0xFF ||
        ack[3] != 0x00 || ack[4] != 0xFF || ack[5] != 0x00) {
        ESP_LOGE(TAG, "Invalid ACK: %02X %02X %02X %02X %02X %02X",
                 ack[0], ack[1], ack[2], ack[3], ack[4], ack[5]);
        return false;
    }
    return true;
}

/* Read a response frame from the PN532.
 *   buf      – output buffer (data bytes AFTER the TFI, i.e. first byte
 *              is the response-command code)
 *   buf_len  – max bytes to write into buf
 *   timeout_ms – milliseconds to wait
 *
 *   Returns the number of data bytes placed in buf, or -1 on error.
 */
static int pn532_read_response(uint8_t *buf, uint8_t buf_len, uint32_t timeout_ms)
{
    /* 1. Read ACK */
    if (!pn532_read_ack(timeout_ms))
        return -1;

    /* 2. Read response frame header: preamble(1) + startcode(2) + LEN(1) + LCS(1) = 5 bytes */
    uint8_t hdr[5];
    int n = pn532_uart_read(hdr, 5, timeout_ms);
    if (n < 5) {
        ESP_LOGD(TAG, "Response header timeout (got %d bytes)", n);
        return -1;
    }

    /* Validate start code */
    if (hdr[0] != 0x00 || hdr[1] != 0x00 || hdr[2] != 0xFF) {
        ESP_LOGE(TAG, "Bad start code: %02X %02X %02X", hdr[0], hdr[1], hdr[2]);
        return -1;
    }

    uint8_t frame_len = hdr[3];              /* LEN (includes TFI + data) */
    /* uint8_t lcs = hdr[4]; */               /* LCS – we skip the check for simplicity */

    /* 3. Read TFI + data + DCS + postamble = frame_len + 2 bytes */
    uint8_t body[64];
    int body_read = frame_len + 2;           /* +1 DCS, +1 postamble */
    if (body_read > (int)sizeof(body)) body_read = sizeof(body);

    n = pn532_uart_read(body, body_read, timeout_ms);
    if (n < frame_len + 1) {                 /* need at least TFI + data + DCS */
        ESP_LOGE(TAG, "Response body timeout (got %d, expected %d)", n, body_read);
        return -1;
    }

    /* body[0] = TFI (0xD5) */
    if (body[0] != PN532_PN532TOHOST) {
        ESP_LOGE(TAG, "Bad TFI: 0x%02X", body[0]);
        return -1;
    }

    uint8_t data_len = frame_len - 1;        /* subtract TFI byte */
    if (data_len > buf_len) data_len = buf_len;
    memcpy(buf, &body[1], data_len);
    return data_len;
}

/*==========================================================================
 *  PN532 wakeup
 *
 *  In HSU mode the PN532 goes to sleep after ~1 s of inactivity.
 *  Sending a long preamble of 0x55 bytes followed by the start codes
 *  wakes it up.  We simply send the wake-up sequence and give it a
 *  moment to power on.
 *==========================================================================*/
static void pn532_wakeup(void)
{
    uint8_t wakeup[] = { 0x55, 0x55, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                         //0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 
                        };
    uart_write_bytes(PN532_UART_NUM, (const char *)wakeup, sizeof(wakeup));
    // vTaskDelay(pdMS_TO_TICKS(100));
    uart_flush_input(PN532_UART_NUM);
}

/*==========================================================================
 *  Public API
 *==========================================================================*/

esp_err_t PN532_Init(void)
{
    /* 0. Set up UART */
    esp_err_t ret = pn532_uart_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialise UART%d: %s", PN532_UART_NUM, esp_err_to_name(ret));
        return ret;
    }

    /* Wake the PN532 from sleep (HSU mode sleeps after ~1 s idle) */
    pn532_wakeup();

    /* 1. GetFirmwareVersion – proves the chip is on the bus */
    uint8_t cmd_fw[] = { PN532_CMD_GETFIRMWAREVERSION };
    ret = pn532_write_command(cmd_fw, sizeof(cmd_fw));
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "PN532 not responding on UART%d (TX=%d, RX=%d)",
                 PN532_UART_NUM, PN532_UART_TX_PIN, PN532_UART_RX_PIN);
        return ret;
    }

    uint8_t fw[5];
    int len = pn532_read_response(fw, sizeof(fw), 1000);
    if (len < 4) {
        ESP_LOGE(TAG, "GetFirmwareVersion failed (len=%d)", len);
        return ESP_FAIL;
    }
    /* fw[0]=0x03 (response code), fw[1]=IC, fw[2]=Ver, fw[3]=Rev */
    ESP_LOGI(TAG, "PN532 found — IC:0x%02X  FW:%d.%d", fw[1], fw[2], fw[3]);

    /* 2. SAMConfiguration – normal mode, no timeout, IRQ off */
    uint8_t cmd_sam[] = { PN532_CMD_SAMCONFIGURATION, 0x01, 0x00, 0x01 };
    ret = pn532_write_command(cmd_sam, sizeof(cmd_sam));
    if (ret != ESP_OK) return ret;

    uint8_t sam_resp[1];
    if (pn532_read_response(sam_resp, sizeof(sam_resp), 1000) < 0) {
        ESP_LOGE(TAG, "SAMConfiguration failed");
        return ESP_FAIL;
    }

    pn532_initialised = true;
    ESP_LOGI(TAG, "PN532 initialised on UART%d — ready to scan tags", PN532_UART_NUM);
    return ESP_OK;
}

bool PN532_ReadPassiveTarget(nfc_uid_t *uid)
{
    if (!pn532_initialised) return false;

    /* Wake PN532 in case it went to sleep (HSU mode sleeps quickly) */
    pn532_wakeup();

    /* InListPassiveTarget: 1 target, baud-rate 106 kbps type A */
    uint8_t cmd[] = { PN532_CMD_INLISTPASSIVETARGET, 0x01, 0x00 };
    if (pn532_write_command(cmd, sizeof(cmd)) != ESP_OK)
        return false;

    uint8_t resp[20];
    int len = pn532_read_response(resp, sizeof(resp), 300);
    if (len < 2) return false;

    /* resp[0] = 0x4B (response code)  resp[1] = number of targets */
    if (resp[0] != 0x4B || resp[1] == 0)
        return false;

    /* ISO 14443-A layout inside resp[]:
     *   [2]      target number
     *   [3..4]   SENS_RES (ATQA)
     *   [5]      SEL_RES  (SAK)
     *   [6]      UID length
     *   [7..]    UID bytes
     */
    uint8_t uid_len = resp[6];
    if (uid_len > PN532_MAX_UID_LEN) uid_len = PN532_MAX_UID_LEN;

    uid->uid_len = uid_len;
    memcpy(uid->uid, &resp[7], uid_len);
    return true;
}

const char *PN532_LookupFolder(const nfc_uid_t *uid)
{
    for (size_t i = 0; i < TAG_MAP_COUNT; i++) {
        if (tag_map[i].uid_len == uid->uid_len &&
            memcmp(tag_map[i].uid, uid->uid, uid->uid_len) == 0) {
            return tag_map[i].folder_name;
        }
    }
    return NULL;
}

/*==========================================================================
 *  NFC polling task  (runs on core 0)
 *
 *  – Polls the PN532 every ~500 ms for a passive ISO 14443-A tag.
 *  – On detection it prints the UID to serial and looks it up in the
 *    mapping table.
 *  – If mapped, it requests folder playback through the LVGL-safe
 *    LVGL_Request_Play_Folder() function (processed from the LVGL
 *    timer in the main-loop context, so there is no thread-safety
 *    issue with the GUI).
 *  – A simple debounce prevents the same tag from re-triggering
 *    until it is removed and re-tapped.
 *==========================================================================*/
void NFC_Task(void *parameter)
{
    /* Give the rest of the system a moment to finish booting */
    vTaskDelay(pdMS_TO_TICKS(3000));

    if (PN532_Init() != ESP_OK) {
        ESP_LOGW(TAG, "PN532 not available — NFC task stopping");
        vTaskDelete(NULL);
        return;
    }

    nfc_uid_t last_uid;
    memset(&last_uid, 0, sizeof(last_uid));

    while (1) {
        nfc_uid_t uid;
        if (PN532_ReadPassiveTarget(&uid)) {
            /* ---- new tag? (debounce) ---- */
            bool same = (uid.uid_len == last_uid.uid_len) &&
                        (memcmp(uid.uid, last_uid.uid, uid.uid_len) == 0);
            if (!same) {
                /* Print UID for the user */
                char uid_str[PN532_MAX_UID_LEN * 3 + 1];
                int pos = 0;
                for (int i = 0; i < uid.uid_len; i++) {
                    pos += snprintf(uid_str + pos, sizeof(uid_str) - pos,
                                    "%02X%s", uid.uid[i],
                                    (i < uid.uid_len - 1) ? ":" : "");
                }
                ESP_LOGI(TAG, "*** NFC tag detected — UID: %s ***", uid_str);

                const char *folder = PN532_LookupFolder(&uid);
                if (folder) {
                    ESP_LOGI(TAG, "Mapped to folder \"%s\" — starting playback", folder);
                    LVGL_Request_Play_Folder(folder);
                } else {
                    ESP_LOGW(TAG, "Unknown tag.  To map it, add this line to "
                             "tag_map[] in NFC_Driver/PN532.c:");
                    /* Build a C initialiser the user can copy-paste */
                    char init[128];
                    int p = snprintf(init, sizeof(init),
                                     "{ .uid = {");
                    for (int i = 0; i < uid.uid_len; i++)
                        p += snprintf(init + p, sizeof(init) - p,
                                      "0x%02X%s", uid.uid[i],
                                      (i < uid.uid_len - 1) ? ", " : "");
                    snprintf(init + p, sizeof(init) - p,
                             "}, .uid_len = %d, .folder_name = \"???\" },",
                             uid.uid_len);
                    ESP_LOGW(TAG, "  %s", init);
                }
                memcpy(&last_uid, &uid, sizeof(nfc_uid_t));
            }
        } else {
            /* No tag present → reset debounce so the same tag can be
             * used again after being removed and re-tapped. */
            memset(&last_uid, 0, sizeof(last_uid));
        }

        vTaskDelay(pdMS_TO_TICKS(500));
    }

    vTaskDelete(NULL);
}
