#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "tinyusb.h"
#include "tusb_cdc_acm.h"

static const char *TAG = "usb-cdc";

static uint8_t rx_buf[CONFIG_TINYUSB_CDC_RX_BUFSIZE];

static const char *parity_str(uint8_t parity)
{
    switch (parity) {
    case 0: return "None";
    case 1: return "Odd";
    case 2: return "Even";
    case 3: return "Mark";
    case 4: return "Space";
    default: return "?";
    }
}

static const char *stop_bits_str(uint8_t stop_bits)
{
    switch (stop_bits) {
    case 0: return "1";
    case 1: return "1.5";
    case 2: return "2";
    default: return "?";
    }
}

static void cdc_rx_callback(int itf, cdcacm_event_t *event)
{
    size_t rx_size = 0;
    esp_err_t ret = tinyusb_cdcacm_read(itf, rx_buf, sizeof(rx_buf), &rx_size);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Read error");
        return;
    }
    ESP_LOGI(TAG, "RX %d bytes", rx_size);
    ESP_LOG_BUFFER_HEXDUMP(TAG, rx_buf, rx_size, ESP_LOG_DEBUG);
}

static void cdc_line_state_changed_callback(int itf, cdcacm_event_t *event)
{
    int dtr = event->line_state_changed_data.dtr;
    int rts = event->line_state_changed_data.rts;
    ESP_LOGW(TAG, "LINE STATE ch%d: DTR=%d RTS=%d", itf, dtr, rts);
}

static void cdc_line_coding_changed_callback(int itf, cdcacm_event_t *event)
{
    cdc_line_coding_t const *c = &event->line_coding_changed_data.p_line_coding;
    ESP_LOGW(TAG, "LINE CODING ch%d: %lu baud, %d data, %s parity, %s stop",
             itf,
             (unsigned long)c->bit_rate,
             c->data_bits,
             parity_str(c->parity),
             stop_bits_str(c->stop_bits));
}

// USB device-level callbacks — enumeration lifecycle
void tud_mount_cb(void)
{
    ESP_LOGW(TAG, "USB MOUNTED (enumeration complete)");
}

void tud_umount_cb(void)
{
    ESP_LOGW(TAG, "USB UNMOUNTED");
}

void tud_suspend_cb(bool remote_wakeup_en)
{
    ESP_LOGW(TAG, "USB SUSPENDED (remote_wakeup=%d)", remote_wakeup_en);
}

void tud_resume_cb(void)
{
    ESP_LOGW(TAG, "USB RESUMED");
}

// TinyUSB class-level callback — fires on every SET_CONTROL_LINE_STATE request
// This is the raw USB-level event, before esp_tinyusb's higher-level callback
void tud_cdc_line_state_cb(uint8_t itf, bool dtr, bool rts)
{
    ESP_LOGW(TAG, "tud_cdc_line_state_cb itf=%d DTR=%d RTS=%d", itf, dtr, rts);

    if (dtr) {
        ESP_LOGW(TAG, ">>> PORT OPENED (DTR asserted)");
    } else {
        ESP_LOGW(TAG, ">>> PORT CLOSED (DTR de-asserted)");
    }
}

void tud_cdc_send_break_cb(uint8_t itf, uint16_t duration_ms)
{
    if (duration_ms == 0xFFFF) {
        ESP_LOGW(TAG, "BREAK ch%d: ON (indefinite)", itf);
    } else if (duration_ms == 0) {
        ESP_LOGW(TAG, "BREAK ch%d: OFF", itf);
    } else {
        ESP_LOGW(TAG, "BREAK ch%d: %u ms", itf, duration_ms);
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "USB CDC initialization");

    const tinyusb_config_t tusb_cfg = {
        .device_descriptor = &(const tusb_desc_device_t){
            .bLength = sizeof(tusb_desc_device_t),
            .bDescriptorType = TUSB_DESC_DEVICE,
            .bcdUSB = 0x0200,
            .bDeviceClass = TUSB_CLASS_MISC,
            .bDeviceSubClass = MISC_SUBCLASS_COMMON,
            .bDeviceProtocol = MISC_PROTOCOL_IAD,
            .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
            .idVendor = 0x03EB,
            .idProduct = 0x2018,
            .bcdDevice = 0x0100,
            .iManufacturer = 0x01,
            .iProduct = 0x02,
            .iSerialNumber = 0x03,
            .bNumConfigurations = 0x01,
        },
        .string_descriptor = (const char *[]){
            [0] = "",
            [1] = "Atmel",
            [2] = "CDC Serial",
            [3] = "000000000001",
        },
        .string_descriptor_count = 4,
        .external_phy = false,
    };

    ESP_ERROR_CHECK(tinyusb_driver_install(&tusb_cfg));

    tinyusb_config_cdcacm_t acm_cfg = {
        .usb_dev = TINYUSB_DEV_DEFAULT,
        .cdc_port = TINYUSB_CDC_ACM_0,
        .rx_unread_buf_sz = 512,
        .callback_rx = &cdc_rx_callback,
        .callback_rx_wanted_char = NULL,
        .callback_line_state_changed = &cdc_line_state_changed_callback,
        .callback_line_coding_changed = &cdc_line_coding_changed_callback,
    };

    ESP_ERROR_CHECK(tusb_cdc_acm_init(&acm_cfg));

    ESP_LOGI(TAG, "USB CDC ready (VID=0x03EB, PID=0x2018)");
    ESP_LOGI(TAG, "Monitoring: DTR, RTS, line coding (baud/parity/stop/data), BREAK");
    ESP_LOGI(TAG, "Note: DCD/DSR/RI/CTS are device-to-host signals — set by us, not received");
}
