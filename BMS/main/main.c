/* TOPBMS CAN V9.8 starting point. Verify protocol assumptions on hardware. */
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/uart.h"
#include "driver/uart_vfs.h"
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wcpp"
#include "driver/twai.h"
#pragma GCC diagnostic pop

#define CAN_TX_GPIO GPIO_NUM_21
#define CAN_RX_GPIO GPIO_NUM_22
#define BMS_DATA_ID 0xF5
#define BMS_CMD_ID 0xF4
#define SOC_SCALE 1.0f /* Compare raw SOC against the BMS display. */

static const char *TAG = "BMS_CAN";
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
typedef struct {
    uint16_t status;
    uint8_t default_channel;
    bool have_status, have_default;
    uint32_t frames;
} bms_state_t;
static bms_state_t state;

static uint16_t be16(uint8_t hi, uint8_t lo) { return ((uint16_t)hi << 8) | lo; }
static bool bit(uint16_t word, unsigned n) { return (word & (1U << n)) != 0; }
static bms_state_t snapshot(void)
{
    bms_state_t copy;
    portENTER_CRITICAL(&lock);
    copy = state;
    portEXIT_CRITICAL(&lock);
    return copy;
}

/* Success means queued by TWAI, not accepted or acted upon by the BMS. */
static void send_command(uint8_t command, uint16_t value)
{
    twai_message_t msg = {0};
    msg.identifier = BMS_CMD_ID;
    msg.extd = 1;
    msg.data_length_code = 8;
    msg.data[0] = command;
    msg.data[1] = value >> 8;
    msg.data[2] = value & 0xff;
    esp_err_t err = twai_transmit(&msg, pdMS_TO_TICKS(100));
    ESP_LOGI(TAG, "TX cmd=0x%02X value=0x%04X: %s (queue result)", command, value, esp_err_to_name(err));
}

static void handle_frame(const twai_message_t *msg)
{
    if (!msg->extd || msg->rtr || msg->identifier != BMS_DATA_ID || msg->data_length_code < 7) return;
    const uint8_t *d = msg->data;
    portENTER_CRITICAL(&lock);
    state.frames++;
    portEXIT_CRITICAL(&lock);
    switch (d[0]) {
    case 0x03:
        ESP_LOGI(TAG, "[Grp3] TotalV=%.1fV TotalI=%.1fA TotalP=%.1fkW",
                 be16(d[1], d[2]) * 0.1f, (int16_t)be16(d[3], d[4]) * 0.1f,
                 (int16_t)be16(d[5], d[6]) * 0.1f);
        break;
    case 0x04:
        ESP_LOGI(TAG, "[Grp4] SOC=%.1f%% (raw=%u) usedRaw=%u chargeRaw=%u",
                 be16(d[3], d[4]) * SOC_SCALE, be16(d[3], d[4]), be16(d[1], d[2]), be16(d[5], d[6]));
        break;
    case 0x06: {
        uint16_t value = be16(d[3], d[4]);
        portENTER_CRITICAL(&lock);
        bool changed = !state.have_status || state.status != value;
        state.status = value;
        state.have_status = true;
        portEXIT_CRITICAL(&lock);
        if (changed) ESP_LOGI(TAG, "[Grp6] status=0x%04X channel=%s overI=%d overT=%d stringErr=%d overChg=%d overDis=%d bal=%d",
            value, bit(value, 8) ? "ON" : "OFF", bit(value, 4), bit(value, 1), bit(value, 3), bit(value, 2), bit(value, 5), bit(value, 6));
        break;
    }
    case 0x07:
        ESP_LOGI(TAG, "[Grp7] Cell1=%.3fV Cell2=%.3fV Cell3=%.3fV",
                 be16(d[1], d[2]) * 0.001f, be16(d[3], d[4]) * 0.001f, be16(d[5], d[6]) * 0.001f);
        break;
    case 0x54: {
        if (msg->data_length_code < 8) break;
        portENTER_CRITICAL(&lock);
        bool changed = !state.have_default || state.default_channel != d[7];
        state.default_channel = d[7];
        state.have_default = true;
        portEXIT_CRITICAL(&lock);
        if (changed) ESP_LOGI(TAG, "[Grp84] Hall=%u FanStart=%uC PTCStart=%uC DefaultChannel=0x%02X",
                              be16(d[1], d[2]), be16(d[3], d[4]), be16(d[5], d[6]), d[7]);
        break;
    }
    default: break;
    }
}

static void receive_task(void *arg)
{
    twai_message_t msg;
    while (1) if (twai_receive(&msg, pdMS_TO_TICKS(1000)) == ESP_OK) handle_frame(&msg);
}

static void handshake_task(void *arg)
{
    while (1) {
        send_command(0x10, 0x0002);
        send_command(0x1C, 0x0002);
        vTaskDelay(pdMS_TO_TICKS(snapshot().frames ? 5000 : 2000));
    }
}

static void status_task(void *arg)
{
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(5000));
        twai_status_info_t s;
        if (twai_get_status_info(&s) != ESP_OK) continue;
        ESP_LOGI(TAG, "CAN state=%d frames=%" PRIu32 " tx_err=%" PRIu32 " rx_err=%" PRIu32 " tx_failed=%" PRIu32 " bus_err=%" PRIu32,
                 s.state, snapshot().frames, s.tx_error_counter, s.rx_error_counter, s.tx_failed_count, s.bus_error_count);
        if (s.state == TWAI_STATE_BUS_OFF) {
            ESP_LOGW(TAG, "CAN bus off; initiating recovery");
            esp_err_t err = twai_initiate_recovery();
            if (err != ESP_OK) ESP_LOGE(TAG, "Recovery failed: %s", esp_err_to_name(err));
        } else if (s.state == TWAI_STATE_STOPPED) {
            esp_err_t err = twai_start();
            if (err != ESP_OK) ESP_LOGE(TAG, "Restart failed: %s", esp_err_to_name(err));
        }
    }
}

static void console_task(void *arg)
{
    char line[32];
    ESP_LOGI(TAG, "Commands: on | off | defon | defoff | query");
    while (1) {
        if (fgets(line, sizeof(line), stdin)) {
            line[strcspn(line, "\r\n")] = 0;
            if (!strcasecmp(line, "on")) send_command(0x07, 0x0001);
            else if (!strcasecmp(line, "off")) send_command(0x07, 0x0002);
            else if (!strcasecmp(line, "defon")) send_command(0x0C, 0x0001);
            else if (!strcasecmp(line, "defoff")) send_command(0x0C, 0x0002);
            else if (!strcasecmp(line, "query")) {
                bms_state_t s = snapshot();
                ESP_LOGI(TAG, "Live channel: %s; power-on default: %s",
                    s.have_status ? (bit(s.status, 8) ? "ON" : "OFF") : "unknown",
                    !s.have_default ? "unknown" : s.default_channel == 1 ? "ON" : s.default_channel == 2 ? "OFF" : "invalid value");
                if (s.have_status) ESP_LOGI(TAG, "Status=0x%04X overI=%d overT=%d stringErr=%d overChg=%d overDis=%d",
                    s.status, bit(s.status, 4), bit(s.status, 1), bit(s.status, 3), bit(s.status, 2), bit(s.status, 5));
            } else if (line[0]) ESP_LOGW(TAG, "Unknown command: %s", line);
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

void app_main(void)
{
    setvbuf(stdin, NULL, _IONBF, 0);
    uart_vfs_dev_port_set_rx_line_endings(UART_NUM_0, ESP_LINE_ENDINGS_CR);
    uart_vfs_dev_port_set_tx_line_endings(UART_NUM_0, ESP_LINE_ENDINGS_CRLF);
    esp_err_t err = uart_driver_install(UART_NUM_0, 256, 0, 0, NULL, 0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) ESP_LOGE(TAG, "UART install: %s", esp_err_to_name(err));
    else uart_vfs_dev_use_driver(UART_NUM_0);
    twai_general_config_t general = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_GPIO, CAN_RX_GPIO, TWAI_MODE_NORMAL);
    twai_timing_config_t timing = TWAI_TIMING_CONFIG_250KBITS();
    twai_filter_config_t filter = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    ESP_ERROR_CHECK(twai_driver_install(&general, &timing, &filter));
    ESP_ERROR_CHECK(twai_start());
    ESP_LOGI(TAG, "TWAI TX=%d RX=%d, 250 kbit/s; listening for extended ID 0x%X", CAN_TX_GPIO, CAN_RX_GPIO, BMS_DATA_ID);
    xTaskCreate(receive_task, "twai_rx", 4096, NULL, 5, NULL);
    xTaskCreate(handshake_task, "twai_hs", 3072, NULL, 4, NULL);
    xTaskCreate(status_task, "twai_st", 3072, NULL, 3, NULL);
    xTaskCreate(console_task, "console", 3072, NULL, 3, NULL);
}
