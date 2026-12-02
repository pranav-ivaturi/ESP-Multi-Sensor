/* Slave 3: PT100 #3 and #4, Hall #2, and CAN. */
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"

static const char *TAG = "SLAVE3";
#define SPI_BUS SPI2_HOST
#define RTD_REF_OHMS 430.0f
#define RTD_NOMINAL_OHMS 100.0f
/* Set to 0 for 2- or 4-wire probes; match the MAX31865 board jumpers. */
#define RTD_THREE_WIRE 1
/* Test mode: set to 0 and rebuild when the real PT100 converters are fitted. */
#define SIMULATE_PT100 1
#define SIMULATED_PT3_C 25.0f
#define SIMULATED_PT4_C 30.0f
#define CAN_TX GPIO_NUM_5
#define CAN_RX GPIO_NUM_4
static spi_device_handle_t rtd[2];
static bool rtd_ready[2];
static adc_oneshot_unit_handle_t adc;
static bool hall_adc_ready[2];
static bool hall_gpio_ready;
static twai_node_handle_t can;
static bool can_ready;
static bool can_stalled;

static esp_err_t reg_write(spi_device_handle_t dev, uint8_t reg, uint8_t value)
{
    uint8_t data[2] = { (uint8_t)(reg | 0x80), value };
    spi_transaction_t t = { .length = 16, .tx_buffer = data };
    return spi_device_polling_transmit(dev, &t);
}

static esp_err_t reg_read(spi_device_handle_t dev, uint8_t reg, uint8_t *out, size_t n)
{
    if (n > 2) return ESP_ERR_INVALID_ARG;
    uint8_t tx[3] = { (uint8_t)(reg & 0x7f), 0xff, 0xff }, rx[3] = {0};
    spi_transaction_t t = { .length = (n + 1) * 8, .tx_buffer = tx, .rx_buffer = rx };
    esp_err_t err = spi_device_polling_transmit(dev, &t);
    if (err == ESP_OK) for (size_t i = 0; i < n; ++i) out[i] = rx[i + 1];
    return err;
}

static void init_rtds(void)
{
    spi_bus_config_t bus = { .mosi_io_num = 23, .miso_io_num = 19, .sclk_io_num = 18,
                             .quadwp_io_num = -1, .quadhd_io_num = -1 };
    esp_err_t err = spi_bus_initialize(SPI_BUS, &bus, SPI_DMA_CH_AUTO);
    if (err != ESP_OK) { ESP_LOGE(TAG, "SPI unavailable: %s", esp_err_to_name(err)); return; }
    const int cs[2] = {15, 13};
    for (int i = 0; i < 2; ++i) {
        spi_device_interface_config_t cfg = { .clock_speed_hz = 1000000, .mode = 1,
                                               .spics_io_num = cs[i], .queue_size = 1 };
        err = spi_bus_add_device(SPI_BUS, &cfg, &rtd[i]);
        /* Bias on, continuous conversion, clear faults, 50 Hz filter. */
        if (err == ESP_OK) err = reg_write(rtd[i], 0, (uint8_t)(0xC3 | (RTD_THREE_WIRE ? 0x10 : 0)));
        rtd_ready[i] = err == ESP_OK;
        if (!rtd_ready[i]) ESP_LOGE(TAG, "PT100 #%d interface unavailable: %s", i + 3, esp_err_to_name(err));
    }
}

static bool read_rtd(int i, float *temperature, uint8_t *fault)
{
    uint8_t raw[2], cfg;
    *fault = 0xff;
    if (!rtd_ready[i] || reg_read(rtd[i], 1, raw, 2) != ESP_OK ||
        reg_read(rtd[i], 7, fault, 1) != ESP_OK) return false;
    if (*fault || (raw[1] & 1)) {
        if (reg_read(rtd[i], 0, &cfg, 1) == ESP_OK) (void)reg_write(rtd[i], 0, cfg | 2);
        return false;
    }
    uint16_t value = (uint16_t)(((uint16_t)raw[0] << 8 | raw[1]) >> 1);
    /* Extreme ADC values cannot be valid PT100 measurements. */
    if (value == 0 || value == 0x7fff) return false;
    float resistance = value * RTD_REF_OHMS / 32768.0f;
    const float a = 3.90830e-3f, b = -5.775e-7f;
    float disc = a*a - 4*b*(1.0f - resistance / RTD_NOMINAL_OHMS);
    if (disc < 0) return false;
    float t = (-a + sqrtf(disc)) / (2*b);
    if (t < 0) {
        float r = resistance * 100.0f / RTD_NOMINAL_OHMS;
        t = -242.02f + 2.2228f*r + 2.5859e-3f*r*r - 4.8260e-6f*r*r*r
            - 2.8183e-8f*r*r*r*r + 1.5243e-10f*r*r*r*r*r;
    }
    if (!isfinite(t) || t < -200 || t > 327.67f) return false;
    *temperature = t;
    return true;
}

static void init_halls(void)
{
    adc_oneshot_unit_init_cfg_t unit = { .unit_id = ADC_UNIT_1 };
    if (adc_oneshot_new_unit(&unit, &adc) != ESP_OK) return;
    adc_oneshot_chan_cfg_t cfg = { .bitwidth = ADC_BITWIDTH_DEFAULT, .atten = ADC_ATTEN_DB_12 };
    hall_adc_ready[0] = adc_oneshot_config_channel(adc, ADC_CHANNEL_6, &cfg) == ESP_OK;
    gpio_config_t pins = { .pin_bit_mask = (1ULL << 27), .mode = GPIO_MODE_INPUT,
                           .pull_up_en = GPIO_PULLUP_DISABLE, .pull_down_en = GPIO_PULLDOWN_DISABLE,
                           .intr_type = GPIO_INTR_DISABLE };
    hall_gpio_ready = gpio_config(&pins) == ESP_OK;
}

static bool init_can(void)
{
    twai_onchip_node_config_t cfg = { .io_cfg.tx = CAN_TX, .io_cfg.rx = CAN_RX,
                                      .bit_timing.bitrate = 500000, .tx_queue_depth = 4 };
    esp_err_t err = twai_new_node_onchip(&cfg, &can);
    if (err == ESP_OK) err = twai_node_enable(can);
    if (err != ESP_OK) ESP_LOGE(TAG, "CAN unavailable: %s", esp_err_to_name(err));
    return err == ESP_OK;
}

static void put16(uint8_t *p, uint16_t n) { p[0] = n >> 8; p[1] = n; }
static bool send_frame(uint32_t id, uint8_t data[8])
{
    if (!can_ready || can_stalled) return false;
    static twai_frame_t f;
    f = (twai_frame_t){ .header.id = id, .header.ide = false, .buffer = data, .buffer_len = 8 };
    esp_err_t err = twai_node_transmit(can, &f, 100);
    if (err == ESP_OK) {
        err = twai_node_transmit_wait_all_done(can, 100);
        if (err != ESP_OK) can_stalled = true;
    }
    return err == ESP_OK;
}

void app_main(void)
{
    if (!SIMULATE_PT100) init_rtds();
    else ESP_LOGW(TAG, "PT100 TEST MODE: simulated temperatures; CAN temperatures invalid");
    init_halls(); can_ready = init_can();
    vTaskDelay(pdMS_TO_TICKS(100));
    uint16_t seq = 0;
    /* Persistent buffers remain valid even if transmission times out. */
    static uint8_t txdata[3][8];
    TickType_t last_sample = xTaskGetTickCount();
    while (1) {
        float t[2] = {NAN, NAN}; uint8_t fault[2];
        bool tv[2] = {false, false};
        fault[0] = fault[1] = 0xff;
        if (SIMULATE_PT100) {
            t[0] = SIMULATED_PT3_C;
            t[1] = SIMULATED_PT4_C;
        } else {
            tv[0] = read_rtd(0, &t[0], &fault[0]);
            tv[1] = read_rtd(1, &t[1], &fault[1]);
        }
        int h[2] = {0, 0};
        bool hv[2] = {hall_adc_ready[0] && adc_oneshot_read(adc, ADC_CHANNEL_6, &h[0]) == ESP_OK, false};
        int d0 = hall_gpio_ready ? gpio_get_level(GPIO_NUM_27) : 0;
        int d1 = 0;
        uint8_t temps[8] = {0}, halls[8] = {0}, status[8] = {0};
        put16(temps, tv[0] ? (uint16_t)(int16_t)lroundf(t[0]*100) : 0x8000);
        put16(temps+2, tv[1] ? (uint16_t)(int16_t)lroundf(t[1]*100) : 0x8000);
        temps[4] = fault[0]; temps[5] = fault[1]; put16(temps+6, seq);
        put16(halls, hv[0] ? (uint16_t)h[0] : 0xffff);
        put16(halls+2, hv[1] ? (uint16_t)h[1] : 0xffff);
        halls[4] = d0; halls[5] = d1; put16(halls+6, seq);
        status[0] = (tv[0] ? 1 : 0) | (tv[1] ? 2 : 0) | (hv[0] ? 4 : 0) | (hv[1] ? 8 : 0) | (hall_gpio_ready ? 16 : 0);
        for (int i = 1; i < 6; ++i) status[i] = 0;
        status[1] = SIMULATE_PT100 ? 0x03 : 0;
        put16(status+6, seq);
        if (!can_stalled) for (int i = 0; i < 8; ++i) { txdata[0][i] = temps[i]; txdata[1][i] = halls[i]; txdata[2][i] = status[i]; }
        bool sent1 = send_frame(0x300, txdata[0]), sent2 = send_frame(0x301, txdata[1]), sent3 = send_frame(0x302, txdata[2]);
        ESP_LOGI(TAG, "#%u PT3=%.2f (%s, %02x) PT4=%.2f (%s, %02x) Hall2=%d/%d (ADC %s) CAN=%s",
                 seq, t[0], SIMULATE_PT100 ? "SIMULATED" : (tv[0] ? "ok" : "invalid"), fault[0],
                 t[1], SIMULATE_PT100 ? "SIMULATED" : (tv[1] ? "ok" : "invalid"), fault[1],
                 h[0], d0, hv[0] ? "read" : "unavailable", sent1 && sent2 && sent3 ? "sent" : "unavailable");
        ++seq;
        vTaskDelayUntil(&last_sample, pdMS_TO_TICKS(1000));
    }
}
