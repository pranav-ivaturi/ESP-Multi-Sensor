/* Slave 4: PT100 #5 and #6, analog pressure sensor, and CAN. */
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
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"

static const char *TAG = "SLAVE4";
#define RTD_REF_OHMS 430.0f
#define RTD_NOMINAL_OHMS 100.0f
/* Set to 1 only after verifying the divider and transfer function below. */
#define PRESSURE_CALIBRATION_CONFIRMED 0
/* Set to 0 for 2- or 4-wire probes; match the MAX31865 board jumpers. */
#define RTD_THREE_WIRE 0
#define CAN_TX GPIO_NUM_5
#define CAN_RX GPIO_NUM_4
static spi_device_handle_t rtd[2];
static bool rtd_ready[2];
static adc_oneshot_unit_handle_t adc;
static adc_cali_handle_t pressure_cali;
static bool pressure_ready;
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
    const int cs[2] = {25, 26}, sck[2] = {18, 14}, mosi[2] = {23, 13}, miso[2] = {19, 27};
    const spi_host_device_t host[2] = {SPI2_HOST, SPI3_HOST};
    for (int i = 0; i < 2; ++i) {
        spi_bus_config_t bus = { .mosi_io_num = mosi[i], .miso_io_num = miso[i], .sclk_io_num = sck[i],
                                 .quadwp_io_num = -1, .quadhd_io_num = -1 };
        esp_err_t err = spi_bus_initialize(host[i], &bus, SPI_DMA_CH_AUTO);
        spi_device_interface_config_t cfg = { .clock_speed_hz = 1000000, .mode = 1,
                                               .spics_io_num = cs[i], .queue_size = 1 };
        if (err == ESP_OK) err = spi_bus_add_device(host[i], &cfg, &rtd[i]);
        /* Bias on, continuous conversion, clear faults, 50 Hz filter. */
        if (err == ESP_OK) err = reg_write(rtd[i], 0, (uint8_t)(0xC3 | (RTD_THREE_WIRE ? 0x10 : 0)));
        rtd_ready[i] = err == ESP_OK;
        if (!rtd_ready[i]) ESP_LOGE(TAG, "PT100 #%d interface unavailable: %s", i + 5, esp_err_to_name(err));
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

static void init_pressure(void)
{
    adc_oneshot_unit_init_cfg_t unit = { .unit_id = ADC_UNIT_1 };
    if (adc_oneshot_new_unit(&unit, &adc) != ESP_OK) return;
    adc_oneshot_chan_cfg_t cfg = { .bitwidth = ADC_BITWIDTH_DEFAULT, .atten = ADC_ATTEN_DB_12 };
    if (adc_oneshot_config_channel(adc, ADC_CHANNEL_6, &cfg) != ESP_OK) return;
    adc_cali_line_fitting_config_t cal = { .unit_id = ADC_UNIT_1, .atten = ADC_ATTEN_DB_12,
                                            .bitwidth = ADC_BITWIDTH_DEFAULT };
    pressure_ready = adc_cali_create_scheme_line_fitting(&cal, &pressure_cali) == ESP_OK;
    if (!pressure_ready) ESP_LOGE(TAG, "Pressure ADC calibration unavailable");
}

static bool read_pressure(int *raw, int *sensor_mv, int32_t *pa)
{
    if (!pressure_ready) return false;
    int sum = 0, sample, adc_mv;
    for (int i = 0; i < 20; ++i) {
        if (adc_oneshot_read(adc, ADC_CHANNEL_6, &sample) != ESP_OK) return false;
        sum += sample;
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    *raw = sum / 20;
    if (adc_cali_raw_to_voltage(pressure_cali, *raw, &adc_mv) != ESP_OK) return false;
    *sensor_mv = adc_mv * 2; /* 10 kΩ / 10 kΩ divider */
    if (*sensor_mv < 500 || *sensor_mv > 4500) return false;
    /* The installed sensor's transfer function has not been confirmed. */
#if !PRESSURE_CALIBRATION_CONFIRMED
    return false;
#endif
    /* Match the existing standalone test; confirm sensor type and offset. */
    *pa = (int32_t)lroundf(((*sensor_mv - 500) / 4000.0f) * 1000000.0f - 101325.0f);
    return true;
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
static void put32(uint8_t *p, uint32_t n) { p[0] = n >> 24; p[1] = n >> 16; p[2] = n >> 8; p[3] = n; }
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
    init_rtds(); init_pressure(); can_ready = init_can();
    vTaskDelay(pdMS_TO_TICKS(100));
    uint16_t seq = 0;
    /* Persistent buffers remain valid even if transmission times out. */
    static uint8_t txdata[2][8];
    while (1) {
        float t[2] = {NAN, NAN}; uint8_t fault[2];
        bool tv[2] = {read_rtd(0, &t[0], &fault[0]), read_rtd(1, &t[1], &fault[1])};
        int raw = 0, sensor_mv = 0; int32_t pressure = 0;
        bool pv = read_pressure(&raw, &sensor_mv, &pressure);
        uint8_t temps[8] = {0}, pressure_frame[8] = {0};
        put16(temps, tv[0] ? (uint16_t)(int16_t)lroundf(t[0]*100) : 0x8000);
        put16(temps+2, tv[1] ? (uint16_t)(int16_t)lroundf(t[1]*100) : 0x8000);
        temps[4] = (tv[0] ? 1 : 0) | (tv[1] ? 2 : 0); put16(temps+5, seq);
        put32(pressure_frame, pv ? (uint32_t)pressure : 0x80000000u);
        pressure_frame[4] = pv ? 1 : 0; put16(pressure_frame+5, seq);
        if (!can_stalled) for (int i = 0; i < 8; ++i) { txdata[0][i] = temps[i]; txdata[1][i] = pressure_frame[i]; }
        bool sent1 = send_frame(0x400, txdata[0]), sent2 = send_frame(0x401, txdata[1]);
        ESP_LOGI(TAG, "#%u PT5=%.2f (%s, %02x) PT6=%.2f (%s, %02x) Pressure=%ld Pa (%s, %d mV, raw %d) CAN=%s",
                 seq, t[0], tv[0] ? "ok" : "invalid", fault[0], t[1], tv[1] ? "ok" : "invalid", fault[1],
                 (long)pressure, pv ? "ok" : "invalid", sensor_mv, raw, sent1 && sent2 ? "ok" : "unavailable");
        ++seq;
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}
