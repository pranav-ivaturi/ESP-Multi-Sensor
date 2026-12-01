/* Slave 1: VL53L4CD, one MAX31865/PT100, Hall sensor and CAN. */

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"
/*
 * SPDX-License-Identifier: MIT
 *
 * Minimal ESP-IDF VL53L4CD ranging driver. The initialization register
 * sequence follows ST's VL53L4CD Ultra Lite Driver (STSW-IMG026 / UM2931).
 */




typedef struct {
    i2c_master_dev_handle_t i2c;
    bool ranging;
} vl53l4cd_t;

/** Initialise the sensor and start continuous ranging with a 50 ms budget. */
esp_err_t vl53l4cd_init(vl53l4cd_t *sensor, i2c_master_dev_handle_t i2c);

/** Wait for a valid measurement and return its distance in millimetres. */
esp_err_t vl53l4cd_read_distance_mm(vl53l4cd_t *sensor,
                                    int *distance_mm,
                                    uint32_t timeout_ms);

/*
 * SPDX-License-Identifier: MIT
 *
 * Copyright (c) 2022 Carter Nelson for Adafruit Industries
 *
 * The default configuration values and sensor startup sequence are derived
 * from the MIT-licensed Adafruit CircuitPython VL53L4CD driver, which in turn
 * follows ST's VL53L4CD Ultra Lite Driver (STSW-IMG026 / UM2931).
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to
 * deal in the Software without restriction, including without limitation the
 * rights to use, copy, modify, merge, publish, distribute, sublicense, and/or
 * sell copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
 * FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
 * DEALINGS IN THE SOFTWARE.
 */



#include <string.h>

#define VL53L4CD_MODEL_ID_REG                 0x010F
#define VL53L4CD_EXPECTED_MODEL_ID             0xEB
#define VL53L4CD_EXPECTED_MODULE_TYPE          0xAA
#define VL53L4CD_FIRMWARE_SYSTEM_STATUS_REG    0x00E5
#define VL53L4CD_GPIO_HV_MUX_CTRL_REG          0x0030
#define VL53L4CD_GPIO_TIO_HV_STATUS_REG        0x0031
#define VL53L4CD_SYSTEM_INTERRUPT_CLEAR_REG    0x0086
#define VL53L4CD_SYSTEM_START_REG              0x0087
#define VL53L4CD_RESULT_RANGE_STATUS_REG       0x0089
#define VL53L4CD_RESULT_DISTANCE_REG           0x0096
#define VL53L4CD_OSC_FREQ_REG                  0x0006
#define VL53L4CD_RANGE_CONFIG_A_REG            0x005E
#define VL53L4CD_RANGE_CONFIG_B_REG            0x0061
#define VL53L4CD_INTERMEASUREMENT_REG          0x006C

#define VL53L4CD_CONFIGURATION_REG             0x002D
#define VL53L4CD_CONFIGURATION_SIZE             91
#define VL53L4CD_BOOT_TIMEOUT_MS                500
#define VL53L4CD_VHV_TIMEOUT_MS                 1000
#define VL53L4CD_I2C_TIMEOUT_MS                 100
#define VL53L4CD_TIMING_BUDGET_US               50000U

/* 0x002D through 0x0087. Fast-mode-plus is disabled because Slave 1 runs
 * the LiDAR I2C bus at 400 kHz. */
static const uint8_t default_configuration[VL53L4CD_CONFIGURATION_SIZE] = {
    0x00, 0x00, 0x00, 0x11, 0x02, 0x00, 0x02, 0x08, 0x00, 0x08,
    0x10, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0xFF, 0x00, 0x0F,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x20, 0x0B, 0x00, 0x00, 0x02,
    0x14, 0x21, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0xC8,
    0x00, 0x00, 0x38, 0xFF, 0x01, 0x00, 0x08, 0x00, 0x00, 0x01,
    0xCC, 0x07, 0x01, 0xF1, 0x05, 0x00, 0xA0, 0x00, 0x80, 0x08,
    0x38, 0x00, 0x00, 0x00, 0x00, 0x0F, 0x89, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x07, 0x05, 0x06, 0x06,
    0x00, 0x00, 0x02, 0xC7, 0xFF, 0x9B, 0x00, 0x00, 0x00, 0x01,
    0x00,
};

static esp_err_t vl53l4cd_write(vl53l4cd_t *sensor, uint16_t reg,
                                 const uint8_t *data, size_t length)
{
    if (!sensor || !sensor->i2c || !data || length > VL53L4CD_CONFIGURATION_SIZE)
        return ESP_ERR_INVALID_ARG;

    uint8_t buffer[2 + VL53L4CD_CONFIGURATION_SIZE];
    buffer[0] = (uint8_t)(reg >> 8);
    buffer[1] = (uint8_t)reg;
    memcpy(&buffer[2], data, length);
    return i2c_master_transmit(sensor->i2c, buffer, length + 2,
                               VL53L4CD_I2C_TIMEOUT_MS);
}

static esp_err_t vl53l4cd_read(vl53l4cd_t *sensor, uint16_t reg,
                                uint8_t *data, size_t length)
{
    if (!sensor || !sensor->i2c || !data || !length)
        return ESP_ERR_INVALID_ARG;

    uint8_t address[2] = {(uint8_t)(reg >> 8), (uint8_t)reg};
    return i2c_master_transmit_receive(sensor->i2c, address, sizeof(address),
                                        data, length, VL53L4CD_I2C_TIMEOUT_MS);
}

static esp_err_t vl53l4cd_write_byte(vl53l4cd_t *sensor, uint16_t reg,
                                      uint8_t value)
{
    return vl53l4cd_write(sensor, reg, &value, 1);
}

static esp_err_t vl53l4cd_read_byte(vl53l4cd_t *sensor, uint16_t reg,
                                     uint8_t *value)
{
    return vl53l4cd_read(sensor, reg, value, 1);
}

static esp_err_t vl53l4cd_write_word(vl53l4cd_t *sensor, uint16_t reg,
                                      uint16_t value)
{
    uint8_t data[2] = {(uint8_t)(value >> 8), (uint8_t)value};
    return vl53l4cd_write(sensor, reg, data, sizeof(data));
}

static esp_err_t vl53l4cd_read_word(vl53l4cd_t *sensor, uint16_t reg,
                                     uint16_t *value)
{
    uint8_t data[2];
    esp_err_t err = vl53l4cd_read(sensor, reg, data, sizeof(data));
    if (err == ESP_OK)
        *value = ((uint16_t)data[0] << 8) | data[1];
    return err;
}

static esp_err_t vl53l4cd_clear_interrupt(vl53l4cd_t *sensor)
{
    return vl53l4cd_write_byte(sensor, VL53L4CD_SYSTEM_INTERRUPT_CLEAR_REG, 0x01);
}

static esp_err_t vl53l4cd_wait_for_boot(vl53l4cd_t *sensor)
{
    TickType_t start = xTaskGetTickCount();
    while ((xTaskGetTickCount() - start) < pdMS_TO_TICKS(VL53L4CD_BOOT_TIMEOUT_MS)) {
        uint8_t status;
        esp_err_t err = vl53l4cd_read_byte(sensor,
                                            VL53L4CD_FIRMWARE_SYSTEM_STATUS_REG,
                                            &status);
        if (err != ESP_OK)
            return err;
        if (status == 0x03)
            return ESP_OK;
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    return ESP_ERR_TIMEOUT;
}

static esp_err_t vl53l4cd_wait_for_data_ready(vl53l4cd_t *sensor,
                                               uint32_t timeout_ms)
{
    TickType_t start = xTaskGetTickCount();
    while ((xTaskGetTickCount() - start) < pdMS_TO_TICKS(timeout_ms)) {
        uint8_t mux_control;
        uint8_t gpio_status;

        esp_err_t err = vl53l4cd_read_byte(sensor, VL53L4CD_GPIO_HV_MUX_CTRL_REG,
                                            &mux_control);
        if (err != ESP_OK)
            return err;
        err = vl53l4cd_read_byte(sensor, VL53L4CD_GPIO_TIO_HV_STATUS_REG,
                                 &gpio_status);
        if (err != ESP_OK)
            return err;

        uint8_t active_state = (mux_control & 0x10) ? 0 : 1;
        if ((gpio_status & 0x01) == active_state)
            return ESP_OK;

        vTaskDelay(pdMS_TO_TICKS(2));
    }
    return ESP_ERR_TIMEOUT;
}

static esp_err_t vl53l4cd_set_timing_budget(vl53l4cd_t *sensor,
                                             uint32_t timing_budget_us)
{
    uint16_t osc_frequency;
    esp_err_t err = vl53l4cd_read_word(sensor, VL53L4CD_OSC_FREQ_REG,
                                       &osc_frequency);
    if (err != ESP_OK)
        return err;
    if (osc_frequency == 0 || timing_budget_us <= 2500)
        return ESP_ERR_INVALID_RESPONSE;

    uint64_t macro_period_us =
        ((uint64_t)2304 * (0x40000000ULL / osc_frequency)) >> 6;
    uint64_t timing_budget_scaled = ((uint64_t)timing_budget_us - 2500U) << 12;
    uint64_t denominator_a = (macro_period_us * 16U) >> 6;
    uint64_t denominator_b = (macro_period_us * 12U) >> 6;
    if (denominator_a == 0 || denominator_b == 0)
        return ESP_ERR_INVALID_RESPONSE;

    uint32_t ls_byte =
        (uint32_t)((timing_budget_scaled + (denominator_a / 2U)) / denominator_a) - 1U;
    uint16_t ms_byte = 0;
    while ((ls_byte & 0xFFFFFF00U) != 0) {
        ls_byte >>= 1;
        ms_byte++;
    }
    err = vl53l4cd_write_word(sensor, VL53L4CD_RANGE_CONFIG_A_REG,
                               (uint16_t)((ms_byte << 8) | ls_byte));
    if (err != ESP_OK)
        return err;

    ls_byte =
        (uint32_t)((timing_budget_scaled + (denominator_b / 2U)) / denominator_b) - 1U;
    ms_byte = 0;
    while ((ls_byte & 0xFFFFFF00U) != 0) {
        ls_byte >>= 1;
        ms_byte++;
    }
    return vl53l4cd_write_word(sensor, VL53L4CD_RANGE_CONFIG_B_REG,
                                (uint16_t)((ms_byte << 8) | ls_byte));
}

esp_err_t vl53l4cd_init(vl53l4cd_t *sensor, i2c_master_dev_handle_t i2c)
{
    if (!sensor || !i2c)
        return ESP_ERR_INVALID_ARG;

    memset(sensor, 0, sizeof(*sensor));
    sensor->i2c = i2c;

    uint8_t model[2];
    esp_err_t err = vl53l4cd_read(sensor, VL53L4CD_MODEL_ID_REG, model,
                                   sizeof(model));
    if (err != ESP_OK)
        return err;
    if (model[0] != VL53L4CD_EXPECTED_MODEL_ID ||
        model[1] != VL53L4CD_EXPECTED_MODULE_TYPE)
        return ESP_ERR_NOT_FOUND;

    err = vl53l4cd_wait_for_boot(sensor);
    if (err != ESP_OK)
        return err;

    err = vl53l4cd_write(sensor, VL53L4CD_CONFIGURATION_REG,
                          default_configuration, sizeof(default_configuration));
    if (err != ESP_OK)
        return err;

    /* Run the mandatory VHV sequence before applying the final timing setup. */
    err = vl53l4cd_write_byte(sensor, VL53L4CD_SYSTEM_START_REG, 0x40);
    if (err != ESP_OK)
        return err;
    err = vl53l4cd_wait_for_data_ready(sensor, VL53L4CD_VHV_TIMEOUT_MS);
    if (err != ESP_OK)
        return err;
    err = vl53l4cd_clear_interrupt(sensor);
    if (err != ESP_OK)
        return err;
    err = vl53l4cd_write_byte(sensor, VL53L4CD_SYSTEM_START_REG, 0x00);
    if (err != ESP_OK)
        return err;

    const uint8_t intermeasurement[4] = {0, 0, 0, 0};
    const uint8_t vhv_settings[2] = {0x05, 0x00};
    err = vl53l4cd_write_byte(sensor, 0x0008, 0x09);
    if (err != ESP_OK)
        return err;
    err = vl53l4cd_write_byte(sensor, 0x000B, 0x00);
    if (err != ESP_OK)
        return err;
    err = vl53l4cd_write(sensor, 0x0024, vhv_settings, sizeof(vhv_settings));
    if (err != ESP_OK)
        return err;
    err = vl53l4cd_write(sensor, VL53L4CD_INTERMEASUREMENT_REG,
                          intermeasurement, sizeof(intermeasurement));
    if (err != ESP_OK)
        return err;
    err = vl53l4cd_set_timing_budget(sensor, VL53L4CD_TIMING_BUDGET_US);
    if (err != ESP_OK)
        return err;

    err = vl53l4cd_write_byte(sensor, VL53L4CD_SYSTEM_START_REG, 0x21);
    if (err == ESP_OK)
        sensor->ranging = true;
    return err;
}

esp_err_t vl53l4cd_read_distance_mm(vl53l4cd_t *sensor,
                                    int *distance_mm,
                                    uint32_t timeout_ms)
{
    if (!sensor || !distance_mm || !sensor->ranging)
        return ESP_ERR_INVALID_STATE;

    esp_err_t err = vl53l4cd_wait_for_data_ready(sensor, timeout_ms);
    if (err != ESP_OK)
        return err;

    uint8_t range_status;
    uint16_t raw_distance;
    err = vl53l4cd_read_byte(sensor, VL53L4CD_RESULT_RANGE_STATUS_REG,
                             &range_status);
    if (err == ESP_OK)
        err = vl53l4cd_read_word(sensor, VL53L4CD_RESULT_DISTANCE_REG,
                                 &raw_distance);

    esp_err_t clear_err = vl53l4cd_clear_interrupt(sensor);
    if (err != ESP_OK)
        return err;
    if (clear_err != ESP_OK)
        return clear_err;

    /* Raw status 9 maps to the driver's RANGE_VALID status 0. */
    if ((range_status & 0x1F) != 9)
        return ESP_ERR_INVALID_RESPONSE;

    *distance_mm = (int)raw_distance;
    return ESP_OK;
}


/* ============================================================
 * MAX31865 DRIVER (built into this file - PT100 / PT1000 RTDs)
 *
 * Set MAX31865_MAINS_50HZ to 1 for 50 Hz mains (India, Europe)
 * or 0 for 60 Hz mains. This selects the chip's noise filter.
 * ============================================================ */

#define MAX31865_MAINS_50HZ           1

#define MAX31865_CONFIG_BIAS          0x80
#define MAX31865_CONFIG_MODEAUTO      0x40
#define MAX31865_CONFIG_3WIRE         0x10
#define MAX31865_CONFIG_FAULTSTAT     0x02
#define MAX31865_CONFIG_FILT50HZ      0x01

#define MAX31865_REG_CONFIG_READ      0x00
#define MAX31865_REG_CONFIG_WRITE     0x80
#define MAX31865_REG_RTD_MSB          0x01
#define MAX31865_REG_FAULT_STATUS     0x07

typedef enum {
    MAX31865_2WIRE = 0,
    MAX31865_3WIRE = 1,
    MAX31865_4WIRE = 0      /* 2-wire and 4-wire use the same config bit */
} max31865_numwires_t;

typedef struct {
    spi_device_handle_t spi_dev;
    float rref;             /* 430.0 for PT100, 4300.0 for PT1000 */
    float rnominal;         /* 100.0 for PT100, 1000.0 for PT1000 */
    max31865_numwires_t wires;
    bool io_ok;
    bool rtd_fault_bit;
} max31865_t;

static uint8_t max31865_read_reg8(max31865_t *dev, uint8_t addr)
{
    uint8_t tx_data[2] = { addr & 0x7F, 0xFF };
    uint8_t rx_data[2] = { 0 };

    spi_transaction_t t = {
        .length = 16,
        .tx_buffer = tx_data,
        .rx_buffer = rx_data,
    };
    if (spi_device_polling_transmit(dev->spi_dev, &t) != ESP_OK) dev->io_ok = false;
    return rx_data[1];
}

static void max31865_write_reg8(max31865_t *dev, uint8_t addr, uint8_t data)
{
    uint8_t tx_data[2] = { addr | 0x80, data };

    spi_transaction_t t = {
        .length = 16,
        .tx_buffer = tx_data,
    };
    if (spi_device_polling_transmit(dev->spi_dev, &t) != ESP_OK) dev->io_ok = false;
}

/* Starts continuous conversions. Call after spi_bus_add_device(). */
static void max31865_init(max31865_t *dev)
{
    uint8_t config = MAX31865_CONFIG_BIAS |
                     MAX31865_CONFIG_MODEAUTO |
                     MAX31865_CONFIG_FAULTSTAT;

    if (dev->wires == MAX31865_3WIRE) {
        config |= MAX31865_CONFIG_3WIRE;
    }
#if MAX31865_MAINS_50HZ
    config |= MAX31865_CONFIG_FILT50HZ;
#endif

    max31865_write_reg8(dev, MAX31865_REG_CONFIG_WRITE, config);
}

/* Clears the fault status so new faults can be detected. */
static void max31865_clear_fault(max31865_t *dev)
{
    uint8_t cfg = max31865_read_reg8(dev, MAX31865_REG_CONFIG_READ);
    cfg |= MAX31865_CONFIG_FAULTSTAT;
    max31865_write_reg8(dev, MAX31865_REG_CONFIG_WRITE, cfg);
}

/* Fault status register (0 = no fault). */
static uint8_t max31865_read_fault(max31865_t *dev)
{
    return max31865_read_reg8(dev, MAX31865_REG_FAULT_STATUS);
}

/* Raw 15-bit RTD value. Does NOT clear faults. */
static uint16_t max31865_read_rtd_raw(max31865_t *dev)
{
    uint8_t tx_data[3] = { MAX31865_REG_RTD_MSB & 0x7F, 0xFF, 0xFF };
    uint8_t rx_data[3] = { 0 };

    spi_transaction_t t = {
        .length = 24,
        .tx_buffer = tx_data,
        .rx_buffer = rx_data,
    };
    if (spi_device_polling_transmit(dev->spi_dev, &t) != ESP_OK) dev->io_ok = false;

    uint16_t rtd = ((uint16_t)rx_data[1] << 8) | rx_data[2];
    dev->rtd_fault_bit = (rtd & 1) != 0;
    rtd >>= 1;      /* drop the fault flag (bit 0) */
    return rtd;
}

/* Temperature in degrees C. */
static float max31865_read_temperature(max31865_t *dev)
{
    float raw = (float)max31865_read_rtd_raw(dev);
    if (!dev->io_ok || dev->rtd_fault_bit || raw <= 0 || raw >= 32767) return NAN;
    float Rt = (raw * dev->rref) / 32768.0f;

    /* Callendar-Van Dusen coefficients for PT100 / PT1000 */
    const float A = 3.90830e-3f;
    const float B = -5.77500e-7f;

    float Z1 = -A;
    float Z2 = A * A - 4.0f * B;
    float Z3 = (4.0f * B) / dev->rnominal;
    float Z4 = 2.0f * B;

    float discriminant = Z2 + (Z3 * Rt);
    if (discriminant < 0.0f) return NAN;

    float temp = (sqrtf(discriminant) + Z1) / Z4;
    if (temp >= 0.0f) {
        return temp;
    }

    /* Below 0 C the quadratic is not accurate; use the polynomial fit.
     * The polynomial is written for a 100 ohm element, so normalise first. */
    float r = (Rt / dev->rnominal) * 100.0f;
    float rpoly = r;

    temp = -242.02f;
    temp += 2.2228f * rpoly;
    rpoly *= r;
    temp += 2.5859e-3f * rpoly;
    rpoly *= r;
    temp -= 4.8260e-6f * rpoly;
    rpoly *= r;
    temp -= 2.8183e-8f * rpoly;
    rpoly *= r;
    temp += 1.5243e-10f * rpoly;

    return temp;
}

/* ============================================================
 * CONFIGURATION
 * ============================================================ */

/* ---------- CAN (TWAI) ---------- */
#define CAN_TX_GPIO             GPIO_NUM_5
#define CAN_RX_GPIO             GPIO_NUM_4
#define CAN_BITRATE             500000

#define CAN_ID_LIDAR        0x100
#define CAN_ID_HALL    0x101
#define CAN_ID_TEMPERATURES     0x102

/* ---------- VL53L4CD (I2C) ---------- */
#define I2C_SDA_IO              21
#define I2C_SCL_IO              22
#define I2C_FREQ_HZ             400000

/* ---------- HW-484 Hall sensor ---------- */
#define HALL_ADC_UNIT           ADC_UNIT_1
#define HALL_ADC_CHANNEL        ADC_CHANNEL_6       /* GPIO 34 */
#define HALL_DIGITAL_GPIO       GPIO_NUM_27
#define HALL_BASELINE           1900                /* approx. zero-field ADC value (log only) */

/* ---------- MAX31865 (shared SPI) ---------- */
#define SPI_HOST_ID             SPI2_HOST
#define PIN_NUM_MISO            GPIO_NUM_19
#define PIN_NUM_MOSI            GPIO_NUM_23
#define PIN_NUM_CLK             GPIO_NUM_18
#define PIN_NUM_CS1             GPIO_NUM_15
#define SPI_CLOCK_HZ            1000000

#define RTD_REF_OHMS            430.0f      /* check the resistor on your board */
#define RTD_NOMINAL_OHMS        100.0f      /* PT100 */
#define RTD_WIRING              MAX31865_3WIRE  /* or MAX31865_2WIRE / MAX31865_4WIRE */

/* ---------- Loop ---------- */
#define LOOP_PERIOD_MS          1000

/* ============================================================
 * GLOBALS
 * ============================================================ */

static const char *TAG = "SLAVE1";

static i2c_master_bus_handle_t i2c_bus;
static i2c_master_dev_handle_t lidar_dev;
static vl53l4cd_t lidar;
static bool lidar_ok = false;

static max31865_t rtd1;
static bool rtd1_ok = false;

static adc_oneshot_unit_handle_t adc_handle;
static bool hall_ok = false;

static twai_node_handle_t can_node;
static bool can_ok = false;

/* ============================================================
 * SMALL HELPERS
 * ============================================================ */

static void put_be16(uint8_t *dst, uint16_t value)
{
    dst[0] = (uint8_t)(value >> 8);
    dst[1] = (uint8_t)(value & 0xFF);
}

/* Temperature in C -> int16 in hundredths of a degree, clamped. */
static int16_t temp_x100(float celsius)
{
    float scaled = roundf(celsius * 100.0f);
    if (scaled > 32767.0f)  return 32767;
    if (scaled < -32768.0f) return -32768;
    return (int16_t)scaled;
}

/* ============================================================
 * VL53L4CD over I2C
 * ============================================================ */

static bool init_lidar(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0, .sda_io_num = I2C_SDA_IO,
        .scl_io_num = I2C_SCL_IO, .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7, .flags.enable_internal_pullup = true,
    };
    esp_err_t err = i2c_new_master_bus(&bus_cfg, &i2c_bus);
    if (err != ESP_OK) { ESP_LOGE(TAG, "LiDAR bus: %s", esp_err_to_name(err)); return false; }
    i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = 0x29,
        .scl_speed_hz = I2C_FREQ_HZ,
    };
    err = i2c_master_bus_add_device(i2c_bus, &cfg, &lidar_dev);
    if (err == ESP_OK) err = vl53l4cd_init(&lidar, lidar_dev);
    if (err != ESP_OK) { ESP_LOGE(TAG, "LiDAR unavailable: %s", esp_err_to_name(err)); return false; }
    return true;
}

/* ============================================================
 * PT100 (MAX31865 on SPI)
 * ============================================================ */

static bool init_rtd(max31865_t *dev, int cs_pin)
{
    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = SPI_CLOCK_HZ,
        .mode = 1,                          /* MAX31865 uses SPI mode 1 or 3 */
        .spics_io_num = cs_pin,
        .queue_size = 1,
    };
    esp_err_t err = spi_bus_add_device(SPI_HOST_ID, &devcfg, &dev->spi_dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "MAX31865 on CS%d disconnected: %s", cs_pin, esp_err_to_name(err));
        return false;
    }

    dev->rref = RTD_REF_OHMS;
    dev->rnominal = RTD_NOMINAL_OHMS;
    dev->wires = RTD_WIRING;
    dev->io_ok = true;
    max31865_init(dev);
    return dev->io_ok;
}

static void init_rtds(void)
{
    spi_bus_config_t buscfg = {
        .miso_io_num = PIN_NUM_MISO,
        .mosi_io_num = PIN_NUM_MOSI,
        .sclk_io_num = PIN_NUM_CLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
    };
    esp_err_t err = spi_bus_initialize(SPI_HOST_ID, &buscfg, SPI_DMA_CH_AUTO);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "MAX31865 SPI bus disconnected: %s", esp_err_to_name(err));
        return;
    }
    rtd1_ok = init_rtd(&rtd1, PIN_NUM_CS1);
    ESP_LOGI(TAG, "MAX31865 interface: %s", rtd1_ok ? "configured" : "unavailable");
}

/* Reads one RTD and its fault register. A non-zero fault is reported once
 * and then cleared so the chip can recover when the wiring is fixed. */
static float read_rtd(max31865_t *dev, uint8_t *fault)
{
    dev->io_ok = true;
    float temperature = max31865_read_temperature(dev);

    *fault = max31865_read_fault(dev);
    if (!dev->io_ok) { *fault = 0xff; return NAN; }
    if (*fault) {
        max31865_clear_fault(dev);
    }
    return temperature;
}

/* ============================================================
 * HALL SENSOR (HW-484)
 * ============================================================ */

static bool init_hall(void)
{
    adc_oneshot_unit_init_cfg_t unit_cfg = { .unit_id = HALL_ADC_UNIT };
    esp_err_t err = adc_oneshot_new_unit(&unit_cfg, &adc_handle);
    if (err != ESP_OK) { ESP_LOGE(TAG, "Hall ADC disconnected: %s", esp_err_to_name(err)); return false; }

    adc_oneshot_chan_cfg_t chan_cfg = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .atten = ADC_ATTEN_DB_12,
    };
    err = adc_oneshot_config_channel(adc_handle, HALL_ADC_CHANNEL, &chan_cfg);
    if (err != ESP_OK) { ESP_LOGE(TAG, "Hall A0 setup failed: %s", esp_err_to_name(err)); return false; }

    gpio_config_t digital_cfg = {
        .pin_bit_mask = (1ULL << HALL_DIGITAL_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    err = gpio_config(&digital_cfg);
    if (err != ESP_OK) { ESP_LOGE(TAG, "Hall D0 setup failed: %s", esp_err_to_name(err)); return false; }

    hall_ok = true;
    ESP_LOGI(TAG, "Hall inputs configured (A0 GPIO34, D0 GPIO27)");
    return true;
}

/* ============================================================
 * CAN (TWAI)
 * ============================================================ */

static bool init_can(void)
{
    twai_onchip_node_config_t node_cfg = {
        .io_cfg.tx = CAN_TX_GPIO,
        .io_cfg.rx = CAN_RX_GPIO,
        .bit_timing.bitrate = CAN_BITRATE,
        .tx_queue_depth = 6,
    };

    esp_err_t err = twai_new_node_onchip(&node_cfg, &can_node);
    if (err == ESP_OK) {
        err = twai_node_enable(can_node);
    }

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "CAN init failed: %s", esp_err_to_name(err));
        return false;
    }

    ESP_LOGI(TAG, "CAN started at %d kbit/s", CAN_BITRATE / 1000);
    return true;
}

/* 'data' must stay valid until the frame is sent, so callers pass static buffers. */
static bool can_stalled;
static esp_err_t can_send(uint32_t id, const uint8_t *data)
{
    static uint8_t buffer[8];
    static twai_frame_t frame;
    if (can_stalled) return ESP_ERR_INVALID_STATE;
    for (int i = 0; i < 8; ++i) buffer[i] = data[i];
    frame = (twai_frame_t){
        .header.id = id,
        .buffer = buffer,
        .buffer_len = 8,
    };
    esp_err_t err = twai_node_transmit(can_node, &frame, 100);
    if (err == ESP_OK) {
        err = twai_node_transmit_wait_all_done(can_node, 100);
        if (err != ESP_OK) can_stalled = true;
    }
    return err;
}

/* ============================================================
 * MAIN
 * ============================================================ */

void app_main(void)
{
    printf("\n============================================================\n");
    printf("                      ESP32 SLAVE 1\n");
    printf("============================================================\n\n");

    lidar_ok = init_lidar();
    init_rtds();
    (void)init_hall();
    can_ok = init_can();

    /* Let the MAX31865 finish its first conversions */
    vTaskDelay(pdMS_TO_TICKS(100));

    uint16_t seq = 0;

    /* Static so they stay valid while queued for transmission */
    static uint8_t frame1[8];
    static uint8_t frame2[8];
    static uint8_t frame3[8];

    TickType_t last_sample = xTaskGetTickCount();
    while (1) {
        seq++;

        int distance_mm = -1;
        esp_err_t lidar_err = lidar_ok
            ? vl53l4cd_read_distance_mm(&lidar, &distance_mm, 60)
            : ESP_ERR_INVALID_STATE;
        bool lidar_valid = lidar_err == ESP_OK;

        /* ----- 2. Hall sensor ----- */
        int hall_raw = 0;
        bool hall_valid = hall_ok &&
            (adc_oneshot_read(adc_handle, HALL_ADC_CHANNEL, &hall_raw) == ESP_OK);
        if (!hall_valid) {
            hall_raw = 0;
        }
        uint8_t hall_d0 = (hall_ok && gpio_get_level(HALL_DIGITAL_GPIO) == 1) ? 1U : 0U;

        uint8_t fault1 = 0;
        float t1 = NAN;
        if (rtd1_ok) t1 = read_rtd(&rtd1, &fault1);
        bool pt100_ok = rtd1_ok && fault1 == 0 && isfinite(t1) && t1 >= -200.0f && t1 <= 327.67f;

        /* New Slave 1 payloads; receivers require a corresponding update. */
        for (int i = 0; i < 8; ++i) frame1[i] = frame2[i] = frame3[i] = 0;
        put_be16(&frame1[0], lidar_valid ? (uint16_t)distance_mm : 0xffff);
        put_be16(&frame1[6], seq);
        put_be16(&frame2[6], (uint16_t)hall_raw);
        put_be16(&frame3[0], (uint16_t)(pt100_ok ? temp_x100(t1) : 0));
        frame3[4] = hall_d0;
        frame3[5] = fault1;
        frame3[7] = (lidar_valid ? 0x01 : 0) | (hall_valid ? 0x02 : 0) |
                    (pt100_ok ? 0x04 : 0);

        /* ----- Transmit ----- */
        bool can_sent = false;
        if (can_ok) {
            can_sent = (can_send(CAN_ID_LIDAR, frame1) == ESP_OK) &&
                       (can_send(CAN_ID_HALL, frame2) == ESP_OK) &&
                       (can_send(CAN_ID_TEMPERATURES, frame3) == ESP_OK);
        }

        if (lidar_valid)
            ESP_LOGI(TAG, "#%u | LiDAR: %d mm", (unsigned)seq, distance_mm);
        else
            ESP_LOGI(TAG, "#%u | LiDAR: unavailable (%s)", (unsigned)seq,
                     lidar_ok ? esp_err_to_name(lidar_err) : "initialization failed; see startup log");

        ESP_LOGI(TAG, "PT100: %.2f C (%s, fault 0x%02X) | Hall: %d D0: %u (ADC %s) | CAN: %s",
                 pt100_ok ? t1 : NAN, pt100_ok ? "ok" : "unavailable", fault1,
                 hall_raw, (unsigned)hall_d0, hall_valid ? "read" : "unavailable",
                 can_sent ? "sent" : "unavailable");

        vTaskDelayUntil(&last_sample, pdMS_TO_TICKS(LOOP_PERIOD_MS));
    }
}
