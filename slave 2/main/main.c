/* Slave 2: two VL53L4CD, two MAX31865/PT100, ICM-42688-P, relay and CAN. */

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

#include "esp_log.h"
#include "esp_err.h"

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/spi_master.h"

#include "esp_twai.h"
#include "esp_twai_onchip.h"

/*
 * SPDX-License-Identifier: MIT
 *
 * Minimal ESP-IDF VL53L4CD ranging driver. The initialization register
 * sequence follows ST's VL53L4CD Ultra Lite Driver (STSW-IMG026 / UM2931).
 */



#include <stdbool.h>
#include <math.h>
#include <stdint.h>

#include "driver/i2c_master.h"
#include "driver/spi_master.h"
#include "esp_err.h"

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



#include <stdint.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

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

/* 0x002D through 0x0087. Fast-mode-plus is disabled because Slave 2 runs
 * the shared LiDAR/IMU bus at 400 kHz. */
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

    if ((range_status & 0x1F) != 9)
        return ESP_ERR_INVALID_RESPONSE;

    *distance_mm = (int)raw_distance;
    return ESP_OK;
}



/* ============================================================
 * TAG
 * ============================================================ */

static const char *TAG = "SLAVE_2";


/* ============================================================
 * I2C CONFIGURATION
 * ============================================================ */

#define I2C_PORT                I2C_NUM_0

#define I2C_SDA_GPIO            GPIO_NUM_21
#define I2C_SCL_GPIO            GPIO_NUM_22

#define I2C_FREQUENCY           400000
#define I2C_TIMEOUT_MS          100

#define LIDAR_DEFAULT_ADDRESS 0x29
#define LIDAR_FIRST_ADDRESS 0x30
#define LIDAR_XSHUT_1 GPIO_NUM_32
#define LIDAR_XSHUT_2 GPIO_NUM_33
#define IMU_ADDRESS 0x68
#define SPI_BUS SPI2_HOST
#define RTD_REF_OHMS 430.0f
#define RTD_NOMINAL_OHMS 100.0f
#define RTD_THREE_WIRE 1

/* ============================================================
 * CAN / TWAI CONFIGURATION
 * ============================================================ */

#define CAN_TX_GPIO             GPIO_NUM_5
#define CAN_RX_GPIO             GPIO_NUM_4

#define CAN_BITRATE             500000

#define CAN_ID_TEMPERATURES     0x200
#define CAN_ID_LIDAR            0x201
#define CAN_ID_RELAY_STATUS     0x202
#define CAN_ID_RELAY_COMMAND    0x610

/*
 * GPIO25 drives an external, active-high relay/contactor driver only. It must
 * never be connected directly to a coil. GPIO26 is an isolated auxiliary
 * contact feedback input; the relay is fail-safe OFF if it does not confirm.
 */
#define RELAY_DRIVER_GPIO        GPIO_NUM_25
#define RELAY_FEEDBACK_GPIO      GPIO_NUM_26
#define RELAY_ACTIVE_LEVEL       1
#define RELAY_COMMAND_TIMEOUT_MS 750
#define RELAY_FEEDBACK_SETTLE_MS 500
#define RELAY_STATUS_PERIOD_MS   100
#define RELAY_COMMAND_MAGIC      0xA5
#define RELAY_COMMAND_TRAILER    0x5A

#define CAN_TX_QUEUE_DEPTH      5

#define CAN_TX_TIMEOUT_MS       100


/* ============================================================
 * HANDLES
 * ============================================================ */

static i2c_master_bus_handle_t i2c_bus = NULL;
static i2c_master_dev_handle_t lidar_dev[2];
static i2c_master_dev_handle_t imu_dev;
static spi_device_handle_t rtd[2];
static bool rtd_ready[2];
static bool imu_ready;
static SemaphoreHandle_t can_tx_mutex;
static bool can_tx_stalled;

static twai_node_handle_t can_node = NULL;
static bool can_ready = false;

static vl53l4cd_t lidar[2];
static bool lidar_ready[2];

typedef struct {
    uint8_t data[8];
} relay_command_t;

static QueueHandle_t relay_command_queue = NULL;
static bool relay_ready = false;
static bool relay_task_ready = false;
static volatile bool relay_requested = false;
static volatile bool relay_output_on = false;
static volatile uint8_t relay_faults = 0;
static volatile uint16_t relay_sequence = 0;
static volatile TickType_t relay_last_command = 0;
static TickType_t relay_energized_at = 0;

#define RELAY_FAULT_TIMEOUT  0x01
#define RELAY_FAULT_FEEDBACK 0x02
#define RELAY_FAULT_COMMAND  0x04


/* ============================================================
 * I2C INITIALIZATION
 * ============================================================ */

static bool i2c_init(void)
{
    i2c_master_bus_config_t cfg = { .i2c_port = I2C_PORT, .sda_io_num = I2C_SDA_GPIO,
        .scl_io_num = I2C_SCL_GPIO, .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7, .flags.enable_internal_pullup = true };
    esp_err_t err = i2c_new_master_bus(&cfg, &i2c_bus);
    if (err != ESP_OK) ESP_LOGE(TAG, "I2C unavailable: %s", esp_err_to_name(err));
    return err == ESP_OK;
}

static esp_err_t add_i2c(uint8_t address, i2c_master_dev_handle_t *handle)
{
    i2c_device_config_t cfg = { .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = address, .scl_speed_hz = I2C_FREQUENCY };
    return i2c_master_bus_add_device(i2c_bus, &cfg, handle);
}

static void init_lidars(void)
{
    gpio_config_t cfg = { .pin_bit_mask = (1ULL << LIDAR_XSHUT_1) | (1ULL << LIDAR_XSHUT_2),
        .mode = GPIO_MODE_OUTPUT, .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE, .intr_type = GPIO_INTR_DISABLE };
    /* Preload low before switching to output to avoid briefly enabling both sensors. */
    gpio_set_level(LIDAR_XSHUT_1, 0); gpio_set_level(LIDAR_XSHUT_2, 0);
    if (gpio_config(&cfg) != ESP_OK) { ESP_LOGE(TAG, "LiDAR XSHUT setup failed"); return; }
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(LIDAR_XSHUT_1, 1);
    vTaskDelay(pdMS_TO_TICKS(20));
    esp_err_t err = add_i2c(LIDAR_DEFAULT_ADDRESS, &lidar_dev[0]);
    if (err == ESP_OK) err = vl53l4cd_init(&lidar[0], lidar_dev[0]);
    if (err == ESP_OK) err = vl53l4cd_write_byte(&lidar[0], 0x0001, LIDAR_FIRST_ADDRESS);
    if (lidar_dev[0]) {
        esp_err_t remove_err = i2c_master_bus_rm_device(lidar_dev[0]);
        lidar_dev[0] = NULL;
        if (remove_err != ESP_OK) { gpio_set_level(LIDAR_XSHUT_1, 0); ESP_LOGE(TAG, "LiDAR handle removal failed"); return; }
    }
    if (err == ESP_OK) {
        err = add_i2c(LIDAR_FIRST_ADDRESS, &lidar_dev[0]);
        if (err == ESP_OK) {
            lidar[0].i2c = lidar_dev[0];
            err = i2c_master_probe(i2c_bus, LIDAR_FIRST_ADDRESS, I2C_TIMEOUT_MS);
        }
    }
    if (err == ESP_OK) lidar_ready[0] = true;
    else { gpio_set_level(LIDAR_XSHUT_1, 0); ESP_LOGE(TAG, "LiDAR 1 unavailable: %s", esp_err_to_name(err)); }
    gpio_set_level(LIDAR_XSHUT_2, 1);
    vTaskDelay(pdMS_TO_TICKS(20));
    err = add_i2c(LIDAR_DEFAULT_ADDRESS, &lidar_dev[1]);
    if (err == ESP_OK) err = vl53l4cd_init(&lidar[1], lidar_dev[1]);
    lidar_ready[1] = err == ESP_OK;
    if (err != ESP_OK) ESP_LOGE(TAG, "LiDAR 2 unavailable: %s", esp_err_to_name(err));
}

static void init_imu(void)
{
    esp_err_t err = add_i2c(IMU_ADDRESS, &imu_dev);
    uint8_t reg = 0x75, id = 0;
    if (err == ESP_OK) err = i2c_master_transmit_receive(imu_dev, &reg, 1, &id, 1, I2C_TIMEOUT_MS);
    if (err == ESP_OK && id != 0x47) err = ESP_ERR_INVALID_RESPONSE;
    uint8_t power[] = {0x4e, 0x0f};
    if (err == ESP_OK) err = i2c_master_transmit(imu_dev, power, sizeof(power), I2C_TIMEOUT_MS);
    imu_ready = err == ESP_OK;
    if (!imu_ready) ESP_LOGE(TAG, "IMU unavailable: %s (WHO_AM_I=0x%02x)", esp_err_to_name(err), id);
    else vTaskDelay(pdMS_TO_TICKS(50));
}

static bool read_imu(int16_t values[6])
{
    if (!imu_ready) return false;
    uint8_t reg = 0x1f, data[12];
    if (i2c_master_transmit_receive(imu_dev, &reg, 1, data, sizeof(data), I2C_TIMEOUT_MS) != ESP_OK) return false;
    for (int i = 0; i < 6; ++i) values[i] = (int16_t)(((uint16_t)data[2*i] << 8) | data[2*i+1]);
    return true;
}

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
        if (!rtd_ready[i]) ESP_LOGE(TAG, "PT100 #%d interface unavailable: %s", i + 1, esp_err_to_name(err));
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


/* Serialized CAN transmission: persistent buffer and frame survive timeout. */
static esp_err_t send_frame(uint32_t id, const uint8_t payload[8])
{
    static uint8_t buffer[8];
    static twai_frame_t frame;
    if (!can_ready || !can_tx_mutex) return ESP_ERR_INVALID_STATE;
    if (xSemaphoreTake(can_tx_mutex, pdMS_TO_TICKS(25)) != pdTRUE) return ESP_ERR_TIMEOUT;
    esp_err_t err = ESP_ERR_INVALID_STATE;
    if (!can_tx_stalled) {
        for (int i = 0; i < 8; ++i) buffer[i] = payload[i];
        frame = (twai_frame_t){ .header.id = id, .header.ide = false, .buffer = buffer, .buffer_len = 8 };
        err = twai_node_transmit(can_node, &frame, CAN_TX_TIMEOUT_MS);
        if (err == ESP_OK) {
            err = twai_node_transmit_wait_all_done(can_node, CAN_TX_TIMEOUT_MS);
            if (err != ESP_OK) can_tx_stalled = true;
        }
    }
    xSemaphoreGive(can_tx_mutex);
    return err;
}

/* Relay command payload: A5, requested-state, sequence-be16, 'M', '2', XOR, 5A. */
static uint8_t relay_command_checksum(const uint8_t data[8])
{
    uint8_t checksum = 0;
    for (int i = 0; i < 6; ++i)
        checksum ^= data[i];
    return checksum;
}

static void relay_set_output(bool on)
{
    gpio_set_level(RELAY_DRIVER_GPIO,
                   on ? RELAY_ACTIVE_LEVEL : !RELAY_ACTIVE_LEVEL);
    relay_output_on = on;
    if (on)
        relay_energized_at = xTaskGetTickCount();
}

static bool relay_feedback_closed(void)
{
    return gpio_get_level(RELAY_FEEDBACK_GPIO) == RELAY_ACTIVE_LEVEL;
}

static bool relay_init(void)
{
    relay_ready = false;
    const gpio_config_t driver_cfg = {
        .pin_bit_mask = 1ULL << RELAY_DRIVER_GPIO,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    const gpio_config_t feedback_cfg = {
        .pin_bit_mask = 1ULL << RELAY_FEEDBACK_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    if (gpio_config(&driver_cfg) != ESP_OK) return false;
    relay_set_output(false); /* Safe state even if later setup fails. */
    if (gpio_config(&feedback_cfg) != ESP_OK) return false;
    relay_command_queue = xQueueCreate(8, sizeof(relay_command_t));
    if (relay_command_queue == NULL) return false;
    relay_ready = true;
    return true;
}

static bool relay_can_rx_callback(twai_node_handle_t handle,
                                  const twai_rx_done_event_data_t *edata,
                                  void *ctx)
{
    (void)edata;
    (void)ctx;
    relay_command_t command = {0};
    twai_frame_t frame = {.buffer = command.data, .buffer_len = sizeof(command.data)};
    if (twai_node_receive_from_isr(handle, &frame) != ESP_OK)
        return false;
    if (frame.header.ide || frame.header.id != CAN_ID_RELAY_COMMAND || frame.header.dlc != 8)
        return false;
    if (!relay_ready || !relay_task_ready || relay_command_queue == NULL)
        return false;
    BaseType_t woken = pdFALSE;
    (void)xQueueSendFromISR(relay_command_queue, &command, &woken);
    return woken == pdTRUE;
}

static void relay_accept_command(const relay_command_t *command)
{
    const uint8_t *data = command->data;
    uint16_t sequence = ((uint16_t)data[2] << 8) | data[3];
    uint16_t delta = (uint16_t)(sequence - relay_sequence);
    bool valid = data[0] == RELAY_COMMAND_MAGIC && data[1] <= 1 &&
                 data[4] == 'M' && data[5] == '2' &&
                 data[6] == relay_command_checksum(data) &&
                 data[7] == RELAY_COMMAND_TRAILER &&
                 (relay_last_command == 0 || delta == 0 || delta < 0x8000);
    if (!valid) {
        relay_faults |= RELAY_FAULT_COMMAND;
        relay_set_output(false);
        return;
    }

    relay_requested = data[1] == 1;
    relay_sequence = sequence;
    relay_last_command = xTaskGetTickCount();
    if (!relay_requested) {
        relay_faults = 0; /* An explicit OFF is the only software fault reset. */
        relay_set_output(false);
    } else {
        relay_faults &= (uint8_t)~RELAY_FAULT_TIMEOUT;
    }
}

static esp_err_t can_send_relay_status(void)
{
    if (!can_ready || !relay_ready)
        return ESP_ERR_INVALID_STATE;
    uint8_t data[8] = {0};
    bool feedback = relay_feedback_closed();
    TickType_t now = xTaskGetTickCount();
    uint32_t age_ms = relay_last_command == 0 ? UINT16_MAX :
        (uint32_t)pdTICKS_TO_MS(now - relay_last_command);
    if (age_ms > UINT16_MAX) age_ms = UINT16_MAX;

    data[0] = (relay_requested ? 0x01 : 0) |
              (relay_output_on ? 0x02 : 0) |
              (feedback ? 0x04 : 0) |
              0x08 |
              ((age_ms <= RELAY_COMMAND_TIMEOUT_MS) ? 0x10 : 0) |
              (relay_faults ? 0x20 : 0);
    data[1] = relay_faults;
    data[2] = (uint8_t)(relay_sequence >> 8);
    data[3] = (uint8_t)relay_sequence;
    data[4] = (uint8_t)(age_ms >> 8);
    data[5] = (uint8_t)age_ms;

    return send_frame(CAN_ID_RELAY_STATUS, data);
}

static void relay_control_task(void *arg)
{
    (void)arg;
    TickType_t last_status = 0;
    while (1) {
        relay_command_t command;
        while (xQueueReceive(relay_command_queue, &command, 0) == pdTRUE)
            relay_accept_command(&command);

        TickType_t now = xTaskGetTickCount();
        bool fresh = relay_last_command != 0 &&
            (now - relay_last_command) <= pdMS_TO_TICKS(RELAY_COMMAND_TIMEOUT_MS);
        if (!fresh) {
            relay_faults |= RELAY_FAULT_TIMEOUT;
            relay_requested = false;
            relay_set_output(false);
        } else if (relay_requested && relay_faults == 0 && !relay_output_on) {
            relay_set_output(true);
        }

        if (relay_output_on &&
            (now - relay_energized_at) >= pdMS_TO_TICKS(RELAY_FEEDBACK_SETTLE_MS) &&
            !relay_feedback_closed()) {
            relay_faults |= RELAY_FAULT_FEEDBACK;
            relay_set_output(false);
        }

        if ((now - last_status) >= pdMS_TO_TICKS(RELAY_STATUS_PERIOD_MS)) {
            (void)can_send_relay_status();
            last_status = now;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}


/* ============================================================
 * CAN INITIALIZATION
 * ============================================================ */

static bool can_init(void)
{
    can_ready = false;
    can_tx_mutex = xSemaphoreCreateMutex();
    if (!can_tx_mutex) return false;
    twai_onchip_node_config_t config = {
        .io_cfg.tx = CAN_TX_GPIO,
        .io_cfg.rx = CAN_RX_GPIO,

        .bit_timing.bitrate = CAN_BITRATE,

        .tx_queue_depth = CAN_TX_QUEUE_DEPTH,
    };


    esp_err_t err = twai_new_node_onchip(&config, &can_node);
    if (err != ESP_OK) { ESP_LOGE(TAG, "CAN DISCONNECTED: %s", esp_err_to_name(err)); return false; }

    twai_event_callbacks_t callbacks = {
        .on_rx_done = relay_can_rx_callback,
    };
    err = twai_node_register_event_callbacks(can_node, &callbacks, NULL);
    if (err != ESP_OK) { ESP_LOGE(TAG, "CAN callback unavailable: %s", esp_err_to_name(err)); return false; }


    err = twai_node_enable(can_node);
    if (err != ESP_OK) { ESP_LOGE(TAG, "CAN enable failed: %s", esp_err_to_name(err)); return false; }


    ESP_LOGI(
        TAG,
        "CAN initialized"
    );
    ESP_LOGI(
        TAG,
        "CAN TX GPIO : %d",
        (int)CAN_TX_GPIO
    );

    ESP_LOGI(
        TAG,
        "CAN RX GPIO : %d",
        (int)CAN_RX_GPIO
    );

    ESP_LOGI(
        TAG,
        "CAN bitrate : %d bit/s",
        CAN_BITRATE
    );

    ESP_LOGI(
        TAG,
        "CAN ID      : 0x%03X",
        CAN_ID_TEMPERATURES
    );

    ESP_LOGI(
        TAG,
        "CAN encoding: BIG-ENDIAN"
    );
    can_ready = true;
    return true;
}


/* ============================================================
 * BIG-ENDIAN HELPER
 * ============================================================ */

static void write_be16(
    uint8_t *data,
    uint16_t value
)
{
    data[0] =
        (uint8_t)(value >> 8);

    data[1] =
        (uint8_t)(value & 0xFF);
}


void app_main(void)
{
    if (!relay_init()) ESP_LOGE(TAG, "Relay unavailable; output remains off");
    if (i2c_init()) { init_lidars(); init_imu(); }
    init_rtds();
    if (!can_init()) ESP_LOGE(TAG, "CAN unavailable; local readings continue");
    if (relay_ready && can_ready) {
        if (xTaskCreate(relay_control_task, "relay_control", 3072, NULL, 9, NULL) == pdPASS)
            relay_task_ready = true;
        else { relay_set_output(false); ESP_LOGE(TAG, "Relay task unavailable"); }
    }
    vTaskDelay(pdMS_TO_TICKS(100));
    uint16_t seq = 0;
    while (1) {
        float temp[2] = {NAN, NAN}; uint8_t fault[2];
        bool tv[2] = { read_rtd(0, &temp[0], &fault[0]), read_rtd(1, &temp[1], &fault[1]) };
        int distance[2] = {-1, -1}; bool lv[2] = {false, false};
        for (int i = 0; i < 2; ++i)
            lv[i] = lidar_ready[i] && vl53l4cd_read_distance_mm(&lidar[i], &distance[i], 60) == ESP_OK;
        int16_t motion[6] = {0}; bool iv = read_imu(motion);
        uint8_t tf[8] = {0}, lf[8] = {0}, af[8] = {0}, gf[8] = {0};
        for (int i = 0; i < 2; ++i)
            write_be16(&tf[2*i], tv[i] ? (uint16_t)(int16_t)lroundf(temp[i] * 100) : 0x8000);
        tf[4] = fault[0]; tf[5] = fault[1]; tf[6] = (tv[0] ? 1 : 0) | (tv[1] ? 2 : 0); tf[7] = (uint8_t)seq;
        write_be16(lf, lv[0] ? (uint16_t)distance[0] : 0xffff);
        write_be16(lf+2, lv[1] ? (uint16_t)distance[1] : 0xffff);
        lf[4] = (lv[0] ? 1 : 0) | (lv[1] ? 2 : 0); write_be16(lf+6, seq);
        for (int i = 0; i < 3; ++i) { write_be16(af+2*i, (uint16_t)motion[i]); write_be16(gf+2*i, (uint16_t)motion[i+3]); }
        af[6] = gf[6] = iv ? 1 : 0; af[7] = gf[7] = (uint8_t)seq;
        esp_err_t e0 = send_frame(0x200, tf), e1 = send_frame(0x201, lf);
        esp_err_t e2 = send_frame(0x203, af), e3 = send_frame(0x204, gf);
        ESP_LOGI(TAG, "#%u | PT1=%.2f %s PT2=%.2f %s | LiDAR=%d/%d mm | IMU=%s | CAN=%s",
                 seq, temp[0], tv[0] ? "ok" : "invalid", temp[1], tv[1] ? "ok" : "invalid",
                 lv[0] ? distance[0] : -1, lv[1] ? distance[1] : -1, iv ? "ok" : "invalid",
                 e0 == ESP_OK && e1 == ESP_OK && e2 == ESP_OK && e3 == ESP_OK ? "sent" : "unavailable");
        ++seq;
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
