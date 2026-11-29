/*
 * ============================================================
 *  ESP32 "SLAVE 1" - TEMPORARY IMU + HALL + MAX31865 TEST FIRMWARE
 * ============================================================
 *
 *  Board : ESP32-WROOM-32 DevKit
 *  SDK   : ESP-IDF v5.5+ / v6.x
 *
 *  SENSORS
 *    1. ICM-42688 IMU (accel + gyro)   - I2C, address 0x68
 *    2. HW-484 Hall sensor module      - ADC1_CH6 (A0) + digital (D0)
 *    3. One MAX31865 board             - SPI2 bus, CS = GPIO 15
 *
 *  OUTPUT
 *    - Serial telemetry every 50 ms (20 Hz)
 *    - CAN is intentionally disabled for this temporary hardware test
 *
 * ------------------------------------------------------------
 *  FIRST-TIME PROJECT SETUP
 * ------------------------------------------------------------
 *  This is a SINGLE-FILE project: main.c is the only source file.
 *  The MAX31865 driver is built into it (see the "MAX31865 DRIVER"
 *  section). Do NOT add the esp-idf-lib max31865 component here.
 *
 *  main/CMakeLists.txt must contain:
 *
 *      idf_component_register(SRCS "main.c"
 *                             INCLUDE_DIRS "."
 *                             PRIV_REQUIRES esp_driver_i2c esp_driver_spi
 *                                           esp_driver_gpio
 *                                           esp_adc)
 *
 *  Then:  idf.py set-target esp32
 *         idf.py build
 *         idf.py -p <PORT> flash monitor
 *
 * ------------------------------------------------------------
 *  WIRING
 * ------------------------------------------------------------
 *  SENSOR POWER (external supply; not ESP32 3V3)
 *    Power the IMU, Hall module, and MAX31865 boards from the external
 *    regulated sensor supply shown in the system diagram.  Join its ground
 *    to ESP32 GND.  This firmware never drives a GPIO as a sensor supply.
 *
 *  IMU (ICM-42688, I2C)
 *    VCC -> external 3.3 V sensor supply, GND -> common GND
 *    SDA -> GPIO 21    SCL -> GPIO 22
 *    AD0 -> GND  (address 0x68; tie to 3V3 for 0x69 and change ICM_ADDR)
 *
 *  Hall sensor (HW-484)
 *    +  -> external sensor supply, G -> common GND
 *    A0 -> GPIO 34     D0 -> GPIO 27
 *
 *  MAX31865 board
 *    VIN -> external 3.3 V sensor supply, GND -> common GND
 *    CLK -> GPIO 18    SDI (MOSI) -> GPIO 23    SDO (MISO) -> GPIO 19
 *    CS of board 1 -> GPIO 15
 *    No PT100 is required for this test. The firmware checks that SPI setup
 *    and MAX31865 register access work, but never reports a temperature.
 *
 *  IMU raw scale (power-on defaults): accel 2048 LSB/g (+-16 g),
 *  gyro 16.4 LSB/(deg/s) (+-2000 dps).
 * ============================================================
 */
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_err.h"
#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_adc/adc_oneshot.h"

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
} max31865_t;

static esp_err_t max31865_read_reg8(max31865_t *dev, uint8_t addr, uint8_t *value)
{
    uint8_t tx_data[2] = { addr & 0x7F, 0xFF };
    uint8_t rx_data[2] = { 0 };

    spi_transaction_t t = {
        .length = 16,
        .tx_buffer = tx_data,
        .rx_buffer = rx_data,
    };
    esp_err_t err = spi_device_polling_transmit(dev->spi_dev, &t);
    if (err == ESP_OK) {
        *value = rx_data[1];
    }
    return err;
}

static esp_err_t max31865_write_reg8(max31865_t *dev, uint8_t addr, uint8_t data)
{
    uint8_t tx_data[2] = { addr | 0x80, data };

    spi_transaction_t t = {
        .length = 16,
        .tx_buffer = tx_data,
    };
    return spi_device_polling_transmit(dev->spi_dev, &t);
}

/* Starts continuous conversions. Call after spi_bus_add_device(). */
static esp_err_t max31865_init(max31865_t *dev)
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

    return max31865_write_reg8(dev, MAX31865_REG_CONFIG_WRITE, config);
}

/* Clears the fault status so new faults can be detected. */
static void max31865_clear_fault(max31865_t *dev)
{
    uint8_t cfg = 0;
    if (max31865_read_reg8(dev, MAX31865_REG_CONFIG_READ, &cfg) == ESP_OK) {
        (void)max31865_write_reg8(dev, MAX31865_REG_CONFIG_WRITE,
                                  cfg | MAX31865_CONFIG_FAULTSTAT);
    }
}

/* Fault status register (0 = no fault). */
static esp_err_t max31865_read_fault(max31865_t *dev, uint8_t *fault)
{
    return max31865_read_reg8(dev, MAX31865_REG_FAULT_STATUS, fault);
}

/* ============================================================
 * CONFIGURATION
 * ============================================================ */

/* ---------- ICM-42688 (I2C) ---------- */
#define I2C_SDA_IO              21
#define I2C_SCL_IO              22
#define I2C_FREQ_HZ             400000
#define ICM_ADDR                0x68
#define ICM_REG_WHO_AM_I        0x75
#define ICM_WHO_AM_I_VALUE      0x47
#define ICM_REG_PWR_MGMT0       0x4E
#define ICM_REG_DATA_START      0x1D    /* TEMP_DATA1: temp(2) accel(6) gyro(6) = 14 bytes */
#define ICM_DATA_LEN            14
#define I2C_TIMEOUT_MS          50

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
#define LOOP_PERIOD_MS          50          /* 20 Hz */

/* ============================================================
 * GLOBALS
 * ============================================================ */

static const char *TAG = "SLAVE1";

static const char *TAG = "SLAVE1_TEST";
static i2c_master_bus_handle_t i2c_bus;
static i2c_master_dev_handle_t imu_dev;
static bool imu_ok = false;

static max31865_t rtd1;
static bool rtd_ok = false;

static adc_oneshot_unit_handle_t adc_handle;
static bool hall_ok = false;
static spi_device_handle_t max_dev;
static bool max_ok = false;

/* ============================================================
 * IMU (ICM-42688 over I2C)
 * ============================================================ */

static esp_err_t icm_write(uint8_t reg, uint8_t value)
{
    uint8_t buf[2] = { reg, value };
    return i2c_master_transmit(imu_dev, buf, 2, I2C_TIMEOUT_MS);
}
static esp_err_t icm_read(uint8_t reg, uint8_t *data, size_t len) {
    return i2c_master_transmit_receive(imu_dev, &reg, 1, data, len, I2C_TIMEOUT_MS);
}
static bool init_imu(void) {
    i2c_master_bus_config_t cfg = {
        .i2c_port = I2C_NUM_0, .sda_io_num = I2C_SDA_IO, .scl_io_num = I2C_SCL_IO,
        .clk_source = I2C_CLK_SRC_DEFAULT, .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true
    };
    esp_err_t err = i2c_new_master_bus(&bus_cfg, &i2c_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C bus setup failed: %s", esp_err_to_name(err));
        return false;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = ICM_ADDR,
        .scl_speed_hz = I2C_FREQ_HZ,
    };
    err = i2c_master_bus_add_device(i2c_bus, &dev_cfg, &imu_dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ICM-42688 device setup failed: %s", esp_err_to_name(err));
        return false;
    }

    uint8_t whoami = 0;
    if (icm_read(ICM_REG_WHO_AM_I, &whoami, 1) != ESP_OK ||
        whoami != ICM_WHO_AM_I_VALUE) {
        ESP_LOGE(TAG, "ICM-42688 check failed. Expected 0x%02X, got 0x%02X. "
                      "Check wiring and the AD0 address pin.",
                 ICM_WHO_AM_I_VALUE, whoami);
        return false;
    }

    /* Accel + gyro in low-noise mode */
    if (icm_write(ICM_REG_PWR_MGMT0, 0x0F) != ESP_OK) {
        ESP_LOGE(TAG, "ICM-42688 power-up write failed");
        return false;
    }
    e = icm_write(ICM_REG_PWR_MGMT0, 0x0F);
    if (e != ESP_OK) { ESP_LOGE(TAG, "IMU power configuration failed: %s", esp_err_to_name(e)); return false; }
    vTaskDelay(pdMS_TO_TICKS(50));
    ESP_LOGI(TAG, "ICM-42688 detected and configured");
    return true;
}
static bool imu_read(int16_t *ax,int16_t *ay,int16_t *az,int16_t *gx,int16_t *gy,int16_t *gz) {
    uint8_t raw[ICM_DATA_LEN];
    if (icm_read(ICM_REG_DATA_START, raw, sizeof(raw)) != ESP_OK) return false;
    *ax=(int16_t)((raw[2]<<8)|raw[3]); *ay=(int16_t)((raw[4]<<8)|raw[5]); *az=(int16_t)((raw[6]<<8)|raw[7]);
    *gx=(int16_t)((raw[8]<<8)|raw[9]); *gy=(int16_t)((raw[10]<<8)|raw[11]); *gz=(int16_t)((raw[12]<<8)|raw[13]);
    return true;
}

/* ============================================================
 * MAX31865 (one board on SPI)
 * ============================================================ */

static bool init_rtd_device(max31865_t *dev, int cs_pin)
{
    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = SPI_CLOCK_HZ,
        .mode = 1,                          /* MAX31865 uses SPI mode 1 or 3 */
        .spics_io_num = cs_pin,
        .queue_size = 1,
    };
    esp_err_t err = spi_bus_add_device(SPI_HOST_ID, &devcfg, &dev->spi_dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "MAX31865 device setup failed: %s", esp_err_to_name(err));
        return false;
    }

    dev->rref = RTD_REF_OHMS;
    dev->rnominal = RTD_NOMINAL_OHMS;
    dev->wires = RTD_WIRING;
    err = max31865_init(dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "MAX31865 configuration failed: %s", esp_err_to_name(err));
        return false;
    }

    uint8_t config = 0;
    err = max31865_read_reg8(dev, MAX31865_REG_CONFIG_READ, &config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "MAX31865 register check failed: %s", esp_err_to_name(err));
        return false;
    }
    uint8_t expected = MAX31865_CONFIG_BIAS | MAX31865_CONFIG_MODEAUTO;
#if MAX31865_MAINS_50HZ
    expected |= MAX31865_CONFIG_FILT50HZ;
#endif
    if (dev->wires == MAX31865_3WIRE) {
        expected |= MAX31865_CONFIG_3WIRE;
    }
    if (config != expected && config != (expected | MAX31865_CONFIG_FAULTSTAT)) {
        ESP_LOGE(TAG, "MAX31865 configuration readback mismatch (0x%02X)", config);
        return false;
    }
    ESP_LOGI(TAG, "MAX31865 configured (config 0x%02X); PT100 temperature disabled", config);
    return true;
}

static bool init_rtd(void)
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
        ESP_LOGE(TAG, "SPI bus setup failed: %s", esp_err_to_name(err));
        return false;
    }
    return init_rtd_device(&rtd1, PIN_NUM_CS1);
}

/* No PT100 is attached in this temporary test, so only fault status is read.
 * A fault is expected with open RTD input and is not interpreted as temperature. */
static bool read_rtd_fault(uint8_t *fault)
{
    if (max31865_read_fault(&rtd1, fault) != ESP_OK) {
        return false;
    }
    if (*fault != 0) {
        max31865_clear_fault(&rtd1);
    }
    return true;
}

/* ============================================================
 * HALL SENSOR (HW-484)
 * ============================================================ */

static bool init_hall(void)
{
    adc_oneshot_unit_init_cfg_t unit_cfg = { .unit_id = HALL_ADC_UNIT };
    esp_err_t err = adc_oneshot_new_unit(&unit_cfg, &adc_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Hall ADC setup failed: %s", esp_err_to_name(err));
        return false;
    }

    adc_oneshot_chan_cfg_t chan_cfg = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .atten = ADC_ATTEN_DB_12,
    };
    err = adc_oneshot_config_channel(adc_handle, HALL_ADC_CHANNEL, &chan_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Hall ADC channel setup failed: %s", esp_err_to_name(err));
        return false;
    }

    gpio_config_t digital_cfg = {
        .pin_bit_mask = (1ULL << HALL_DIGITAL_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    err = gpio_config(&digital_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Hall D0 setup failed: %s", esp_err_to_name(err));
        return false;
    }

    hall_ok = true;
    ESP_LOGI(TAG, "Hall sensor ready (A0 on GPIO34, D0 on GPIO27)");
    return true;
}

/* ============================================================
 * MAIN
 * ============================================================ */

void app_main(void)
{
    printf("\n============================================================\n");
    printf("                      ESP32 SLAVE 1\n");
    printf("============================================================\n\n");

    imu_ok = init_imu();
    rtd_ok = init_rtd();
    (void)init_hall();

    ESP_LOGI(TAG, "CAN: disabled for temporary sensor testing");
    ESP_LOGI(TAG, "PT100: not connected; temperature conversion disabled");

    uint16_t seq = 0;

    while (1) {
        seq++;

        /* ----- 1. IMU ----- */
        int16_t ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0;
        bool imu_valid = imu_ok && imu_read(&ax, &ay, &az, &gx, &gy, &gz);

        /* ----- 2. Hall sensor ----- */
        int hall_raw = 0;
        bool hall_valid = hall_ok &&
            (adc_oneshot_read(adc_handle, HALL_ADC_CHANNEL, &hall_raw) == ESP_OK);
        if (!hall_valid) {
            hall_raw = 0;
        }
        uint8_t hall_d0 = hall_ok ? (uint8_t)gpio_get_level(HALL_DIGITAL_GPIO) : 0;

        /* ----- 3. MAX31865 board check (not a temperature measurement) ----- */
        uint8_t rtd_fault = 0;
        bool rtd_valid = rtd_ok && read_rtd_fault(&rtd_fault);

        ESP_LOGI(TAG,
                 "#%u | A:%d,%d,%d | G:%d,%d,%d | Hall:%d (%+d) D0:%d | "
                 "IMU:%s Hall:%s MAX31865:%s fault:0x%02X | PT100:N/A | CAN:DISABLED",
                 seq, ax, ay, az, gx, gy, gz,
                 hall_raw, hall_raw - HALL_BASELINE, hall_d0,
                 imu_valid ? "ok" : "ERR",
                 hall_valid ? "ok" : "ERR",
                 rtd_valid ? "ok" : "ERR", rtd_fault);

        vTaskDelay(pdMS_TO_TICKS(LOOP_PERIOD_MS));
    }
}
