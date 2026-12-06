
/*
 * ============================================================
 * ESP MULTI SENSOR - SLAVE 4
 * ESP-IDF 6.0.2 | ESP32-WROOM-32
 *
 * SENSORS:
 *   PT100 #5 -> MAX31865 -> SPI2
 *   PT100 #6 -> MAX31865 -> SPI3
 *   HK2016   -> ADC1 GPIO34
 *
 * COMMUNICATION:
 *   CAN / TWAI -> 250 kbps
 *
 * CAN IDs:
 *   0x400 -> PT100 temperatures + status
 *   0x401 -> Pressure in Pa + status
 *
 * FEATURES:
 *   Independent subsystem initialization
 *   Independent sensor readings
 *   CAN failure does not stop sensor readings
 *   1000 ms main loop period
 *   Pressure displayed in bar over serial
 * ============================================================
 */

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <limits.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_err.h"

#include "driver/spi_master.h"

#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

#include "esp_twai.h"
#include "esp_twai_onchip.h"


/* ============================================================
 * SUBSYSTEM ENABLES
 * ============================================================ */

#define ENABLE_RTD5       1
#define ENABLE_RTD6       1
#define ENABLE_PRESSURE   1
#define ENABLE_CAN        1


/* ============================================================
 * GENERAL CONFIGURATION
 * ============================================================ */

static const char *TAG = "SLAVE4";

#define LOOP_PERIOD_MS       1000


/* ============================================================
 * PT100 / MAX31865 CONFIGURATION
 * ============================================================ */

#define RTD_NOMINAL_OHMS     100.0f
#define RTD_REFERENCE_OHMS   430.0f

#define RTD_SPI_CLOCK_HZ     1000000

/* PT100 #5 */

#define RTD5_HOST            SPI2_HOST
#define RTD5_SCK             18
#define RTD5_MOSI            23
#define RTD5_MISO            19
#define RTD5_CS              25

/* PT100 #6 */

#define RTD6_HOST            SPI3_HOST
#define RTD6_SCK             14
#define RTD6_MOSI            13
#define RTD6_MISO            27
#define RTD6_CS              26

/* MAX31865 registers */

#define MAX_REG_CONFIG       0x00
#define MAX_REG_RTD_MSB      0x01
#define MAX_REG_FAULT        0x07

/* VBIAS enabled, automatic conversion, 50 Hz filter */
#define MAX_CONFIG_VALUE     0xC1


typedef struct {
    spi_device_handle_t device;
    spi_host_device_t host;

    int sck;
    int mosi;
    int miso;
    int cs;

    bool ready;
} rtd_sensor_t;


static rtd_sensor_t rtd5 = {
    .host = RTD5_HOST,
    .sck = RTD5_SCK,
    .mosi = RTD5_MOSI,
    .miso = RTD5_MISO,
    .cs = RTD5_CS,
    .ready = false
};


static rtd_sensor_t rtd6 = {
    .host = RTD6_HOST,
    .sck = RTD6_SCK,
    .mosi = RTD6_MOSI,
    .miso = RTD6_MISO,
    .cs = RTD6_CS,
    .ready = false
};


/* ============================================================
 * HK2016 PRESSURE SENSOR
 * ============================================================ */

#define PRESSURE_GPIO          34
#define PRESSURE_CHANNEL       ADC_CHANNEL_6

#define PRESSURE_R1            10000.0f
#define PRESSURE_R2            10000.0f

#define PRESSURE_MIN_V         0.5f
#define PRESSURE_MAX_V         4.5f

#define PRESSURE_MAX_BAR       10.0f

#define PRESSURE_SAMPLES       50
#define PRESSURE_SAMPLE_MS     5


static adc_oneshot_unit_handle_t pressure_adc;
static adc_cali_handle_t pressure_cali;

static bool pressure_ready = false;
static bool pressure_calibrated = false;


/* ============================================================
 * CAN CONFIGURATION
 * ============================================================ */

#define CAN_TX_GPIO          GPIO_NUM_5
#define CAN_RX_GPIO          GPIO_NUM_4

#define CAN_BITRATE          250000

#define CAN_ID_TEMPERATURE   0x400
#define CAN_ID_PRESSURE      0x401

static twai_node_handle_t can_node = NULL;

static bool can_ready = false;
static bool can_error_logged = false;


/* ============================================================
 * SEQUENCE COUNTER
 * ============================================================ */

static uint16_t sequence = 0;


/* ============================================================
 * MAX31865 SPI FUNCTIONS
 * ============================================================ */

static esp_err_t max_write(
    spi_device_handle_t device,
    uint8_t reg,
    uint8_t value)
{
    uint8_t data[2] = {
        (uint8_t)(reg | 0x80),
        value
    };

    spi_transaction_t transaction = {
        .length = 16,
        .tx_buffer = data
    };

    return spi_device_polling_transmit(
        device,
        &transaction
    );
}


static esp_err_t max_read(
    spi_device_handle_t device,
    uint8_t reg,
    uint8_t *output,
    size_t length)
{
    if (length == 0 || length > 2) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t tx[3] = {
        (uint8_t)(reg & 0x7F),
        0xFF,
        0xFF
    };

    uint8_t rx[3] = {0};

    spi_transaction_t transaction = {
        .length = (length + 1) * 8,
        .tx_buffer = tx,
        .rx_buffer = rx
    };

    esp_err_t err = spi_device_polling_transmit(
        device,
        &transaction
    );

    if (err == ESP_OK) {
        for (size_t i = 0; i < length; i++) {
            output[i] = rx[i + 1];
        }
    }

    return err;
}


/* ============================================================
 * INDEPENDENT PT100 INITIALIZATION
 * ============================================================ */

static bool init_rtd(
    rtd_sensor_t *sensor,
    const char *name)
{
    spi_bus_config_t bus_config = {
        .mosi_io_num = sensor->mosi,
        .miso_io_num = sensor->miso,
        .sclk_io_num = sensor->sck,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 16
    };

    esp_err_t err = spi_bus_initialize(
        sensor->host,
        &bus_config,
        SPI_DMA_DISABLED
    );

    if (err != ESP_OK) {
        ESP_LOGE(
            TAG,
            "%s SPI initialization failed: %s",
            name,
            esp_err_to_name(err)
        );

        return false;
    }

    spi_device_interface_config_t device_config = {
        .clock_speed_hz = RTD_SPI_CLOCK_HZ,
        .mode = 1,
        .spics_io_num = sensor->cs,
        .queue_size = 1
    };

    err = spi_bus_add_device(
        sensor->host,
        &device_config,
        &sensor->device
    );

    if (err != ESP_OK) {
        ESP_LOGE(
            TAG,
            "%s SPI device initialization failed: %s",
            name,
            esp_err_to_name(err)
        );

        return false;
    }

    err = max_write(
        sensor->device,
        MAX_REG_CONFIG,
        MAX_CONFIG_VALUE
    );

    if (err != ESP_OK) {
        ESP_LOGE(
            TAG,
            "%s MAX31865 configuration failed",
            name
        );

        return false;
    }

    vTaskDelay(pdMS_TO_TICKS(100));

    sensor->ready = true;

    ESP_LOGI(
        TAG,
        "%s initialized successfully",
        name
    );

    return true;
}


/* ============================================================
 * PT100 RESISTANCE TO TEMPERATURE
 * CALLENDAR-VAN DUSEN EQUATION
 * ============================================================ */

static bool rtd_resistance_to_temperature(
    float resistance,
    float *temperature)
{
    const float A = 3.9083e-3f;
    const float B = -5.775e-7f;
    const float C = -4.183e-12f;

    const float R0 = RTD_NOMINAL_OHMS;

    if (resistance <= 0.0f) {
        return false;
    }

    float ratio = resistance / R0;

    float discriminant =
        A * A - 4.0f * B * (1.0f - ratio);

    if (discriminant < 0.0f) {
        return false;
    }

    float t =
        (-A + sqrtf(discriminant)) / (2.0f * B);

    if (ratio < 1.0f) {

        t = (ratio - 1.0f) / A;

        for (int i = 0; i < 10; i++) {

            float t2 = t * t;
            float t3 = t2 * t;

            float f =
                1.0f + A * t + B * t2
                + C * (t - 100.0f) * t3 - ratio;

            float derivative =
                A + 2.0f * B * t
                + C * (4.0f * t3 - 300.0f * t2);

            if (fabsf(derivative) < 1e-10f) {
                return false;
            }

            t -= f / derivative;
        }
    }

    if (!isfinite(t) || t < -200.0f || t > 850.0f) {
        return false;
    }

    *temperature = t;

    return true;
}


/* ============================================================
 * INDEPENDENT PT100 READING
 * ============================================================ */

static bool read_rtd(
    rtd_sensor_t *sensor,
    float *temperature,
    uint8_t *fault)
{
    if (!sensor->ready) {
        return false;
    }

    uint8_t raw_data[2] = {0};
    uint8_t fault_data = 0;

    if (max_read(
            sensor->device,
            MAX_REG_RTD_MSB,
            raw_data,
            2) != ESP_OK) {
        return false;
    }

    if (max_read(
            sensor->device,
            MAX_REG_FAULT,
            &fault_data,
            1) != ESP_OK) {
        return false;
    }

    *fault = fault_data;

    uint16_t raw = (
        ((uint16_t)raw_data[0] << 8) |
        raw_data[1]
    ) >> 1;

    if (fault_data != 0 || raw == 0 || raw >= 0x7FFF) {

        uint8_t config = MAX_CONFIG_VALUE | 0x02;

        (void)max_write(
            sensor->device,
            MAX_REG_CONFIG,
            config
        );

        (void)max_write(
            sensor->device,
            MAX_REG_CONFIG,
            MAX_CONFIG_VALUE
        );

        return false;
    }

    float resistance =
        (raw * RTD_REFERENCE_OHMS) / 32768.0f;

    return rtd_resistance_to_temperature(
        resistance,
        temperature
    );
}


/* ============================================================
 * HK2016 ADC INITIALIZATION
 * ============================================================ */

static bool init_pressure(void)
{
    adc_oneshot_unit_init_cfg_t unit_config = {
        .unit_id = ADC_UNIT_1
    };

    esp_err_t err = adc_oneshot_new_unit(
        &unit_config,
        &pressure_adc
    );

    if (err != ESP_OK) {
        ESP_LOGE(
            TAG,
            "Pressure ADC initialization failed: %s",
            esp_err_to_name(err)
        );

        return false;
    }

    adc_oneshot_chan_cfg_t channel_config = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .atten = ADC_ATTEN_DB_12
    };

    err = adc_oneshot_config_channel(
        pressure_adc,
        PRESSURE_CHANNEL,
        &channel_config
    );

    if (err != ESP_OK) {
        ESP_LOGE(
            TAG,
            "Pressure ADC channel setup failed: %s",
            esp_err_to_name(err)
        );

        return false;
    }

    adc_cali_line_fitting_config_t cal_config = {
        .unit_id = ADC_UNIT_1,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT
    };

    err = adc_cali_create_scheme_line_fitting(
        &cal_config,
        &pressure_cali
    );

    if (err == ESP_OK) {
        pressure_calibrated = true;

        ESP_LOGI(TAG, "ADC calibration enabled");
    } else {
        pressure_calibrated = false;

        ESP_LOGW(
            TAG,
            "ADC calibration unavailable; pressure readings invalid"
        );
    }

    ESP_LOGI(
        TAG,
        "HK2016 pressure sensor initialized on GPIO34"
    );

    return true;
}


/* ============================================================
 * HK2016 PRESSURE READING
 *
 * Sensor:
 *   0.5 V -> 0 bar
 *   4.5 V -> 10 bar
 *
 * Divider:
 *   10k upper + 10k lower
 * ============================================================ */

static bool read_pressure(int32_t *pressure_pa)
{
    if (!pressure_ready || !pressure_calibrated) {
        return false;
    }

    int total_mv = 0;

    for (int i = 0; i < PRESSURE_SAMPLES; i++) {

        int raw = 0;

        if (adc_oneshot_read(
                pressure_adc,
                PRESSURE_CHANNEL,
                &raw) != ESP_OK) {
            return false;
        }

        int mv = 0;

        if (adc_cali_raw_to_voltage(pressure_cali, raw, &mv) != ESP_OK) {
            return false;
        }
        total_mv += mv;

        vTaskDelay(
            pdMS_TO_TICKS(PRESSURE_SAMPLE_MS)
        );
    }

    float adc_voltage =
        (total_mv / (float)PRESSURE_SAMPLES) / 1000.0f;

    /* Reconstruct voltage before the divider. */

    float sensor_voltage =
        adc_voltage *
        (PRESSURE_R1 + PRESSURE_R2) /
        PRESSURE_R2;

    /* Calculate without clipping, including values outside the sensor range. */

    float pressure_bar =
        (sensor_voltage - PRESSURE_MIN_V) /
        (PRESSURE_MAX_V - PRESSURE_MIN_V) *
        PRESSURE_MAX_BAR;

    /* Keep CAN pressure in Pa. */

    *pressure_pa = (int32_t)lroundf(
        pressure_bar * 100000.0f
    );

    return sensor_voltage >= PRESSURE_MIN_V && sensor_voltage <= PRESSURE_MAX_V;
}


/* ============================================================
 * CAN INITIALIZATION
 * ============================================================ */

static bool init_can(void)
{
    twai_onchip_node_config_t config = {
        .io_cfg.tx = CAN_TX_GPIO,
        .io_cfg.rx = CAN_RX_GPIO,
        .bit_timing.bitrate = CAN_BITRATE,
        .tx_queue_depth = 4
    };

    esp_err_t err = twai_new_node_onchip(
        &config,
        &can_node
    );

    if (err != ESP_OK) {
        ESP_LOGE(
            TAG,
            "CAN creation failed: %s",
            esp_err_to_name(err)
        );

        return false;
    }

    err = twai_node_enable(can_node);

    if (err != ESP_OK) {
        ESP_LOGE(
            TAG,
            "CAN enable failed: %s",
            esp_err_to_name(err)
        );

        return false;
    }

    ESP_LOGI(
        TAG,
        "CAN initialized successfully at 250000 bps"
    );

    return true;
}


/* ============================================================
 * BIG-ENDIAN DATA ENCODING
 * ============================================================ */

static void put_be16(
    uint8_t *data,
    uint16_t value)
{
    data[0] = (uint8_t)(value >> 8);
    data[1] = (uint8_t)value;
}


static void put_be32(
    uint8_t *data,
    uint32_t value)
{
    data[0] = (uint8_t)(value >> 24);
    data[1] = (uint8_t)(value >> 16);
    data[2] = (uint8_t)(value >> 8);
    data[3] = (uint8_t)value;
}


/* ============================================================
 * CAN TRANSMISSION
 * ============================================================ */

static bool send_can_frame(
    uint32_t id,
    uint8_t data[8])
{
#if ENABLE_CAN

    if (!can_ready || can_node == NULL) {
        return false;
    }

    twai_frame_t frame = {
        .header.id = id,
        .header.ide = false,
        .buffer = data,
        .buffer_len = 8
    };

    esp_err_t err = twai_node_transmit(
        can_node,
        &frame,
        0
    );

    if (err != ESP_OK) {

        if (!can_error_logged) {
            ESP_LOGE(
                TAG,
                "CAN transmission error: %s",
                esp_err_to_name(err)
            );

            can_error_logged = true;
        }

        return false;
    }

    return true;

#else

    (void)id;
    (void)data;

    return false;

#endif
}


/* ============================================================
 * TEMPERATURE CAN FRAME
 *
 * ID: 0x400
 *
 * Byte 0-1: PT100 #5, signed centi-degrees C
 * Byte 2-3: PT100 #6, signed centi-degrees C
 * Byte 4:   Validity flags
 * Byte 5-6: Sequence
 * Byte 7:   Reserved
 * ============================================================ */

static void transmit_temperatures(
    bool valid5,
    float temp5,
    bool valid6,
    float temp6)
{
    uint8_t data[8] = {0};

    int16_t t5 = valid5
        ? (int16_t)lroundf(temp5 * 100.0f)
        : INT16_MIN;

    int16_t t6 = valid6
        ? (int16_t)lroundf(temp6 * 100.0f)
        : INT16_MIN;

    put_be16(&data[0], (uint16_t)t5);
    put_be16(&data[2], (uint16_t)t6);

    data[4] =
        (valid5 ? 0x01 : 0) |
        (valid6 ? 0x02 : 0);

    put_be16(&data[5], sequence);

    (void)send_can_frame(
        CAN_ID_TEMPERATURE,
        data
    );
}


/* ============================================================
 * PRESSURE CAN FRAME
 *
 * ID: 0x401
 *
 * Byte 0-3: Pressure in Pa
 * Byte 4:   Validity
 * Byte 5-6: Sequence
 * Byte 7:   Reserved
 * ============================================================ */

static void transmit_pressure(
    bool valid,
    int32_t pressure_pa)
{
    uint8_t data[8] = {0};

    put_be32(
        &data[0],
        valid ? (uint32_t)pressure_pa : UINT32_MAX
    );

    data[4] = valid ? 1 : 0;

    put_be16(&data[5], sequence);

    (void)send_can_frame(
        CAN_ID_PRESSURE,
        data
    );
}


/* ============================================================
 * MAIN APPLICATION
 * ============================================================ */

void app_main(void)
{
    ESP_LOGI(TAG, "================================");
    ESP_LOGI(TAG, "SLAVE 4 INITIALIZING");
    ESP_LOGI(TAG, "================================");

    /* Initialize PT100 #5 independently. */

#if ENABLE_RTD5
    bool rtd5_ok = init_rtd(
        &rtd5,
        "PT100 #5"
    );
#else
    bool rtd5_ok = false;
#endif

    /* Initialize PT100 #6 independently. */

#if ENABLE_RTD6
    bool rtd6_ok = init_rtd(
        &rtd6,
        "PT100 #6"
    );
#else
    bool rtd6_ok = false;
#endif

    /* Initialize pressure independently. */

#if ENABLE_PRESSURE
    pressure_ready = init_pressure();
#endif

    /* Initialize CAN independently. */

#if ENABLE_CAN
    can_ready = init_can();
#endif

    ESP_LOGI(TAG, "================================");
    ESP_LOGI(TAG, "INITIALIZATION COMPLETE");

    ESP_LOGI(
        TAG,
        "PT100 #5: %s",
        rtd5_ok ? "READY" : "OFFLINE"
    );

    ESP_LOGI(
        TAG,
        "PT100 #6: %s",
        rtd6_ok ? "READY" : "OFFLINE"
    );

    ESP_LOGI(
        TAG,
        "PRESSURE: %s",
        pressure_ready ? "READY" : "OFFLINE"
    );

    ESP_LOGI(
        TAG,
        "CAN: %s",
        can_ready ? "READY" : "OFFLINE/DISABLED"
    );

    ESP_LOGI(TAG, "================================");


    /* ========================================================
     * MAIN LOOP
     * ======================================================== */

    TickType_t last_cycle = xTaskGetTickCount();
    while (1) {

        sequence++;

        /* ---------------- PT100 #5 ---------------- */

        float temp5 = 0.0f;
        uint8_t fault5 = 0;

        bool valid5 = false;

#if ENABLE_RTD5
        if (rtd5_ok) {
            valid5 = read_rtd(
                &rtd5,
                &temp5,
                &fault5
            );
        }
#endif

        /* ---------------- PT100 #6 ---------------- */

        float temp6 = 0.0f;
        uint8_t fault6 = 0;

        bool valid6 = false;

#if ENABLE_RTD6
        if (rtd6_ok) {
            valid6 = read_rtd(
                &rtd6,
                &temp6,
                &fault6
            );
        }
#endif

        /* ---------------- PRESSURE ---------------- */

        int32_t pressure_pa = 0;

        bool pressure_valid = false;

#if ENABLE_PRESSURE
        pressure_valid = read_pressure(&pressure_pa);
#endif

        /* ---------------- PRESSURE IN BAR ---------------- */

        float pressure_bar =
            pressure_pa / 100000.0f;


/* ---------------- SERIAL OUTPUT ---------------- */

ESP_LOGI(
    TAG,
    "SEQ=%u | PT5=%.2f C [%s] fault=0x%02X || "
    "PT6=%.2f C [%s] fault=0x%02X",
    (unsigned int)sequence,
    temp5,
    valid5 ? "OK" : "INVALID",
    (unsigned int)fault5,
    temp6,
    valid6 ? "OK" : "INVALID",
    (unsigned int)fault6
);

ESP_LOGI(
    TAG,
    "PRESSURE=%.3f bar [%s] || CAN=%s",
    pressure_bar,
    pressure_valid ? "OK" : "INVALID",
    can_ready ? "READY" : "OFFLINE/DISABLED"
);


        /* ---------------- CAN TRANSMISSION ---------------- */

#if ENABLE_CAN

        if (can_ready) {

            transmit_temperatures(
                valid5,
                temp5,
                valid6,
                temp6
            );

            transmit_pressure(
                pressure_valid,
                pressure_pa
            );
        }

#endif

        /* Include sensor sampling and processing in the 1000 ms period. */

        vTaskDelayUntil(&last_cycle, pdMS_TO_TICKS(LOOP_PERIOD_MS));
    }
}
