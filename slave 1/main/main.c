/* ESP Multi Sensor - Slave 1 temporary bench-test firmware
 * ICM-42688 + HW-484 + one MAX31865 (no PT100) | CAN disabled
 * ESP-IDF 5.5+/6.x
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

#define I2C_SDA_IO 21
#define I2C_SCL_IO 22
#define I2C_FREQ_HZ 400000
#define ICM_ADDR 0x68
#define ICM_REG_WHO_AM_I 0x75
#define ICM_REG_PWR_MGMT0 0x4E
#define ICM_REG_DATA_START 0x1D
#define ICM_DATA_LEN 14
#define I2C_TIMEOUT_MS 50
#define HALL_ADC_UNIT ADC_UNIT_1
#define HALL_ADC_CHANNEL ADC_CHANNEL_6
#define HALL_DIGITAL_GPIO GPIO_NUM_27
#define SPI_HOST_ID SPI2_HOST
#define PIN_NUM_MISO GPIO_NUM_19
#define PIN_NUM_MOSI GPIO_NUM_23
#define PIN_NUM_CLK GPIO_NUM_18
#define PIN_NUM_CS1 GPIO_NUM_15
#define SPI_CLOCK_HZ 1000000
#define LOOP_PERIOD_MS 100

static const char *TAG = "SLAVE1_TEST";
static i2c_master_bus_handle_t i2c_bus;
static i2c_master_dev_handle_t imu_dev;
static bool imu_ok = false;
static adc_oneshot_unit_handle_t adc_handle;
static bool hall_ok = false;
static spi_device_handle_t max_dev;
static bool max_ok = false;

static esp_err_t icm_write(uint8_t reg, uint8_t value) {
    uint8_t buf[2] = {reg, value};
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
    esp_err_t e = i2c_new_master_bus(&cfg, &i2c_bus);
    if (e != ESP_OK) { ESP_LOGE(TAG, "I2C bus init: %s", esp_err_to_name(e)); return false; }
    i2c_device_config_t dc = {.dev_addr_length=I2C_ADDR_BIT_LEN_7,.device_address=ICM_ADDR,.scl_speed_hz=I2C_FREQ_HZ};
    e = i2c_master_bus_add_device(i2c_bus, &dc, &imu_dev);
    if (e != ESP_OK) { ESP_LOGE(TAG, "IMU device add: %s", esp_err_to_name(e)); return false; }
    uint8_t who = 0;
    e = icm_read(ICM_REG_WHO_AM_I, &who, 1);
    if (e != ESP_OK || who != 0x47) {
        ESP_LOGE(TAG, "IMU WHO_AM_I check failed (read 0x%02X, err %s)", who, esp_err_to_name(e));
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
static bool init_hall(void) {
    adc_oneshot_unit_init_cfg_t uc={.unit_id=HALL_ADC_UNIT};
    esp_err_t e=adc_oneshot_new_unit(&uc,&adc_handle);
    if(e!=ESP_OK){ESP_LOGE(TAG,"Hall ADC unit init: %s",esp_err_to_name(e));return false;}
    adc_oneshot_chan_cfg_t cc={.bitwidth=ADC_BITWIDTH_DEFAULT,.atten=ADC_ATTEN_DB_12};
    e=adc_oneshot_config_channel(adc_handle,HALL_ADC_CHANNEL,&cc);
    if(e!=ESP_OK){ESP_LOGE(TAG,"Hall ADC channel config: %s",esp_err_to_name(e));return false;}
    gpio_config_t gc={.pin_bit_mask=(1ULL<<HALL_DIGITAL_GPIO),.mode=GPIO_MODE_INPUT,.intr_type=GPIO_INTR_DISABLE};
    e=gpio_config(&gc);
    if(e!=ESP_OK){ESP_LOGE(TAG,"Hall D0 setup: %s",esp_err_to_name(e));return false;}
    ESP_LOGI(TAG,"Hall sensor pins configured");
    return true;
}
/* MAX31865 register-read check only; no RTD/probe means no temperature report. */
static bool init_max31865(void) {
    spi_bus_config_t bc={.miso_io_num=PIN_NUM_MISO,.mosi_io_num=PIN_NUM_MOSI,.sclk_io_num=PIN_NUM_CLK,.quadwp_io_num=-1,.quadhd_io_num=-1};
    esp_err_t e=spi_bus_initialize(SPI_HOST_ID,&bc,SPI_DMA_CH_AUTO);
    if(e!=ESP_OK){ESP_LOGE(TAG,"SPI bus init: %s",esp_err_to_name(e));return false;}
    spi_device_interface_config_t dc={.clock_speed_hz=SPI_CLOCK_HZ,.mode=1,.spics_io_num=PIN_NUM_CS1,.queue_size=1};
    e=spi_bus_add_device(SPI_HOST_ID,&dc,&max_dev);
    if(e!=ESP_OK){ESP_LOGE(TAG,"MAX31865 SPI device setup: %s",esp_err_to_name(e));return false;}
    uint8_t tx[2]={0x00,0xFF},rx[2]={0};
    spi_transaction_t t={.length=16,.tx_buffer=tx,.rx_buffer=rx};
    e=spi_device_polling_transmit(max_dev,&t);
    if(e!=ESP_OK){ESP_LOGE(TAG,"MAX31865 SPI read failed: %s",esp_err_to_name(e));return false;}
    ESP_LOGI(TAG,"MAX31865 SPI register read completed (config=0x%02X); no PT100 attached",rx[1]);
    return true;
}
void app_main(void) {
    printf("\n===================== SLAVE 1 BENCH TEST =====================\n");
    printf("CAN DISABLED | PT100 probes absent | test mode\n\n");
    imu_ok=init_imu();
    hall_ok=init_hall();
    max_ok=init_max31865();
    printf("\n--------------- INITIAL STATUS ----------------\n");
    printf("ICM-42688 : %s\n",imu_ok?"OK":"NOT DETECTED");
    printf("HW-484 Hall: %s\n",hall_ok?"OK":"NOT INITIALISED");
    printf("MAX31865   : %s (SPI check only)\n",max_ok?"SPI CHECK":"NOT INITIALISED");
    printf("PT100 #1/#2: N/A (no probes)\nCAN        : DISABLED\n");
    printf("----------------------------------------------\n\n");
    uint32_t seq=0;
    while(1){
        seq++;
        int16_t ax=0,ay=0,az=0,gx=0,gy=0,gz=0;
        bool iv=imu_ok&&imu_read(&ax,&ay,&az,&gx,&gy,&gz);
        int hall=0; bool hv=hall_ok&&(adc_oneshot_read(adc_handle,HALL_ADC_CHANNEL,&hall)==ESP_OK);
        if(!hv)hall=-1;
        int d0=hall_ok?gpio_get_level(HALL_DIGITAL_GPIO):-1;
        printf("#%lu | IMU:%s | A:%d,%d,%d | G:%d,%d,%d | HALL_A0:%d | D0:%d | PT100:N/A | CAN:OFF\n",
            (unsigned long)seq,iv?"OK":"ERR",ax,ay,az,gx,gy,gz,hall,d0);
        vTaskDelay(pdMS_TO_TICKS(LOOP_PERIOD_MS));
    }
}
