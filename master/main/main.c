/*
 * ============================================================
 *              ESP MULTI SENSOR - MASTER
 * ============================================================
 *
 *  Board : ESP32-WROOM-32 DevKit
 *  SDK   : ESP-IDF v6.x
 *
 *  PURPOSE
 *    Central CAN receiver for the ESP Multi Sensor system.
 *
 *  CAN
 *    Bitrate : 250 kbit/s
 *    TX      : GPIO 5
 *    RX      : GPIO 4
 *    Format  : Standard 11-bit sensors and extended 29-bit BMS CAN
 *
 *  IMPORTANT
 *    All multi-byte sensor values use BIG-ENDIAN encoding.
 *
 *  CURRENT VERSION
 *    - Initializes CAN/TWAI
 *    - Receives CAN frames
 *    - Decodes all four slave nodes
 *    - Prints decoded sensor data
 *    - Tracks slave communication
 *
 *  Slave 2 no longer controls a relay.
 *
 * ============================================================
 */

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

#include "esp_log.h"
#include "esp_err.h"

#include "esp_twai.h"
#include "esp_twai_onchip.h"
#include "monitor.h"


/* ============================================================
 * TAG
 * ============================================================ */

static const char *TAG = "MASTER";


/* ============================================================
 * CAN CONFIGURATION
 * ============================================================ */

#define CAN_TX_GPIO             GPIO_NUM_5
#define CAN_RX_GPIO             GPIO_NUM_4

#define CAN_BITRATE             250000

#define CAN_RX_QUEUE_LENGTH     32

#define CAN_FRAME_LENGTH        8
#define BMS_DATA_ID             0xF5 /* extended TOPBMS frame */
#define BMS_TELEMETRY_ID        0x510 /* standard Master frame */
#define BMS_FORWARD_INTERVAL_MS 1000


/* ============================================================
 * SLAVE 1 CAN IDs
 * ============================================================ */

#define S1_ID_IMU               0x100
#define S1_ID_GYRO_HALL         0x101
#define S1_ID_TEMP_STATUS       0x102


/* ============================================================
 * SLAVE 2 CAN ID
 * ============================================================ */

#define S2_ID_ADC               0x200
#define S2_ID_LIDAR             0x201
#define S2_ID_RELAY_STATUS      0x202

/* Control frames are intentionally outside the sensor and telemetry ranges. */
#define TLM_ID_RELAY_STATUS     0x50A
#define TLM_ID_RELAY_COMMAND    0x600 /* Telemetry -> Master */
#define S2_ID_RELAY_COMMAND     0x610 /* Master -> Slave 2 */
#define RELAY_COMMAND_MAGIC     0xA5
#define RELAY_COMMAND_TRAILER   0x5A
#define RELAY_HEARTBEAT_MS      250
#define RELAY_GUI_TIMEOUT_MS    1000


/* ============================================================
 * SLAVE 3 CAN IDs
 * ============================================================ */

#define S3_ID_TEMPERATURE       0x300
#define S3_ID_DISTANCE_PRESSURE 0x301
#define S3_ID_STATUS             0x302


/* ============================================================
 * SLAVE 4 CAN IDs
 * ============================================================ */

#define S4_ID_RTDS              0x400
#define S4_ID_HALL              0x401

/* Set both values above zero after determining them for the hardware. */
#define BRAKE_DROP_THRESHOLD_PA 0
#define BRAKE_DROP_WINDOW_MS    0
#define BRAKE_EVENT_CAN_ID      0x50E


/* ============================================================
 * CAN HANDLE
 * ============================================================ */

static twai_node_handle_t can_node = NULL;
static SemaphoreHandle_t tx_mutex;
static bool tx_stalled;

/* The driver retains the frame and buffer until completion. A timeout leaves
 * both untouched and stops new transmissions until restart. */
static esp_err_t transmit_frame(uint32_t id, const uint8_t data[8])
{
    static uint8_t buffer[8];
    static twai_frame_t frame;
    if (!tx_mutex || xSemaphoreTake(tx_mutex, pdMS_TO_TICKS(100)) != pdTRUE)
        return ESP_ERR_TIMEOUT;
    esp_err_t err = ESP_ERR_INVALID_STATE;
    if (!tx_stalled) {
        for (int i = 0; i < 8; ++i) buffer[i] = data[i];
        frame = (twai_frame_t){.header.id = id, .buffer = buffer, .buffer_len = 8};
        err = twai_node_transmit(can_node, &frame, 20);
        if (err == ESP_OK) {
            err = twai_node_transmit_wait_all_done(can_node, 100);
            if (err != ESP_OK) tx_stalled = true;
        }
    }
    xSemaphoreGive(tx_mutex);
    return err;
}

/* Independent of slave sensor traffic, so Telemetry can monitor Master. */
static void master_heartbeat_task(void *arg)
{
    (void)arg;
    const uint8_t heartbeat[8] = {'M', 'S', 'T', '1', 0, 0, 0, 0};
    while (1) {
        if (transmit_frame(0x50D, heartbeat) != ESP_OK)
            ESP_LOGW(TAG, "Master heartbeat transmission failed");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}


/* ============================================================
 * RECEIVED FRAME STRUCTURE
 *
 * The ISR callback copies received CAN data into this structure
 * and places it into the FreeRTOS queue.
 * ============================================================ */

typedef struct
{
    uint32_t id;
    uint8_t data[CAN_FRAME_LENGTH];
    uint8_t length;
    bool extended;
    TickType_t received_tick;

} can_rx_message_t;


static QueueHandle_t can_rx_queue = NULL;


/* ============================================================
 * SLAVE ONLINE TRACKING
 *
 * Used later for Master health monitoring.
 * ============================================================ */

static volatile uint32_t slave1_last_rx = 0;
static volatile uint32_t slave2_last_rx = 0;
static volatile uint32_t slave3_last_rx = 0;
static volatile uint32_t slave4_last_rx = 0;
static volatile bool slave1_seen, slave2_seen, slave3_seen, slave4_seen;

static uint32_t master_tlm_tx_ok = 0;
static uint32_t master_tlm_tx_fail = 0;
static volatile uint32_t master_rx_drops = 0;

/* Relay stays OFF until a valid, fresh command is received from Telemetry. */
static bool relay_requested = false;
static uint16_t relay_sequence = 0;
static TickType_t relay_last_gui_command = 0;


/* ============================================================
 * BIG-ENDIAN HELPERS
 * ============================================================ */

static uint16_t read_be16(
    const uint8_t *data
)
{
    return
        ((uint16_t)data[0] << 8) |
        ((uint16_t)data[1]);
}


static int16_t read_be_signed16(
    const uint8_t *data
)
{
    return (int16_t)read_be16(data);
}


static uint32_t read_be32(
    const uint8_t *data
)
{
    return
        ((uint32_t)data[0] << 24) |
        ((uint32_t)data[1] << 16) |
        ((uint32_t)data[2] << 8)  |
        ((uint32_t)data[3]);
}

/* Detect a fall from the highest valid pressure seen within the window.
 * The event is latched until Master restarts; it is not a release indication. */
static void check_brake_pressure(const can_rx_message_t *message)
{
    static bool have_baseline, latched, have_sequence;
    static uint16_t last_sequence;
    static int32_t baseline;
    static TickType_t baseline_tick;
    if (BRAKE_DROP_THRESHOLD_PA <= 0 || BRAKE_DROP_WINDOW_MS <= 0) return;
    TickType_t window = pdMS_TO_TICKS(BRAKE_DROP_WINDOW_MS);
    if (window == 0 || message->length != CAN_FRAME_LENGTH ||
        !(message->data[4] & 1) ||
        (xTaskGetTickCount() - message->received_tick) > window) {
        have_baseline = false;
        have_sequence = false;
        return;
    }
    int32_t pressure = (int32_t)read_be32(message->data);
    if (pressure < 0 || pressure > 1000000) {
        have_baseline = false;
        have_sequence = false;
        return;
    }
    uint16_t sequence = read_be16(&message->data[5]);
    if (have_sequence) {
        uint16_t delta = (uint16_t)(sequence - last_sequence);
        if (delta == 0 || delta >= 0x8000) {
            have_baseline = false;
            have_sequence = false;
            return;
        }
    }
    last_sequence = sequence;
    have_sequence = true;
    TickType_t now = message->received_tick;
    if (!have_baseline || (now - baseline_tick) > window || pressure > baseline) {
        baseline = pressure;
        baseline_tick = now;
        have_baseline = true;
    } else if (baseline - pressure >= BRAKE_DROP_THRESHOLD_PA) {
        latched = true;
    }
    if (latched) {
        const uint8_t event[8] = {'B', 'R', 'K', 1, 1, 0, 0, 0};
        if (transmit_frame(BRAKE_EVENT_CAN_ID, event) != ESP_OK)
            ESP_LOGW(TAG, "Brake pressure-drop event transmission failed");
    }
}

static void write_be16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)(value >> 8);
    data[1] = (uint8_t)value;
}

static uint8_t relay_command_checksum(const uint8_t data[8])
{
    uint8_t checksum = 0;
    for (int i = 0; i < 6; ++i)
        checksum ^= data[i];
    return checksum;
}



/* ============================================================
 * MASTER TELEMETRY PUBLISHER
 *
 * Original Slave frames are decoded by the functions above.
 * After decoding, the same 8 data bytes are republished using
 * Master-owned IDs 0x500..0x50C. Telemetry ESP forwards these
 * frames unchanged; Pilot decodes them using this mapping.
 * ============================================================ */
static uint32_t master_telemetry_id(uint32_t slave_id)
{
    switch (slave_id)
    {
        case S1_ID_IMU:               return 0x500;
        case S1_ID_GYRO_HALL:         return 0x501;
        case S1_ID_TEMP_STATUS:       return 0x502;
        case S2_ID_ADC:               return 0x503;
        case S2_ID_LIDAR:             return 0x509;
        case 0x203:                   return 0x50B;
        case 0x204:                   return 0x50C;
        case S3_ID_TEMPERATURE:       return 0x504;
        case S3_ID_DISTANCE_PRESSURE: return 0x505;
        case S3_ID_STATUS:            return 0x506;
        case S4_ID_RTDS:              return 0x507;
        case S4_ID_HALL:              return 0x508;
        default:                      return 0;
    }
}

/* Send one Master-owned relay heartbeat to Slave 2. */
static void send_relay_command(void)
{
    uint8_t data[CAN_FRAME_LENGTH] = {0};
    data[0] = RELAY_COMMAND_MAGIC;
    data[1] = relay_requested ? 1 : 0;
    write_be16(&data[2], relay_sequence);
    data[4] = 'M';
    data[5] = '2';
    data[6] = relay_command_checksum(data);
    data[7] = RELAY_COMMAND_TRAILER;

    esp_err_t err = transmit_frame(S2_ID_RELAY_COMMAND, data);
    if (err != ESP_OK)
        ESP_LOGE(TAG, "Relay command TX failed: %s", esp_err_to_name(err));
}

/* Accept only the exact, CRC-checked command format emitted by Telemetry. */
static void handle_telemetry_relay_command(const can_rx_message_t *message)
{
    const uint8_t *data = message->data;
    uint16_t sequence = read_be16(&data[2]);
    uint16_t delta = (uint16_t)(sequence - relay_sequence);

    if (message->length != CAN_FRAME_LENGTH ||
        data[0] != RELAY_COMMAND_MAGIC || data[1] > 1 ||
        data[4] != 'G' || data[5] != 'U' ||
        data[6] != relay_command_checksum(data) ||
        data[7] != RELAY_COMMAND_TRAILER ||
        (relay_last_gui_command != 0 && (delta == 0 || delta >= 0x8000))) {
        ESP_LOGW(TAG, "Rejected invalid or stale relay command");
        return;
    }

    relay_requested = data[1] == 1;
    relay_sequence = sequence;
    relay_last_gui_command = xTaskGetTickCount();
    ESP_LOGI(TAG, "Validated GUI relay request: %s, sequence=%u",
             relay_requested ? "ON" : "OFF", relay_sequence);
}

/* A loss of GUI/Telemetry keepalives is an explicit OFF command. */
static void relay_command_task(void *arg)
{
    (void)arg;
    while (1) {
        TickType_t now = xTaskGetTickCount();
        if (relay_requested &&
            (now - relay_last_gui_command) > pdMS_TO_TICKS(RELAY_GUI_TIMEOUT_MS)) {
            relay_requested = false;
            ESP_LOGW(TAG, "Relay GUI keepalive expired; requesting OFF");
        }
        send_relay_command();
        vTaskDelay(pdMS_TO_TICKS(RELAY_HEARTBEAT_MS));
    }
}

static void publish_master_telemetry(const can_rx_message_t *message)
{
    uint32_t out_id = master_telemetry_id(message->id);
    if (out_id == 0 || message->length != CAN_FRAME_LENGTH)
        return;

    esp_err_t err = transmit_frame(out_id, message->data);
    if (err != ESP_OK)
    {
        master_tlm_tx_fail++;
        ESP_LOGE(TAG, "Telemetry CAN enqueue failed ID=0x%03" PRIX32 ": %s",
                 out_id, esp_err_to_name(err));
        return;
    }

    master_tlm_tx_ok++;
    ESP_LOGD(TAG, "Published Slave ID 0x%03" PRIX32 " as Master ID 0x%03" PRIX32,
             message->id, out_id);
}

/* ============================================================
 * CAN RECEIVE CALLBACK
 *
 * IMPORTANT:
 * This callback executes in the TWAI receive callback context.
 *
 * We do NOT perform heavy processing here.
 *
 * We:
 *   1. Receive the frame
 *   2. Copy it into a queue
 *   3. Return
 *
 * The normal FreeRTOS task performs all decoding.
 * ============================================================ */

static bool can_rx_callback(
    twai_node_handle_t handle,
    const twai_rx_done_event_data_t *edata,
    void *user_ctx
)
{
    (void)edata;
    (void)user_ctx;


    can_rx_message_t message;


    /*
     * Buffer used by the TWAI driver to place
     * the received CAN data.
     */

    twai_frame_t frame = {
        .buffer = message.data,
        .buffer_len = sizeof(message.data),
    };


    /*
     * Receive the frame.
     */

    if (
        twai_node_receive_from_isr(
            handle,
            &frame
        ) != ESP_OK
    )
    {
        return false;
    }


    /*
     * Save CAN identifier.
     */

    if (frame.header.rtr || frame.header.fdf || frame.header.dlc != CAN_FRAME_LENGTH ||
        (frame.header.ide && frame.header.id != BMS_DATA_ID))
        return false;
    message.extended = frame.header.ide;
    message.id =
        frame.header.id;


    /*
     * All current slave frames are
     * 8-byte classic CAN frames.
     */

    message.length =
        CAN_FRAME_LENGTH;
    message.received_tick = xTaskGetTickCountFromISR();


    /*
     * Put received frame into queue.
     */

    BaseType_t higher_priority_task_woken =
        pdFALSE;


    if (xQueueSendFromISR(
        can_rx_queue,
        &message,
        &higher_priority_task_woken
    ) != pdTRUE) master_rx_drops++;


    return (
        higher_priority_task_woken ==
        pdTRUE
    );
}


/* ============================================================
 * CAN INITIALIZATION
 * ============================================================ */

static bool can_init(void)
{
    /*
     * Create receive queue first.
     */

    can_rx_queue =
        xQueueCreate(
            CAN_RX_QUEUE_LENGTH,
            sizeof(can_rx_message_t)
        );


    if (can_rx_queue == NULL)
    {
        ESP_LOGE(
            TAG,
            "Failed to create CAN RX queue"
        );

        return false;
    }


    /*
     * Configure on-chip TWAI.
     */

    twai_onchip_node_config_t config = {
        .io_cfg.tx = CAN_TX_GPIO,
        .io_cfg.rx = CAN_RX_GPIO,

        .bit_timing.bitrate =
            CAN_BITRATE,

        /*
         * We are not transmitting from
         * the Master yet, but keeping a
         * small TX queue makes the node
         * ready for future commands.
         */

        .tx_queue_depth = 8,
    };


    esp_err_t err = twai_new_node_onchip(&config, &can_node);
    if (err != ESP_OK) { ESP_LOGE(TAG, "CAN DISCONNECTED: %s", esp_err_to_name(err)); return false; }


    /*
     * Register receive callback BEFORE
     * enabling the CAN node.
     */

    twai_event_callbacks_t callbacks = {
        .on_rx_done = can_rx_callback,
    };


    err = twai_node_register_event_callbacks(can_node, &callbacks, NULL);
    if (err != ESP_OK) { ESP_LOGE(TAG, "CAN callback unavailable: %s", esp_err_to_name(err)); return false; }


    /*
     * Enable CAN controller.
     */

    err = twai_node_enable(can_node);
    if (err != ESP_OK) { ESP_LOGE(TAG, "CAN enable failed: %s", esp_err_to_name(err)); return false; }


    ESP_LOGI(
        TAG,
        "CAN initialized"
    );

    ESP_LOGI(
        TAG,
        "CAN bitrate : %d bit/s",
        CAN_BITRATE
    );

    ESP_LOGI(
        TAG,
        "CAN TX      : GPIO %d",
        CAN_TX_GPIO
    );

    ESP_LOGI(
        TAG,
        "CAN RX      : GPIO %d",
        CAN_RX_GPIO
    );
    return true;
}


/* ============================================================
 * SLAVE 1 DECODER
 * ============================================================ */

static void decode_slave1(const can_rx_message_t *m)
{
    const uint8_t *d = m->data;
    switch (m->id) {
    case S1_ID_IMU:
        ESP_LOGI(TAG, "S1 | LiDAR1=%u mm seq=%u (0xffff invalid)", read_be16(d), read_be16(d+6)); break;
    case S1_ID_GYRO_HALL:
        ESP_LOGI(TAG, "S1 | Hall1 raw=%u", read_be16(d+6)); break;
    case S1_ID_TEMP_STATUS:
        ESP_LOGI(TAG, "S1 | PT1=%.2f C Hall D0=%u fault=%u status=0x%02X",
                 read_be_signed16(d)/100.0f, d[4], d[5], d[7]); break;
    }
}

static void decode_slave2(const can_rx_message_t *m)
{
    const uint8_t *d = m->data;
    switch (m->id) {
    case S2_ID_ADC:
        ESP_LOGI(TAG, "S2 | PT2=%.2f C fault=%u valid=%u seq=%u",
                 read_be_signed16(d)/100.0f, d[4], d[6]&1, d[7]); break;
    case S2_ID_LIDAR:
        ESP_LOGI(TAG, "S2 | LiDAR2=%u mm valid=%u seq=%u", read_be16(d), d[4]&1, read_be16(d+6)); break;
    case 0x203:
    case 0x204:
        ESP_LOGI(TAG, "S2 | IMU %s raw=%d,%d,%d valid=%u seq=%u",
                 m->id == 0x203 ? "accel" : "gyro", read_be_signed16(d),
                 read_be_signed16(d+2), read_be_signed16(d+4), d[6]&1, d[7]); break;
    }
}

static void decode_slave3(const can_rx_message_t *m)
{
    const uint8_t *d = m->data;
    switch (m->id) {
    case S3_ID_TEMPERATURE:
        ESP_LOGI(TAG, "S3 | PT3=%.2f C PT4=%.2f C faults=%u,%u seq=%u",
                 read_be_signed16(d)/100.0f, read_be_signed16(d+2)/100.0f, d[4], d[5], read_be16(d+6)); break;
    case S3_ID_DISTANCE_PRESSURE:
        ESP_LOGI(TAG, "S3 | Hall2 raw=%u D0=%u seq=%u", read_be16(d), d[4], read_be16(d+6)); break;
    case S3_ID_STATUS:
        ESP_LOGI(TAG, "S3 | validity=0x%02X seq=%u", d[0], read_be16(d+6)); break;
    }
}

static void decode_slave4(const can_rx_message_t *m)
{
    const uint8_t *d = m->data;
    switch (m->id) {
    case S4_ID_RTDS:
        ESP_LOGI(TAG, "S4 | PT5=%.2f C PT6=%.2f C valid=0x%02X seq=%u",
                 read_be_signed16(d)/100.0f, read_be_signed16(d+2)/100.0f, d[4], read_be16(d+5)); break;
    case S4_ID_HALL:
        ESP_LOGI(TAG, "S4 | pressure=%" PRId32 " Pa valid=%u seq=%u",
                 (int32_t)read_be32(d), d[4]&1, read_be16(d+5)); break;
    }
}


/* ============================================================
 * GENERAL CAN DECODER
 * ============================================================ */

static void process_can_message(
    const can_rx_message_t *message
)
{
    if (!message->extended) {
        monitor_receive(message->id, message->data, message->received_tick);
        if (message->id == 0x601 || message->id == 0x602) return;
    }
    if (message->extended) {
        if (message->data[0] == 0x03) monitor_bms_pack(message->received_tick);
        /* Preserve the TOPBMS group byte and payload. Limit each supported
         * group independently so bursts do not overwhelm the LoRa bridge. */
        static const uint8_t groups[] = {0x03, 0x04, 0x06, 0x07, 0x54};
        static TickType_t last_forward[sizeof(groups)];
        static bool forwarded[sizeof(groups)];
        for (size_t i = 0; i < sizeof(groups); ++i) {
            if (message->data[0] != groups[i]) continue;
            if (forwarded[i] && message->received_tick - last_forward[i] <
                pdMS_TO_TICKS(BMS_FORWARD_INTERVAL_MS)) return;
            esp_err_t err = transmit_frame(BMS_TELEMETRY_ID, message->data);
            if (err == ESP_OK) {
                forwarded[i] = true;
                last_forward[i] = message->received_tick;
                master_tlm_tx_ok++;
                ESP_LOGI(TAG, "BMS group 0x%02X forwarded", groups[i]);
            } else {
                master_tlm_tx_fail++;
                ESP_LOGW(TAG, "BMS group 0x%02X forwarding failed: %s", groups[i], esp_err_to_name(err));
            }
            return;
        }
        return;
    }
    switch (message->id)
    {
        /*
         * Slave 1
         */

        case S1_ID_IMU:
        case S1_ID_GYRO_HALL:
        case S1_ID_TEMP_STATUS:

            slave1_last_rx =
                xTaskGetTickCount();
            slave1_seen = true;

            decode_slave1(message);

            break;


        /*
         * Slave 2
         */

        case S2_ID_ADC:
        case S2_ID_LIDAR:
        case 0x203:
        case 0x204:

            slave2_last_rx =
                xTaskGetTickCount();
            slave2_seen = true;

            decode_slave2(message);

            break;


        /*
         * Slave 3
         */

        case S3_ID_TEMPERATURE:
        case S3_ID_DISTANCE_PRESSURE:
        case S3_ID_STATUS:

            slave3_last_rx =
                xTaskGetTickCount();
            slave3_seen = true;

            decode_slave3(message);

            break;


        /*
         * Slave 4
         */

        case S4_ID_RTDS:
        case S4_ID_HALL:

            slave4_last_rx =
                xTaskGetTickCount();
            slave4_seen = true;

            decode_slave4(message);
            if (message->id == S4_ID_HALL) check_brake_pressure(message);

            break;


        /*
         * Unknown CAN ID
         */

        default:

            ESP_LOGW(
                TAG,
                "UNKNOWN CAN ID: 0x%03lX",
                (unsigned long)message->id
            );

            break;
    }

    /* Decode first, then publish the matching Master telemetry frame. */
    if (master_telemetry_id(message->id) != 0)
        publish_master_telemetry(message);
}


/* ============================================================
 * CAN PROCESSING TASK
 * ============================================================ */

static void can_processing_task(
    void *arg
)
{
    (void)arg;


    can_rx_message_t message;


    while (1)
    {
        /*
         * Wait for a received CAN frame.
         */

        if (
            xQueueReceive(
                can_rx_queue,
                &message,
                pdMS_TO_TICKS(20)
            ) == pdTRUE
        )
        {
            process_can_message(
                &message
            );
        }
        monitor_tick(xTaskGetTickCount());
    }
}


/* ============================================================
 * MASTER STATUS TASK
 *
 * This is only monitoring for now.
 *
 * Timeout:
 * 2 seconds without receiving any
 * frame from a slave = OFFLINE.
 * ============================================================ */

static void master_status_task(
    void *arg
)
{
    (void)arg;


    const TickType_t timeout =
        pdMS_TO_TICKS(2000);


    while (1)
    {
        TickType_t now =
            xTaskGetTickCount();


        bool slave1_online = slave1_seen &&
            (now - slave1_last_rx) <
            timeout;

        bool slave2_online = slave2_seen &&
            (now - slave2_last_rx) <
            timeout;

        bool slave3_online = slave3_seen &&
            (now - slave3_last_rx) <
            timeout;

        bool slave4_online = slave4_seen &&
            (now - slave4_last_rx) <
            timeout;


        ESP_LOGI(
            TAG,
            "STATUS | S1=%s S2=%s S3=%s S4=%s",
            slave1_online ? "ONLINE" : "OFFLINE",
            slave2_online ? "ONLINE" : "OFFLINE",
            slave3_online ? "ONLINE" : "OFFLINE",
            slave4_online ? "ONLINE" : "OFFLINE"
        );

        ESP_LOGI(TAG, "MASTER TELEMETRY TX | OK=%" PRIu32 " FAIL=%" PRIu32 " RX drops=%" PRIu32,
                 master_tlm_tx_ok, master_tlm_tx_fail, master_rx_drops);

        vTaskDelay(
            pdMS_TO_TICKS(1000)
        );
    }
}


/* ============================================================
 * MAIN
 * ============================================================ */

void app_main(void)
{
    monitor_init(transmit_frame);
    ESP_LOGI(
        TAG,
        "================================================"
    );

    ESP_LOGI(
        TAG,
        "           ESP MULTI SENSOR MASTER"
    );

    ESP_LOGI(
        TAG,
        "================================================"
    );

    ESP_LOGI(
        TAG,
        "CAN bitrate : 250 kbit/s"
    );

    ESP_LOGI(
        TAG,
        "CAN TX      : GPIO 5"
    );

    ESP_LOGI(
        TAG,
        "CAN RX      : GPIO 4"
    );

    ESP_LOGI(
        TAG,
        "Encoding    : BIG-ENDIAN"
    );


    /*
     * Initialize CAN.
     */

    tx_mutex = xSemaphoreCreateMutex();
    if (!tx_mutex || !can_init()) {
        ESP_LOGE(TAG, "CAN DISCONNECTED; Master remains offline until CAN startup is fixed");
        return;
    }


    /*
     * Start CAN processing task.
     */

    if (xTaskCreate(
        can_processing_task,
        "can_processing",
        4096,
        NULL,
        10,
        NULL
    ) != pdPASS) {
        ESP_LOGE(TAG, "CAN processing task unavailable");
        return;
    }


    /*
     * Start Master status task.
     */

    if (xTaskCreate(
        master_status_task,
        "master_status",
        3072,
        NULL,
        5,
        NULL
    ) != pdPASS) ESP_LOGE(TAG, "Master status task unavailable");

    if (xTaskCreate(master_heartbeat_task, "master_heartbeat", 4096, NULL, 5, NULL) != pdPASS)
        ESP_LOGE(TAG, "Master heartbeat task unavailable");

    /* Slave 2 no longer controls a relay; do not transmit relay commands. */


    ESP_LOGI(
        TAG,
        "Master initialized."
    );

    ESP_LOGI(
        TAG,
        "Waiting for Slave 1, Slave 2, Slave 3 and Slave 4..."
    );
}
