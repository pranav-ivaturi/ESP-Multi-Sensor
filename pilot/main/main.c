#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdlib.h>
#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_err.h"

#define LORA_UART UART_NUM_2
#define LORA_TX_GPIO GPIO_NUM_17
#define LORA_RX_GPIO GPIO_NUM_16
#define LORA_BAUD 9600
#define LORA_LINE_MAX 512
#define MAX_FRAMES 4
#define POD_ADDRESS 1
#define TLM_ID_MIN 0x500
#define TLM_ID_MAX 0x50C
#define BMS_TELEMETRY_ID 0x510
#define RELAY_HEARTBEAT_MS 250
#define GUI_COMMAND_TIMEOUT_MS 1000
#define TELEMETRY_TIMEOUT_MS 5000

static uint32_t packets_received, packets_lost, bad_crc, malformed, duplicate_old;
static uint32_t last_seq;
static bool have_seq;
static TickType_t last_packet_tick;
static TickType_t last_data_tick;
static bool telemetry_connected;
static bool telemetry_seen;
static bool master_status_known, master_connected;
static int64_t rssi_sum, snr_sum;
static uint32_t radio_samples;
static volatile bool gui_relay_requested;
static volatile TickType_t gui_relay_last_command;
static uint16_t gui_relay_sequence;
static volatile bool relay_bridge_ready;
static volatile TickType_t gate_status_tick;
static volatile uint16_t pending_stop;
static volatile bool force_relay_off;
static portMUX_TYPE control_lock = portMUX_INITIALIZER_UNLOCKED;

static uint16_t crc16_ccitt_false(const uint8_t *p, size_t n)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < n; ++i) {
        crc ^= (uint16_t)p[i] << 8;
        for (int b = 0; b < 8; ++b)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

static bool parse_u32(const char *s, int base, uint32_t *v)
{
    if (!s || !*s) return false;
    char *e = NULL;
    unsigned long x = strtoul(s, &e, base);
    if (e == s || *e || x > UINT32_MAX) return false;
    *v = (uint32_t)x;
    return true;
}

static bool parse_hex(const char *s, uint8_t *out, size_t n)
{
    if (!s || strlen(s) != 2 * n) return false;
    for (size_t i = 0; i < n; ++i) {
        char b[3] = {s[2 * i], s[2 * i + 1], 0};
        char *e = NULL;
        unsigned long x = strtoul(b, &e, 16);
        if (e == b || *e || x > 255) return false;
        out[i] = (uint8_t)x;
    }
    return true;
}

static uint16_t be16u(const uint8_t *d)
{
    return (uint16_t)(((uint16_t)d[0] << 8) | d[1]);
}
static int16_t be16s(const uint8_t *d) { return (int16_t)be16u(d); }
static uint32_t be32u(const uint8_t *d)
{
    return ((uint32_t)d[0] << 24) | ((uint32_t)d[1] << 16) |
           ((uint32_t)d[2] << 8) | (uint32_t)d[3];
}

static void send_relay_keepalive(bool requested, uint16_t sequence)
{
    char payload[48];
    int used = snprintf(payload, sizeof(payload), "LC1,%u,%u", sequence, requested ? 1 : 0);
    if (used <= 0 || used >= (int)sizeof(payload)) return;
    uint16_t crc = crc16_ccitt_false((const uint8_t *)payload, (size_t)used);
    int len = snprintf(payload + used, sizeof(payload) - (size_t)used, "*%04X", crc);
    if (len <= 0 || len >= (int)(sizeof(payload) - (size_t)used)) return;
    char command[80];
    int command_len = snprintf(command, sizeof(command), "AT+SEND=%d,%u,%s\r\n",
                               POD_ADDRESS, (unsigned)strlen(payload), payload);
    if (command_len > 0 && command_len < (int)sizeof(command))
        (void)uart_write_bytes(LORA_UART, command, command_len);
}

/* GUI input on USB serial: RELAY,1 or RELAY,0. GUI must keep sending at least once/second. */
static void gui_relay_command_task(void *arg)
{
    (void)arg;
    char line[32];
    while (fgets(line, sizeof(line), stdin) != NULL) {
        if (strncmp(line, "STOP,", 5) == 0) {
            char *end = NULL;
            unsigned long number = strtoul(line + 5, &end, 10);
            if (number > 0 && number <= UINT16_MAX && (*end == '\n' || (*end == '\r' && end[1] == '\n'))) {
                pending_stop = (uint16_t)number;
                printf("{\"type\":\"stop_command\",\"request\":%lu,\"queued\":true}\n", number);
            } else printf("{\"type\":\"stop_command\",\"queued\":false}\n");
            continue;
        }
        if (strcmp(line, "RELAY,0\n") == 0 || strcmp(line, "RELAY,OFF\n") == 0) {
            gui_relay_requested = false;
            gui_relay_last_command = xTaskGetTickCount();
            force_relay_off = true;
            printf("{\"type\":\"relay_command\",\"accepted\":true,\"requested_on\":false}\n");
            continue;
        }
        if (!relay_bridge_ready) {
            printf("{\"type\":\"relay_command\",\"accepted\":false,\"reason\":\"relay_bridge_unavailable\"}\n");
            continue;
        }
        if (strcmp(line, "RELAY,1\n") == 0 || strcmp(line, "RELAY,ON\n") == 0) {
            gui_relay_requested = true;
            gui_relay_last_command = xTaskGetTickCount();
            printf("{\"type\":\"relay_command\",\"accepted\":true,\"requested_on\":true}\n");
        } else {
            printf("{\"type\":\"relay_command\",\"accepted\":false}\n");
        }
    }
}

static void relay_keepalive_task(void *arg)
{
    (void)arg;
    while (1) {
        TickType_t now = xTaskGetTickCount();
        bool fresh = gui_relay_last_command != 0 &&
            (now - gui_relay_last_command) <= pdMS_TO_TICKS(GUI_COMMAND_TIMEOUT_MS);
        bool bridge_fresh = relay_bridge_ready && (now - gate_status_tick) < pdMS_TO_TICKS(5000);
        bool requested = fresh && bridge_fresh && gui_relay_requested && !force_relay_off;
        if (!fresh && gui_relay_requested) {
            gui_relay_requested = false;
            printf("{\"type\":\"relay_command\",\"accepted\":false,\"reason\":\"gui_timeout\"}\n");
        }
        uint16_t stop = pending_stop;
        if (stop) {
            char payload[48], command[80];
            int used = snprintf(payload, sizeof(payload), "LE1,%u", stop);
            if (used > 0 && used < (int)sizeof(payload)) {
                uint16_t crc = crc16_ccitt_false((const uint8_t *)payload, (size_t)used);
                int extra = snprintf(payload + used, sizeof(payload) - (size_t)used, "*%04X", crc);
                if (extra > 0 && extra < (int)(sizeof(payload) - (size_t)used)) {
                    int n = snprintf(command, sizeof(command), "AT+SEND=%d,%u,%s\r\n", POD_ADDRESS, (unsigned)strlen(payload), payload);
                    if (n > 0 && n < (int)sizeof(command)) (void)uart_write_bytes(LORA_UART, command, n);
                }
            }
        } else if (bridge_fresh || force_relay_off) {
            portENTER_CRITICAL(&control_lock);
            uint16_t sequence = ++gui_relay_sequence;
            portEXIT_CRITICAL(&control_lock);
            send_relay_keepalive(requested, sequence);
            force_relay_off = false;
        }
        vTaskDelay(pdMS_TO_TICKS(RELAY_HEARTBEAT_MS));
    }
}

static bool uart_init(void)
{
    const uart_config_t c = {
        .baud_rate = LORA_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t err = uart_driver_install(LORA_UART, 4096, 2048, 0, NULL, 0);
    if (err == ESP_OK) err = uart_param_config(LORA_UART, &c);
    if (err == ESP_OK) err = uart_set_pin(LORA_UART, LORA_TX_GPIO, LORA_RX_GPIO,
                                          UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) { printf("{\"type\":\"status\",\"lora\":\"DISCONNECTED\"}\n"); return false; }
    return true;
}

static void emit_raw_can(uint32_t id, uint8_t len, const uint8_t data[8])
{
    printf("{\"type\":\"can_frame\",\"id\":\"0x%03" PRIX32 "\",\"length\":%u,\"data\":\"",
           id, len);
    for (uint8_t i = 0; i < len; ++i) printf("%02X", data[i]);
    printf("\"}\n");
}

/* Decode the Master's 0x500-0x50A telemetry map. Multi-byte values are BIG-ENDIAN. */
static void emit_sensor_json(uint32_t id, const uint8_t d[8])
{
    switch (id) {
    case 0x500:
        printf("{\"type\":\"sensor\",\"sensor\":\"lidar1\",\"distance_mm\":%u,\"valid\":%s,\"sequence\":%u}\n",
               be16u(d), be16u(d) != 0xffff ? "true" : "false", be16u(d+6)); break;
    case 0x501:
        printf("{\"type\":\"sensor\",\"sensor\":\"hall1\",\"raw\":%u}\n", be16u(d+6)); break;
    case 0x502:
        printf("{\"type\":\"sensor\",\"sensor\":\"slave1_status\",\"pt1_c\":%.2f,\"hall_d0\":%u,\"fault\":%u,\"status\":%u}\n",
               be16s(d)/100.0, d[4], d[5], d[7]); break;
    case 0x503:
        printf("{\"type\":\"sensor\",\"sensor\":\"pt100_2\",\"temperature_c\":%.2f,\"valid\":%s,\"fault\":%u,\"sequence\":%u}\n",
               be16s(d)/100.0, (d[6]&1) ? "true" : "false", d[4], d[7]); break;
    case 0x504:
        printf("{\"type\":\"sensor\",\"sensor\":\"slave3_temperatures\",\"pt3_c\":%.2f,\"pt3_valid\":%s,\"pt4_c\":%.2f,\"pt4_valid\":%s,\"fault3\":%u,\"fault4\":%u,\"sequence\":%u}\n",
               be16s(d)/100.0, be16u(d) != 0x8000 ? "true" : "false",
               be16s(d+2)/100.0, be16u(d+2) != 0x8000 ? "true" : "false",
               d[4], d[5], be16u(d+6)); break;
    case 0x505:
        printf("{\"type\":\"sensor\",\"sensor\":\"hall2\",\"raw\":%u,\"valid\":%s,\"d0\":%u,\"sequence\":%u}\n",
               be16u(d), be16u(d) != 0xffff ? "true" : "false", d[4], be16u(d+6)); break;
    case 0x506:
        printf("{\"type\":\"sensor\",\"sensor\":\"slave3_status\",\"status\":%u,\"simulation_flags\":%u,\"sequence\":%u}\n", d[0], d[1], be16u(d+6)); break;
    case 0x507:
        printf("{\"type\":\"sensor\",\"sensor\":\"slave4_rtd\",\"pt5_c\":%.2f,\"pt6_c\":%.2f,\"status\":%u,\"sequence\":%u}\n",
               be16s(d)/100.0, be16s(d+2)/100.0, d[4], be16u(d+5)); break;
    case 0x508:
        if (d[4] & 1)
            printf("{\"type\":\"sensor\",\"sensor\":\"pressure\",\"pressure_bar\":%.5f,\"pressure_pa\":%" PRId32 ",\"valid\":true,\"sequence\":%u}\n",
                   (int32_t)be32u(d) / 100000.0, (int32_t)be32u(d), be16u(d+5));
        else
            printf("{\"type\":\"sensor\",\"sensor\":\"pressure\",\"pressure_bar\":null,\"pressure_pa\":%" PRId32 ",\"valid\":false,\"sequence\":%u}\n",
                   (int32_t)be32u(d), be16u(d+5));
        break;
    case 0x509:
        printf("{\"type\":\"sensor\",\"sensor\":\"lidar2\",\"distance_mm\":%u,\"valid\":%s,\"sequence\":%u}\n",
               be16u(d), (d[4]&1) ? "true" : "false", be16u(d+6)); break;
    case 0x50A:
        printf("{\"type\":\"relay_status\",\"can_id\":\"0x50A\",\"requested_on\":%s,\"output_on\":%s,\"feedback_closed\":%s,\"command_fresh\":%s,\"faults\":%u,\"sequence\":%u,\"command_age_ms\":%u}\n",
               (d[0]&1) ? "true" : "false", (d[0]&2) ? "true" : "false",
               (d[0]&4) ? "true" : "false", (d[0]&16) ? "true" : "false",
               d[1], be16u(d+2), be16u(d+4)); break;
    case 0x50B:
    case 0x50C:
        printf("{\"type\":\"sensor\",\"sensor\":\"%s\",\"x_raw\":%d,\"y_raw\":%d,\"z_raw\":%d,\"valid\":%s,\"sequence\":%u}\n",
               id == 0x50B ? "imu_accel" : "imu_gyro", be16s(d), be16s(d+2), be16s(d+4),
               (d[6]&1) ? "true" : "false", d[7]); break;
    case 0x50E:
        if (memcmp(d, "BRK\1\1\0\0\0", 8) == 0)
            printf("{\"type\":\"brake_event\",\"event\":\"pressure_drop_detected\",\"message\":\"Brakes applied (pressure drop detected)\"}\n");
        break;
    case BMS_TELEMETRY_ID:
        /* Keep all bytes and group identification; scaling remains unverified. */
        printf("{\"type\":\"bms\",\"group\":%u,\"data\":\"", d[0]);
        for (unsigned i = 0; i < 8; ++i) printf("%02X", d[i]);
        printf("\"}\n");
        break;
    case 0x512:
        if (d[0] == 2) {
            printf("{\"type\":\"master_monitor\",\"version\":%u,\"faults\":%u,\"invalid_pt100\":%u,\"node_flags\":%u,\"sensor_flags\":%u,\"stop_request\":%u,\"event_sequence\":%u}\n",
                   d[0], d[1], d[2], d[3], d[4], be16u(d + 5), d[7]);
            if ((d[1] & 1) && pending_stop == be16u(d + 5)) pending_stop = 0;
        }
        break;
    case 0x513:
        if (memcmp(d, "GDS1", 4) == 0 && d[7] == 0) {
            portENTER_CRITICAL(&control_lock);
            uint16_t received = be16u(d + 4), delta = received - gui_relay_sequence;
            if (!relay_bridge_ready || ((d[6] & 32) && delta && delta < 0x8000)) gui_relay_sequence = received;
            gate_status_tick = xTaskGetTickCount();
            relay_bridge_ready = true;
            portEXIT_CRITICAL(&control_lock);
            printf("{\"type\":\"gate_relay_status\",\"sequence\":%u,\"flags\":%u}\n", be16u(d + 4), d[6]);
        }
        break;
    default: break;
    }
}

static void emit_stats(void)
{
    uint32_t total = packets_received + packets_lost;
    double rp = total ? 100.0 * (double)packets_received / total : 0.0;
    double lp = total ? 100.0 * (double)packets_lost / total : 0.0;
    double ar = radio_samples ? (double)rssi_sum / radio_samples : 0.0;
    double as = radio_samples ? (double)snr_sum / radio_samples : 0.0;
    printf("{\"type\":\"link_stats\",\"packets_received\":%" PRIu32
           ",\"packets_lost\":%" PRIu32 ",\"received_pct\":%.2f,\"lost_pct\":%.2f"
           ",\"avg_rssi\":%.2f,\"avg_snr\":%.2f,\"bad_crc\":%" PRIu32
           ",\"malformed_packets\":%" PRIu32 ",\"duplicate_or_old\":%" PRIu32 "}\n",
           packets_received, packets_lost, rp, lp, ar, as, bad_crc, malformed, duplicate_old);
}

static void mark_telemetry_received(void)
{
    last_packet_tick = xTaskGetTickCount();
    telemetry_seen = true;
    if (!telemetry_connected) {
        telemetry_connected = true;
        printf("{\"type\":\"link_status\",\"link\":\"telemetry\",\"connected\":true}\n");
    }
}

static void process_payload(char *p, int rssi, int snr)
{
    char *star = strrchr(p, '*');
    if (!star || strlen(star + 1) != 4) { bad_crc++; return; }
    uint32_t given;
    if (!parse_u32(star + 1, 16, &given)) { bad_crc++; return; }
    uint16_t calc = crc16_ccitt_false((const uint8_t *)p, (size_t)(star - p));
    if (calc != (uint16_t)given) { bad_crc++; return; }
    *star = '\0';

    if (strcmp(p, "LS1,0") == 0 || strcmp(p, "LS1,1") == 0) {
        bool connected = p[4] == '1';
        mark_telemetry_received();
        if (!master_status_known || connected != master_connected) {
            master_status_known = true;
            master_connected = connected;
            printf("{\"type\":\"link_status\",\"link\":\"master_telemetry\",\"connected\":%s,\"message\":\"%s\"}\n",
                   connected ? "true" : "false",
                   connected ? "Connected" : "Connection loss between Master and Telemetry");
        }
        return;
    }

    if (strncmp(p, "LM1,", 4) != 0) { malformed++; return; }
    char *save = NULL;
    (void)strtok_r(p, ",", &save);
    uint32_t seq, count;
    if (!parse_u32(strtok_r(NULL, ",", &save), 10, &seq) ||
        !parse_u32(strtok_r(NULL, ",", &save), 10, &count) ||
        count == 0 || count > MAX_FRAMES) { malformed++; return; }

    uint32_t ids[MAX_FRAMES];
    uint8_t lens[MAX_FRAMES], data[MAX_FRAMES][8];
    for (uint32_t i = 0; i < count; ++i) {
        uint32_t x;
        if (!parse_u32(strtok_r(NULL, ",", &save), 16, &x) ||
            !((x >= TLM_ID_MIN && x <= TLM_ID_MAX) || x == 0x50E || x == BMS_TELEMETRY_ID || x == 0x512 || x == 0x513)) { malformed++; return; }
        ids[i] = x;
        if (!parse_u32(strtok_r(NULL, ",", &save), 10, &x) || x != 8) { malformed++; return; }
        lens[i] = (uint8_t)x;
        if (!parse_hex(strtok_r(NULL, ",", &save), data[i], lens[i])) { malformed++; return; }
    }
    if (strtok_r(NULL, ",", &save) != NULL) { malformed++; return; }

    if (have_seq) {
        uint32_t delta = seq - last_seq;
        if (delta == 0 || delta >= 0x80000000u) {
            if ((xTaskGetTickCount() - last_data_tick) <= pdMS_TO_TICKS(5000)) {
                duplicate_old++;
                return;
            }
            printf("{\"type\":\"link_status\",\"event\":\"sequence_resynchronized\"}\n");
        } else if (delta > 1) packets_lost += delta - 1;
    }
    have_seq = true;
    last_seq = seq;
    last_data_tick = xTaskGetTickCount();
    mark_telemetry_received();
    packets_received++;
    rssi_sum += rssi;
    snr_sum += snr;
    radio_samples++;

    for (uint32_t i = 0; i < count; ++i) {
        emit_raw_can(ids[i], lens[i], data[i]);
        emit_sensor_json(ids[i], data[i]);
    }
    emit_stats();
}

static void process_module_line(char *line)
{
    if (strncmp(line, "+RCV=", 5) != 0) return;
    char *src = line + 5;
    char *c1 = strchr(src, ',');
    if (!c1) { malformed++; return; }
    *c1 = '\0';
    uint32_t source;
    if (!parse_u32(src, 10, &source) || source != POD_ADDRESS) return;

    char *lenstr = c1 + 1;
    char *c2 = strchr(lenstr, ',');
    if (!c2) { malformed++; return; }
    *c2 = '\0';
    uint32_t declared;
    if (!parse_u32(lenstr, 10, &declared)) { malformed++; return; }

    char *payload = c2 + 1;
    char *csnr = strrchr(payload, ',');
    if (!csnr) { malformed++; return; }
    *csnr = '\0';
    char *snrstr = csnr + 1;
    char *crssi = strrchr(payload, ',');
    if (!crssi) { malformed++; return; }
    *crssi = '\0';
    char *rssistr = crssi + 1;

    char *e = NULL;
    long rssi = strtol(rssistr, &e, 10);
    if (e == rssistr || *e || rssi < -200 || rssi > 100) { malformed++; return; }
    long snr = strtol(snrstr, &e, 10);
    if (e == snrstr || *e || snr < -100 || snr > 100) { malformed++; return; }
    if (declared != strlen(payload)) { malformed++; return; }
    process_payload(payload, (int)rssi, (int)snr);
}

static void receive_task(void *arg)
{
    (void)arg;
    char line[LORA_LINE_MAX];
    size_t used = 0;
    uint8_t ch;
    TickType_t started = xTaskGetTickCount();
    bool initial_timeout_reported = false;
    while (1) {
        int got = uart_read_bytes(LORA_UART, &ch, 1, pdMS_TO_TICKS(100));
        TickType_t now = xTaskGetTickCount();
        if (telemetry_connected && (now - last_packet_tick) >= pdMS_TO_TICKS(TELEMETRY_TIMEOUT_MS)) {
            telemetry_connected = false;
            master_status_known = false;
            printf("{\"type\":\"link_status\",\"link\":\"telemetry\",\"connected\":false,\"message\":\"Connection Lost\"}\n");
        } else if (!telemetry_seen && !initial_timeout_reported &&
                   (now - started) >= pdMS_TO_TICKS(TELEMETRY_TIMEOUT_MS)) {
            printf("{\"type\":\"link_status\",\"link\":\"telemetry\",\"connected\":false,\"message\":\"Connection Lost\"}\n");
            initial_timeout_reported = true;
        }
        if (got <= 0) continue;
        if (ch == '\r') continue;
        if (ch == '\n') {
            line[used] = '\0';
            if (used) process_module_line(line);
            used = 0;
        } else if (used < sizeof(line) - 1) {
            line[used++] = (char)ch;
        } else {
            malformed++;
            used = 0;
        }
    }
}

void app_main(void)
{
    if (!uart_init()) return;
    printf("{\"type\":\"boot\",\"device\":\"LoopMIT Pilot telemetry receiver\"}\n");
    printf("{\"type\":\"info\",\"message\":\"JSON on USB serial; Pilot RYLR993 address=2; expected pod source=1\"}\n");
    if (xTaskCreate(receive_task, "lora_rx", 6144, NULL, 8, NULL) != pdPASS)
        printf("{\"type\":\"status\",\"lora\":\"DISCONNECTED\",\"reason\":\"rx_task\"}\n");
    relay_bridge_ready = false;
    if (xTaskCreate(gui_relay_command_task, "gui_relay", 4096, NULL, 8, NULL) != pdPASS)
        printf("{\"type\":\"status\",\"relay_bridge\":\"DISCONNECTED\",\"reason\":\"task\"}\n");
    if (xTaskCreate(relay_keepalive_task, "control_tx", 4096, NULL, 8, NULL) != pdPASS)
        printf("{\"type\":\"status\",\"relay_bridge\":\"DISCONNECTED\",\"reason\":\"tx_task\"}\n");
}
