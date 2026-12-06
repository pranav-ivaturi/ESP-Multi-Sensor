#include "monitor.h"
#include <stdlib.h>
#include <string.h>
#include "driver/gpio.h"
#include "freertos/task.h"
#include "sdkconfig.h"

enum { REMOTE=1, SDC=2, CLEARANCE=4, LIM_HOT=8, RTD_LOSS=16, HALL=32, IMU=64 };
typedef struct { TickType_t tick; bool valid; } sample_t;
enum { LIDAR1, LIDAR2, HALL1, HALL2, ACCEL, GYRO, SENSOR_COUNT };
static sample_t rtd[6], sensor[SENSOR_COUNT], nodes[4];
static sample_t bms_pack;
static monitor_publish_fn send_frame;
static TickType_t started, last_publish, gate_tick;
static uint8_t faults, events;
static uint16_t request, gate_sequence;
static bool gate_sequence_present, gate_available, gate_requested, gate_on, gate_error, sdc_available;
static uint16_t u16(const uint8_t *p) { return ((uint16_t)p[0] << 8) | p[1]; }
static void put16(uint8_t *p, uint16_t n) { p[0] = n >> 8; p[1] = n; }
static bool fresh(sample_t s, TickType_t now) { return s.valid && now - s.tick < pdMS_TO_TICKS(CONFIG_POD_MAX_SAMPLE_AGE_MS); }
static void set(sample_t *s, bool valid, TickType_t tick) { s->valid = valid; s->tick = tick; }
static void drive(bool on)
{
    if (!gate_available) return;
    if (gpio_set_level(CONFIG_POD_GATE_RELAY_GPIO, on ? CONFIG_POD_GATE_RELAY_ACTIVE_LEVEL : !CONFIG_POD_GATE_RELAY_ACTIVE_LEVEL) != ESP_OK) {
        gate_error = true;
        gate_requested = false;
        gate_on = false;
    } else gate_on = on;
}
static void latch(uint8_t flag)
{
    if (!(faults & flag)) { faults |= flag; ++events; gate_requested = false; drive(false); }
}
static void temperature(unsigned channel, bool valid, int16_t value, TickType_t tick)
{
    set(&rtd[channel], valid, tick);
    if (valid && (CONFIG_POD_LIM_PT100_MASK & (1u << channel)) && value > 12000) latch(LIM_HOT);
}
static void lidar(unsigned channel, bool valid, uint16_t mm, TickType_t tick)
{
    set(&sensor[channel], valid, tick);
    if (valid && CONFIG_POD_LIDAR_CLOSE_MM > 0 && mm <= CONFIG_POD_LIDAR_CLOSE_MM) latch(CLEARANCE);
}
static void vector(unsigned channel, const uint8_t *d, int limit, TickType_t tick)
{
    bool valid = (d[6] & 1) != 0;
    set(&sensor[channel], valid, tick);
    if (valid && limit > 0) for (int i = 0; i < 6; i += 2)
        if (abs((int16_t)u16(d + i)) > limit) latch(IMU);
}
static bool valid_input(int pin)
{
    return GPIO_IS_VALID_GPIO(pin) && pin != 1 && pin != 3 && pin != 4 && pin != 5 &&
           !(pin >= 6 && pin <= 11) && gpio_set_direction(pin, GPIO_MODE_INPUT) == ESP_OK;
}
void monitor_bms_pack(TickType_t tick) { set(&bms_pack, true, tick); }
void monitor_init(monitor_publish_fn publish)
{
    send_frame = publish;
    started = xTaskGetTickCount();
    last_publish = started - pdMS_TO_TICKS(1000);
    if (CONFIG_POD_SDC_GPIO >= 0) {
        sdc_available = valid_input(CONFIG_POD_SDC_GPIO);
        if (!sdc_available) latch(SDC);
    }
#if CONFIG_POD_GATE_RELAY_GPIO >= 0
    int pin = CONFIG_POD_GATE_RELAY_GPIO;
    if (GPIO_IS_VALID_OUTPUT_GPIO(pin) && pin != 0 && pin != 1 && pin != 2 && pin != 3 &&
        pin != 4 && pin != 5 && !(pin >= 6 && pin <= 12) && pin != 15 && pin != CONFIG_POD_SDC_GPIO &&
        gpio_set_level(pin, !CONFIG_POD_GATE_RELAY_ACTIVE_LEVEL) == ESP_OK &&
        gpio_set_direction(pin, GPIO_MODE_OUTPUT) == ESP_OK) gate_available = true;
    else gate_error = true;
#endif
}
void monitor_receive(uint32_t id, const uint8_t d[8], TickType_t tick)
{
    TickType_t now = xTaskGetTickCount();
    if (id == 0x602 && memcmp(d, "GDR1", 4) == 0 && d[6] <= 1 && d[7] == 0) {
        uint16_t seq = u16(d + 4), delta = seq - gate_sequence;
        if (!d[6]) { gate_requested = false; drive(false); }
        if (gate_sequence_present && (delta == 0 || delta >= 0x8000)) return;
        gate_sequence_present = true; gate_sequence = seq;
        if (d[6] && gate_available && !gate_error && !faults &&
            now - started >= pdMS_TO_TICKS(CONFIG_POD_STARTUP_GRACE_MS) &&
            now - tick < pdMS_TO_TICKS(CONFIG_POD_GATE_RELAY_TIMEOUT_MS)) {
            gate_requested = true; gate_tick = tick;
        }
        return;
    }
    if (now - tick >= pdMS_TO_TICKS(CONFIG_POD_MAX_SAMPLE_AGE_MS)) return;
    if (id == 0x601 && memcmp(d, "EST1", 4) == 0 && d[6] == 0 && d[7] == 0 && u16(d + 4)) {
        request = u16(d + 4); latch(REMOTE); return;
    }
    if (id >= 0x100 && id <= 0x102) set(&nodes[0], true, tick);
    else if (id == 0x200 || id == 0x201 || id == 0x203 || id == 0x204) set(&nodes[1], true, tick);
    else if (id >= 0x300 && id <= 0x302) set(&nodes[2], true, tick);
    else if (id >= 0x400 && id <= 0x401) set(&nodes[3], true, tick);
    uint16_t a = u16(d), b = u16(d + 2);
    switch (id) {
    case 0x100: lidar(LIDAR1, a != 0xffff, a, tick); break;
    case 0x102: temperature(0, (d[7] & 4) && d[5] == 0, (int16_t)a, tick); set(&sensor[HALL1], (d[7] & 2) != 0, tick); break;
    case 0x200: temperature(1, (d[6] & 1) && a != 0x8000 && d[4] == 0, (int16_t)a, tick); break;
    case 0x201: lidar(LIDAR2, (d[4] & 1) && a != 0xffff, a, tick); break;
    case 0x203: vector(ACCEL, d, CONFIG_POD_IMU_ACCEL_AXIS_LIMIT, tick); break;
    case 0x204: vector(GYRO, d, CONFIG_POD_IMU_GYRO_AXIS_LIMIT, tick); break;
    case 0x300: temperature(2, a != 0x8000 && d[4] == 0, (int16_t)a, tick); temperature(3, b != 0x8000 && d[5] == 0, (int16_t)b, tick); break;
    case 0x301: set(&sensor[HALL2], a != 0xffff, tick); break;
    case 0x400: temperature(4, (d[4] & 1) && a != 0x8000, (int16_t)a, tick); temperature(5, (d[4] & 2) && b != 0x8000, (int16_t)b, tick); break;
    }
}
void monitor_tick(TickType_t now)
{
    bool grace = now - started >= pdMS_TO_TICKS(CONFIG_POD_STARTUP_GRACE_MS);
    bool sdc_bad = sdc_available && gpio_get_level(CONFIG_POD_SDC_GPIO) != CONFIG_POD_SDC_HEALTHY_LEVEL;
    uint8_t invalid = 0;
    for (unsigned i = 0; i < 6; ++i) if (!fresh(rtd[i], now)) invalid |= 1u << i;
    if (sdc_bad) latch(SDC);
    if (grace) {
        if (invalid & (invalid - 1u)) latch(RTD_LOSS);
        if (!fresh(sensor[HALL1], now) || !fresh(sensor[HALL2], now)) latch(HALL);
        if (!fresh(sensor[ACCEL], now) || !fresh(sensor[GYRO], now)) latch(IMU);
    }
    bool permitted = grace && faults == 0 && gate_available && !gate_error;
    if (!permitted || now - gate_tick >= pdMS_TO_TICKS(CONFIG_POD_GATE_RELAY_TIMEOUT_MS)) gate_requested = false;
    drive(gate_requested && permitted);
    uint8_t status[8] = {2, faults, invalid, 0, 0, 0, 0, events};
    for (unsigned i = 0; i < 4; ++i) if (fresh(nodes[i], now)) status[3] |= 1u << i;
    if (sdc_available) status[3] |= 0x10;
    if (sdc_bad) status[3] |= 0x20;
    if (bms_pack.valid && now - bms_pack.tick < pdMS_TO_TICKS(5000)) status[3] |= 0x40;
    for (unsigned i = 0; i < SENSOR_COUNT; ++i) if (fresh(sensor[i], now)) status[4] |= 1u << i;
    if (grace) status[4] |= 0x80;
    put16(status + 5, request);
    uint8_t gate[8] = {'G','D','S','1',0,0,0,0};
    put16(gate + 4, gate_sequence);
    gate[6] = (gate_available ? 1 : 0) | (gate_on ? 2 : 0) | (gate_requested ? 4 : 0) |
              (!permitted ? 8 : 0) | (gate_error ? 16 : 0) | (gate_sequence_present ? 32 : 0);
    static uint8_t previous[8], previous_gate[8];
    bool periodic = now - last_publish >= pdMS_TO_TICKS(1000);
    if (periodic || memcmp(status, previous, 8)) { if (send_frame(0x512, status) == ESP_OK) memcpy(previous, status, 8); }
    if (periodic || memcmp(gate, previous_gate, 8)) { if (send_frame(0x513, gate) == ESP_OK) memcpy(previous_gate, gate, 8); }
    if (periodic) last_publish = now;
}
