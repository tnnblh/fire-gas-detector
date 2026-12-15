/* ======================================================================
 * Smart Fire & Gas Detection System - Wokwi simulation build
 * OBE/IBM 5043 Advanced Embedded Systems - Project (Sep 2026)
 *
 * Same task design as the real ESP-IDF + RainMaker firmware, so I can test
 * the whole FreeRTOS side without the board. What's different in the sim:
 *   - RainMaker cloud, Alexa/Google and OTA can't run inside Wokwi, so the
 *     "cloud" side is simulated: reports and push alerts are printed in the
 *     serial monitor, and app/voice/OTA commands are typed into it.
 *   - Wi-Fi is real though: it connects to the Wokwi-GUEST hotspot.
 *   - MQ-2 doesn't exist in Wokwi, so a potentiometer stands in for it
 *     (turn it up = more smoke/gas).
 *   - Wi-Fi button on GPIO0 and buzzer on GPIO1 (GPIO20/21 on the real
 *     board) because GPIO20/21 carry the simulator's serial monitor.
 *
 * Serial commands (type in the serial monitor, press Enter):
 *   fan on | fan off          - RainMaker app switch
 *   temp limit 50             - change the heat limit (C)
 *   gas limit 200             - change the smoke/gas limit (0-500)
 *   mute | unmute             - mute the buzzer
 *   buzzer test               - beep once
 *   alexa is it safe          - "Alexa, is it safe?" (status check)
 *   hey google turn on fan    - exhaust fan by voice (also "...turn off fan")
 *   alexa help                - emergency alert by voice
 *   ota                       - pretend a new firmware is pushed
 *   status                    - print everything
 *
 * Tasks:
 *   sensor  (Task 1) -> g_sample_q -> cloud (Task 2)
 *   sensor  -> g_alert_q  -> notify (Task 3) -> buzzer, LED, push
 *   serial/voice/BOOT -> g_ctrl_q -> control (Task 4) -> fan LED
 *   ota cmd -> g_ota_q -> ota (Task 5) -> OLED progress
 *   Wi-Fi events -> g_sys_events -> connectivity (recovery, non-blocking)
 * ====================================================================== */
#include <WiFi.h>
#include <string.h>
#include <stdio.h>
#include <ctype.h>
#include <stdarg.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/event_groups.h"

/* ---------- Pins (Wokwi ESP32-C3 DevKitM-1) ---------- */
#define PIN_FAN          GPIO_NUM_3
#define PIN_ALARM_LED    GPIO_NUM_5
#define PIN_MQ2_ADC      4               /* potentiometer = MQ-2 AO */
#define PIN_I2C_SDA      GPIO_NUM_6
#define PIN_I2C_SCL      GPIO_NUM_7
#define PIN_BTN_WIFI     GPIO_NUM_0      /* real board: GPIO20 */
#define PIN_BUZZER       GPIO_NUM_1      /* real board: GPIO21 */
#define PIN_DHT22        GPIO_NUM_10
#define PIN_BTN_LOCAL    GPIO_NUM_9      /* BOOT button */

/* ---------- Timing / limits ---------- */
#define SENSOR_PERIOD_MS     2000
#define CLOUD_REPORT_MIN_MS  5000
#define ALERT_COOLDOWN_MS    15000   /* 60 s on the real board, shorter for the demo */
#define BUZZER_ALERT_MS      1500
#define MQ_WARMUP_MS         5000    /* 60 s on the real board */
#define LONG_PRESS_MS        5000
#define DEBOUNCE_MS          50
#define DEF_TEMP_LIMIT_C     50.0f   /* heat from a fire */
#define DEF_GAS_LIMIT        200     /* 0-500 smoke/gas index */
#define HYSTERESIS_TEMP_C    1.0f
#define HYSTERESIS_GAS       20
#define WIFI_SSID            "Wokwi-GUEST"
#define WIFI_PASS            ""

#define PRIO_CONNECTIVITY 6
#define PRIO_BUTTON       6
#define PRIO_CONTROL      5
#define PRIO_NOTIFY       4
#define PRIO_SENSOR       4
#define PRIO_CLOUD        3
#define PRIO_OTA          3
#define PRIO_CONSOLE      2
#define PRIO_DISPLAY      2

/* ---------- Data ---------- */
typedef struct {
    float    temperature_c;
    float    humidity_pct;
    int      gas_index;
    int      gas_mv;
    bool     dht_ok;
    uint32_t sample_no;
} sample_t;

typedef enum { CMD_FAN, CMD_BUZZER_TEST, CMD_TEMP_LIMIT, CMD_GAS_LIMIT, CMD_ALARM_MUTE, CMD_VOICE_QUERY, CMD_VOICE_HELP } cmd_type_t;
typedef enum { SRC_APP, SRC_VOICE, SRC_LOCAL_BUTTON } cmd_src_t;
typedef struct { cmd_type_t type; cmd_src_t src; float value; } ctrl_cmd_t;

typedef enum { ALERT_HIGH_TEMP, ALERT_GAS, ALERT_FIRE, ALERT_TEMP_OK, ALERT_GAS_OK, ALERT_SOS, ALERT_COUNT } alert_type_t;
typedef struct { alert_type_t type; float value; } alert_t;

#define EVT_WIFI_UP      (1 << 0)
#define EVT_WIFI_DOWN    (1 << 1)
#define EVT_CLOUD_UP     (1 << 2)
#define EVT_REHANDSHAKE  (1 << 3)
#define EVT_REPROVISION  (1 << 4)
#define EVT_MQ_READY     (1 << 5)

typedef struct {
    sample_t last;
    bool     fan_on;
    bool     alarm_muted;
    bool     temp_alarm;
    bool     gas_alarm;
    bool     fan_auto;       /* fan switched on by the gas alarm, not the user */
    float    temp_limit;
    int      gas_limit;
    char     ota_status[22];
    char     fw_version[12];
} sys_state_t;

static QueueHandle_t      g_sample_q, g_ctrl_q, g_alert_q, g_ota_q;
static EventGroupHandle_t g_sys_events;
static SemaphoreHandle_t  g_state_mutex, g_print_mutex, g_oled_mutex;
static sys_state_t        g_state;
static TaskHandle_t       s_buzzer_task, s_button_task;

/* printf from several tasks gets mixed up, so everything goes through this */
static void say(const char *tag, const char *fmt, ...)
{
    char buf[200];
    va_list ap; va_start(ap, fmt); vsnprintf(buf, sizeof(buf), fmt, ap); va_end(ap);
    xSemaphoreTake(g_print_mutex, portMAX_DELAY);
    printf("[%7lu] %-8s %s\n", (unsigned long)(xTaskGetTickCount() * portTICK_PERIOD_MS), tag, buf);
    xSemaphoreGive(g_print_mutex);
}

/* ---------- small GPIO helpers ---------- */
static bool s_isr_installed = false;
static void out_init(gpio_num_t pin)
{
    gpio_config_t c = {};
    c.pin_bit_mask = 1ULL << pin; c.mode = GPIO_MODE_OUTPUT;
    gpio_config(&c); gpio_set_level(pin, 0);
}
static void btn_init(gpio_num_t pin, gpio_isr_t isr)
{
    gpio_config_t c = {};
    c.pin_bit_mask = 1ULL << pin; c.mode = GPIO_MODE_INPUT;
    c.pull_up_en = GPIO_PULLUP_ENABLE; c.intr_type = GPIO_INTR_ANYEDGE;
    gpio_config(&c);
    if (!s_isr_installed) { gpio_install_isr_service(0); s_isr_installed = true; }
    gpio_isr_handler_add(pin, isr, (void *)(intptr_t)pin);
}

/* ===== OLED driver ===== */
/*
 * oled.h - minimal SSD1306 128x64 I2C text driver (6x8 font, 21 x 8 chars)
 * NOT thread-safe by design: each question protects it with its own mutex
 * when more than one task writes, as required by the brief.
 */
#include "esp_err.h"

#define OLED_I2C_ADDR     0x3C
#define OLED_COLS         21
#define OLED_LINES        8
/* 1 = also echo every OLED line to the PC terminal (handy if the OLED
 *     is not connected; the brief allows terminal output instead). */
#ifndef OLED_MIRROR_CONSOLE
#define OLED_MIRROR_CONSOLE 0
#endif

esp_err_t oled_init(void);
void oled_clear(void);
/* Print text on one line (0..7), padded/truncated to 21 chars */
void oled_print_line(int line, const char *text);
/* Print text starting at a line, wrapping over at most max_lines lines */
void oled_print_wrapped(int line, const char *text, int max_lines);
/* oled.c - SSD1306 128x64 over I2C (legacy driver API, ESP-IDF v5.x) */
#include <stdio.h>
#include <string.h>
#include "driver/i2c.h"
#include "esp_log.h"

#define OLED_I2C_PORT   I2C_NUM_0
#define OLED_I2C_HZ     400000
#define OLED_TIMEOUT    pdMS_TO_TICKS(50)
#define CTRL_CMD        0x00
#define CTRL_DATA       0x40

static const char *TAG = "oled";
static bool s_ok = false;

/* 5x7 ASCII font, characters 0x20..0x7E (column-major, LSB = top) */
static const uint8_t FONT5X7[95][5] = {
{0x00,0x00,0x00,0x00,0x00},{0x00,0x00,0x5F,0x00,0x00},{0x00,0x07,0x00,0x07,0x00},{0x14,0x7F,0x14,0x7F,0x14},
{0x24,0x2A,0x7F,0x2A,0x12},{0x23,0x13,0x08,0x64,0x62},{0x36,0x49,0x56,0x20,0x50},{0x00,0x00,0x07,0x00,0x00},
{0x00,0x1C,0x22,0x41,0x00},{0x00,0x41,0x22,0x1C,0x00},{0x2A,0x1C,0x7F,0x1C,0x2A},{0x08,0x08,0x3E,0x08,0x08},
{0x00,0x50,0x30,0x00,0x00},{0x08,0x08,0x08,0x08,0x08},{0x00,0x60,0x60,0x00,0x00},{0x20,0x10,0x08,0x04,0x02},
{0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},{0x42,0x61,0x51,0x49,0x46},{0x22,0x41,0x49,0x49,0x36},
{0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},{0x3C,0x4A,0x49,0x49,0x31},{0x41,0x21,0x11,0x09,0x07},
{0x36,0x49,0x49,0x49,0x36},{0x46,0x49,0x49,0x29,0x1E},{0x00,0x36,0x36,0x00,0x00},{0x00,0x56,0x36,0x00,0x00},
{0x08,0x14,0x22,0x41,0x00},{0x14,0x14,0x14,0x14,0x14},{0x00,0x41,0x22,0x14,0x08},{0x02,0x01,0x59,0x09,0x06},
{0x3E,0x41,0x5D,0x59,0x4E},{0x7C,0x12,0x11,0x12,0x7C},{0x7F,0x49,0x49,0x49,0x36},{0x3E,0x41,0x41,0x41,0x22},
{0x7F,0x41,0x41,0x41,0x3E},{0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x09,0x01},{0x3E,0x41,0x41,0x51,0x73},
{0x7F,0x08,0x08,0x08,0x7F},{0x00,0x41,0x7F,0x41,0x00},{0x20,0x40,0x41,0x3F,0x01},{0x7F,0x08,0x14,0x22,0x41},
{0x7F,0x40,0x40,0x40,0x40},{0x7F,0x02,0x1C,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},{0x3E,0x41,0x41,0x41,0x3E},
{0x7F,0x09,0x09,0x09,0x06},{0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},{0x26,0x49,0x49,0x49,0x32},
{0x03,0x01,0x7F,0x01,0x03},{0x3F,0x40,0x40,0x40,0x3F},{0x1F,0x20,0x40,0x20,0x1F},{0x3F,0x40,0x38,0x40,0x3F},
{0x63,0x14,0x08,0x14,0x63},{0x03,0x04,0x78,0x04,0x03},{0x61,0x59,0x49,0x4D,0x43},{0x00,0x7F,0x41,0x41,0x41},
{0x02,0x04,0x08,0x10,0x20},{0x00,0x41,0x41,0x41,0x7F},{0x04,0x02,0x01,0x02,0x04},{0x40,0x40,0x40,0x40,0x40},
{0x00,0x01,0x02,0x04,0x00},{0x20,0x54,0x54,0x78,0x40},{0x7F,0x28,0x44,0x44,0x38},{0x38,0x44,0x44,0x44,0x28},
{0x38,0x44,0x44,0x28,0x7F},{0x38,0x54,0x54,0x54,0x18},{0x00,0x08,0x7E,0x09,0x02},{0x18,0xA4,0xA4,0x9C,0x78},
{0x7F,0x08,0x04,0x04,0x78},{0x00,0x44,0x7D,0x40,0x00},{0x20,0x40,0x40,0x3D,0x00},{0x7F,0x10,0x28,0x44,0x00},
{0x00,0x41,0x7F,0x40,0x00},{0x7C,0x04,0x78,0x04,0x78},{0x7C,0x08,0x04,0x04,0x78},{0x38,0x44,0x44,0x44,0x38},
{0xFC,0x18,0x24,0x24,0x18},{0x18,0x24,0x24,0x18,0xFC},{0x7C,0x08,0x04,0x04,0x08},{0x48,0x54,0x54,0x54,0x24},
{0x04,0x04,0x3F,0x44,0x24},{0x3C,0x40,0x40,0x20,0x7C},{0x1C,0x20,0x40,0x20,0x1C},{0x3C,0x40,0x30,0x40,0x3C},
{0x44,0x28,0x10,0x28,0x44},{0x4C,0x90,0x90,0x90,0x7C},{0x44,0x64,0x54,0x4C,0x44},{0x00,0x08,0x36,0x41,0x00},
{0x00,0x00,0x77,0x00,0x00},{0x00,0x41,0x36,0x08,0x00},{0x02,0x01,0x02,0x04,0x02},
};

static esp_err_t send_cmds(const uint8_t *cmds, size_t n)
{
    uint8_t buf[32];
    buf[0] = CTRL_CMD;
    memcpy(&buf[1], cmds, n);
    return i2c_master_write_to_device(OLED_I2C_PORT, OLED_I2C_ADDR, buf, n + 1, OLED_TIMEOUT);
}

esp_err_t oled_init(void)
{
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = PIN_I2C_SDA, .scl_io_num = PIN_I2C_SCL,
        .sda_pullup_en = GPIO_PULLUP_ENABLE, .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master = { .clk_speed = OLED_I2C_HZ },
    };
    i2c_param_config(OLED_I2C_PORT, &conf);
    i2c_driver_install(OLED_I2C_PORT, I2C_MODE_MASTER, 0, 0, 0);

    static const uint8_t init_seq[] = {
        0xAE,       /* display off            */
        0xD5, 0x80, /* clock divide           */
        0xA8, 0x3F, /* multiplex 64           */
        0xD3, 0x00, /* display offset 0       */
        0x40,       /* start line 0           */
        0x8D, 0x14, /* charge pump on         */
        0x20, 0x02, /* page addressing mode   */
        0xA1, 0xC8, /* flip so text is upright*/
        0xDA, 0x12, /* COM pins               */
        0x81, 0xCF, /* contrast               */
        0xD9, 0xF1, /* pre-charge             */
        0xDB, 0x40, /* VCOMH                  */
        0xA4, 0xA6, /* RAM display, normal    */
        0xAF,       /* display on             */
    };
    esp_err_t err = send_cmds(init_seq, sizeof(init_seq));
    s_ok = (err == ESP_OK);
    if (!s_ok) ESP_LOGW(TAG, "SSD1306 not found at 0x%02X - terminal output only", OLED_I2C_ADDR);
    oled_clear();
    return err;
}

static void write_page(int page, const uint8_t *pixels128)
{
    if (!s_ok) return;
    uint8_t cmds[3] = { (uint8_t)(0xB0 + page), 0x00, 0x10 };
    send_cmds(cmds, 3);
    uint8_t buf[129];
    buf[0] = CTRL_DATA;
    memcpy(&buf[1], pixels128, 128);
    i2c_master_write_to_device(OLED_I2C_PORT, OLED_I2C_ADDR, buf, sizeof(buf), OLED_TIMEOUT);
}

void oled_clear(void)
{
    uint8_t blank[128] = {0};
    for (int p = 0; p < OLED_LINES; p++) write_page(p, blank);
}

void oled_print_line(int line, const char *text)
{
    if (line < 0 || line >= OLED_LINES) return;
    uint8_t px[128] = {0};
    int len = strlen(text);
    for (int c = 0; c < OLED_COLS && c < len; c++) {
        char ch = text[c];
        if (ch < 0x20 || ch > 0x7E) ch = '?';
        memcpy(&px[c * 6], FONT5X7[ch - 0x20], 5);   /* 5 px glyph + 1 px gap */
    }
    write_page(line, px);
#if OLED_MIRROR_CONSOLE
    printf("[OLED L%d] %s\n", line, text);
#endif
}

void oled_print_wrapped(int line, const char *text, int max_lines)
{
    char chunk[OLED_COLS + 1];
    int len = strlen(text), pos = 0;
    for (int i = 0; i < max_lines && line + i < OLED_LINES; i++) {
        int n = len - pos > OLED_COLS ? OLED_COLS : (len - pos > 0 ? len - pos : 0);
        memcpy(chunk, text + pos, n);
        chunk[n] = '\0';
        oled_print_line(line + i, chunk);
        pos += n;
    }
}

/* ===== DHT22 driver ===== */
/* dht22.h - bit-banged DHT22 / AM2302 driver (read at most every 2 s) */
#include "driver/gpio.h"
#include "esp_err.h"

/* Returns ESP_OK and fills temperature (deg C) and humidity (%RH),
 * ESP_ERR_TIMEOUT if the sensor did not answer, ESP_ERR_INVALID_CRC
 * on checksum error. */
esp_err_t dht22_read(gpio_num_t pin, float *temperature, float *humidity);
/* dht22.c - DHT22 single-wire protocol
 * Host: pull low >= 1 ms, release. Sensor: 80 us low, 80 us high, then
 * 40 bits; each bit = 50 us low + high pulse (26-28 us = 0, 70 us = 1). */
#include "esp_timer.h"
#include "rom/ets_sys.h"
#include "freertos/FreeRTOS.h"

#define DHT_START_LOW_US   1200
#define DHT_TIMEOUT_US     120
#define DHT_BIT1_THRESH_US 40

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

/* Wait while the line equals 'level'; return elapsed us or -1 on timeout */
static int wait_while(gpio_num_t pin, int level, int timeout_us)
{
    int64_t start = esp_timer_get_time();
    while (gpio_get_level(pin) == level) {
        if (esp_timer_get_time() - start > timeout_us) return -1;
    }
    return (int)(esp_timer_get_time() - start);
}

esp_err_t dht22_read(gpio_num_t pin, float *temperature, float *humidity)
{
    uint8_t data[5] = {0};
    esp_err_t err = ESP_OK;

    gpio_set_direction(pin, GPIO_MODE_INPUT_OUTPUT_OD);
    gpio_set_pull_mode(pin, GPIO_PULLUP_ONLY);
    gpio_set_level(pin, 0);                 /* start signal */
    ets_delay_us(DHT_START_LOW_US);

    portENTER_CRITICAL(&s_mux);             /* timing-critical, ~5 ms */
    gpio_set_level(pin, 1);                 /* release the bus */
    if (wait_while(pin, 1, DHT_TIMEOUT_US) < 0 ||   /* sensor pulls low  */
        wait_while(pin, 0, DHT_TIMEOUT_US) < 0 ||   /* 80 us low         */
        wait_while(pin, 1, DHT_TIMEOUT_US) < 0) {   /* 80 us high        */
        err = ESP_ERR_TIMEOUT;
    } else {
        for (int i = 0; i < 40; i++) {
            if (wait_while(pin, 0, DHT_TIMEOUT_US) < 0) { err = ESP_ERR_TIMEOUT; break; }
            int high_us = wait_while(pin, 1, DHT_TIMEOUT_US);
            if (high_us < 0) { err = ESP_ERR_TIMEOUT; break; }
            data[i / 8] <<= 1;
            if (high_us > DHT_BIT1_THRESH_US) data[i / 8] |= 1;
        }
    }
    portEXIT_CRITICAL(&s_mux);
    if (err != ESP_OK) return err;

    if (((data[0] + data[1] + data[2] + data[3]) & 0xFF) != data[4])
        return ESP_ERR_INVALID_CRC;

    *humidity = ((data[0] << 8) | data[1]) / 10.0f;
    float t = (((data[2] & 0x7F) << 8) | data[3]) / 10.0f;
    *temperature = (data[2] & 0x80) ? -t : t;
    return ESP_OK;
}

/* ======================================================================
 * Task 1 - Sensor reading (MQ-2 smoke/gas + DHT22 heat), every 1 s
 * ====================================================================== */
#define MQ_MV_CLEAN    300     /* MQ-2 in clean air */
#define MQ_MV_DIRTY    2800    /* about what lighter gas (unlit) gives */
#define GAS_INDEX_MAX  500
#define GAS_PERIOD_MS  1000    /* gas is checked every 1 s, faster than the logger */

static int mq2_read_mv(void)
{
    int sum = 0;
    for (int i = 0; i < 16; i++) sum += analogReadMilliVolts(PIN_MQ2_ADC);
    return sum / 16;
}

static int mv_to_gas_index(int mv)
{
    if (mv <= MQ_MV_CLEAN) return 0;
    if (mv >= MQ_MV_DIRTY) return GAS_INDEX_MAX;
    return (mv - MQ_MV_CLEAN) * GAS_INDEX_MAX / (MQ_MV_DIRTY - MQ_MV_CLEAN);
}

static void send_alert(alert_type_t type, float value)
{
    alert_t a = { type, value };
    if (xQueueSend(g_alert_q, &a, 0) != pdPASS) say("sensor", "alert queue full");
}

/* Alerts only fire when a limit is crossed (with hysteresis), not every
 * reading. FIRE = smoke/gas AND heat together, which is the most serious. */
static void check_thresholds(const sample_t *s)
{
    xSemaphoreTake(g_state_mutex, portMAX_DELAY);
    float t_lim = g_state.temp_limit; int g_lim = g_state.gas_limit;
    bool t_on = g_state.temp_alarm, g_on = g_state.gas_alarm;
    xSemaphoreGive(g_state_mutex);
    bool was_fire = t_on && g_on;

    if (s->dht_ok) {
        if (!t_on && s->temperature_c > t_lim)                         { t_on = true;  send_alert(ALERT_HIGH_TEMP, s->temperature_c); }
        else if (t_on && s->temperature_c < t_lim - HYSTERESIS_TEMP_C) { t_on = false; send_alert(ALERT_TEMP_OK, s->temperature_c); }
    }
    if (xEventGroupGetBits(g_sys_events) & EVT_MQ_READY) {
        if (!g_on && s->gas_index > g_lim)                       { g_on = true;  send_alert(ALERT_GAS, s->gas_index); }
        else if (g_on && s->gas_index < g_lim - HYSTERESIS_GAS)  { g_on = false; send_alert(ALERT_GAS_OK, s->gas_index); }
    }
    if (t_on && g_on && !was_fire) send_alert(ALERT_FIRE, s->temperature_c);

    xSemaphoreTake(g_state_mutex, portMAX_DELAY);
    g_state.temp_alarm = t_on; g_state.gas_alarm = g_on;
    xSemaphoreGive(g_state_mutex);
}

/* MQ-2 every 1 s (gas can build up fast); the DHT22 can only be read every
 * 2 s, so it's read on every second loop. */
static void sensor_task(void *arg)
{
    TickType_t last = xTaskGetTickCount(), start = last;
    uint32_t n = 0;
    sample_t s = {};
    for (;;) {
        s.sample_no = ++n;
        if (n % 2 == 1) {
            float t, h;
            s.dht_ok = (dht22_read(PIN_DHT22, &t, &h) == ESP_OK);
            if (s.dht_ok) { s.temperature_c = t; s.humidity_pct = h; }
            else say("sensor", "DHT22 read failed");
        }
        s.gas_mv = mq2_read_mv();
        s.gas_index = mv_to_gas_index(s.gas_mv);
        if (xTaskGetTickCount() - start >= pdMS_TO_TICKS(MQ_WARMUP_MS))
            xEventGroupSetBits(g_sys_events, EVT_MQ_READY);

        if (n % 2 == 1)
            say("sensor", "#%lu GAS=%d (%d mV) T=%.1fC H=%.1f%%",
                (unsigned long)n, s.gas_index, s.gas_mv, s.temperature_c, s.humidity_pct);

        xSemaphoreTake(g_state_mutex, portMAX_DELAY);
        g_state.last = s;
        xSemaphoreGive(g_state_mutex);

        xQueueOverwrite(g_sample_q, &s);
        check_thresholds(&s);
        vTaskDelayUntil(&last, pdMS_TO_TICKS(GAS_PERIOD_MS));
    }
}

/* ======================================================================
 * Task 2 - Cloud communication (simulated RainMaker report)
 * Waits for a new sample, only sends when the cloud is up and at most
 * every 5 s, like the real firmware.
 * ====================================================================== */
static void cloud_task(void *arg)
{
    TickType_t last_report = 0;
    sample_t s;
    for (;;) {
        if (xQueueReceive(g_sample_q, &s, portMAX_DELAY) != pdPASS) continue;
        EventBits_t b = xEventGroupGetBits(g_sys_events);
        if (!(b & EVT_CLOUD_UP)) continue;               /* offline: just skip, sensor keeps going */
        if (last_report && xTaskGetTickCount() - last_report < pdMS_TO_TICKS(CLOUD_REPORT_MIN_MS)) continue;
        last_report = xTaskGetTickCount();

        xSemaphoreTake(g_state_mutex, portMAX_DELAY);
        bool fan = g_state.fan_on; float tl = g_state.temp_limit; int gl = g_state.gas_limit;
        const char *st = (g_state.temp_alarm && g_state.gas_alarm) ? "FIRE" : g_state.gas_alarm ? "GAS" : g_state.temp_alarm ? "HEAT" : "SAFE";
        xSemaphoreGive(g_state_mutex);
        say("cloud", "RainMaker report -> {\"Smoke/Gas\":%d,\"Temperature\":%.1f,\"Humidity\":%.1f,\"Status\":\"%s\",\"Exhaust Fan\":%s,\"Gas Limit\":%d,\"Heat Limit\":%.1f}",
             s.gas_index, s.temperature_c, s.humidity_pct, st, fan ? "true" : "false", gl, tl);
    }
}

/* ======================================================================
 * Task 3 - Push notifications + local alarm (buzzer, red LED)
 * ====================================================================== */
static void buzzer_task(void *arg)
{
    for (;;) {
        uint32_t ms = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        gpio_set_level(PIN_BUZZER, 1);
        vTaskDelay(pdMS_TO_TICKS(ms));
        gpio_set_level(PIN_BUZZER, 0);
    }
}
static void beep(uint32_t ms) { xTaskNotify(s_buzzer_task, ms, eSetValueWithOverwrite); }

/* sets the exhaust fan automatically while there's gas/smoke, and turns it
 * back off afterwards (only if it was the alarm that turned it on) */
static void auto_fan(bool gas)
{
    xSemaphoreTake(g_state_mutex, portMAX_DELAY);
    if (gas && !g_state.fan_on)               { g_state.fan_on = true;  g_state.fan_auto = true;  gpio_set_level(PIN_FAN, 1); }
    else if (!gas && g_state.fan_auto)        { g_state.fan_on = false; g_state.fan_auto = false; gpio_set_level(PIN_FAN, 0); }
    xSemaphoreGive(g_state_mutex);
}

static void notify_task(void *arg)
{
    TickType_t last_push[ALERT_COUNT] = {0};
    alert_t a;
    for (;;) {
        xQueueReceive(g_alert_q, &a, portMAX_DELAY);
        xSemaphoreTake(g_state_mutex, portMAX_DELAY);
        bool muted = g_state.alarm_muted, gas = g_state.gas_alarm, any = g_state.temp_alarm || g_state.gas_alarm;
        xSemaphoreGive(g_state_mutex);
        gpio_set_level(PIN_ALARM_LED, any ? 1 : 0);
        if (a.type == ALERT_GAS || a.type == ALERT_GAS_OK) auto_fan(gas);

        char msg[80];
        switch (a.type) {
        case ALERT_FIRE:      snprintf(msg, sizeof msg, "FIRE ALERT! Smoke and heat detected (%.1f C). Get out now!", a.value); break;
        case ALERT_GAS:       snprintf(msg, sizeof msg, "Warning! Smoke/Gas Detected: level %d/500. Exhaust fan ON", (int)a.value); break;
        case ALERT_HIGH_TEMP: snprintf(msg, sizeof msg, "Warning! High Temperature Detected: %.1f C", a.value); break;
        case ALERT_TEMP_OK:   snprintf(msg, sizeof msg, "Temperature back to normal: %.1f C", a.value); break;
        case ALERT_GAS_OK:    snprintf(msg, sizeof msg, "Smoke/gas cleared: level %d/500", (int)a.value); break;
        default:              snprintf(msg, sizeof msg, "EMERGENCY! Help requested by voice"); break;
        }
        bool bad = (a.type == ALERT_FIRE || a.type == ALERT_GAS || a.type == ALERT_HIGH_TEMP || a.type == ALERT_SOS);
        if (bad && (!muted || a.type == ALERT_FIRE)) beep(a.type == ALERT_FIRE ? 4000 : BUZZER_ALERT_MS);  /* fire ignores mute */

        TickType_t now = xTaskGetTickCount();
        bool urgent = (a.type == ALERT_FIRE || a.type == ALERT_SOS);    /* never held back by cooldown */
        bool cooled = urgent || !last_push[a.type] || now - last_push[a.type] >= pdMS_TO_TICKS(ALERT_COOLDOWN_MS);
        if (!(xEventGroupGetBits(g_sys_events) & EVT_CLOUD_UP)) say("notify", "(offline, push not sent) %s", msg);
        else if (!cooled)                                        say("notify", "(cooldown, push skipped) %s", msg);
        else { last_push[a.type] = now; say("PUSH", ">>> %s", msg); }
    }
}

/* ======================================================================
 * Task 4 - App / voice / button control
 * ====================================================================== */
static void control_task(void *arg)
{
    ctrl_cmd_t c;
    const char *src_name[] = { "app", "voice", "button" };
    for (;;) {
        xQueueReceive(g_ctrl_q, &c, portMAX_DELAY);
        xSemaphoreTake(g_state_mutex, portMAX_DELAY);
        switch (c.type) {
        case CMD_FAN:        g_state.fan_on = c.value > 0.5f; g_state.fan_auto = false; gpio_set_level(PIN_FAN, g_state.fan_on); break;
        case CMD_TEMP_LIMIT: g_state.temp_limit = c.value; break;
        case CMD_GAS_LIMIT:  g_state.gas_limit = (int)c.value; break;
        case CMD_ALARM_MUTE: g_state.alarm_muted = c.value > 0.5f; break;
        default: break;
        }
        sys_state_t st = g_state;
        xSemaphoreGive(g_state_mutex);

        switch (c.type) {
        case CMD_FAN:         say("control", "exhaust fan %s (from %s)", st.fan_on ? "ON" : "OFF", src_name[c.src]); break;
        case CMD_TEMP_LIMIT:  say("control", "heat limit = %.1f C", st.temp_limit); break;
        case CMD_GAS_LIMIT:   say("control", "gas limit = %d", st.gas_limit); break;
        case CMD_ALARM_MUTE:  say("control", "buzzer %s", st.alarm_muted ? "muted" : "unmuted"); break;
        case CMD_BUZZER_TEST: beep(300); say("control", "buzzer test"); break;
        case CMD_VOICE_QUERY:
            if (st.temp_alarm && st.gas_alarm) say("voice", "\"Fire alert! Smoke level %d and %.1f degrees. Please leave now.\"", st.last.gas_index, st.last.temperature_c);
            else if (st.gas_alarm)             say("voice", "\"Smoke or gas detected, level %d. The exhaust fan is on.\"", st.last.gas_index);
            else if (st.temp_alarm)            say("voice", "\"It's very hot, %.1f degrees. No smoke detected.\"", st.last.temperature_c);
            else                               say("voice", "\"All safe. Smoke level %d, %.1f degrees.\"", st.last.gas_index, st.last.temperature_c);
            break;
        case CMD_VOICE_HELP: {
            alert_t a = { ALERT_SOS, 0 };
            xQueueSend(g_alert_q, &a, 0);
            say("voice", "\"Okay, sending an emergency alert now.\"");
            break; }
        }
    }
}

/* ======================================================================
 * Task 5 - OTA (simulated: progress events come through g_ota_q)
 * ====================================================================== */
static void ota_feeder_task(void *arg)    /* pretends to be the download */
{
    for (int p = 0; p <= 100; p += 20) {
        int32_t v = p; xQueueSend(g_ota_q, &v, portMAX_DELAY);
        vTaskDelay(pdMS_TO_TICKS(700));
    }
    vTaskDelete(NULL);
}

static void ota_task(void *arg)
{
    int32_t p;
    for (;;) {
        xQueueReceive(g_ota_q, &p, portMAX_DELAY);
        xSemaphoreTake(g_state_mutex, portMAX_DELAY);
        if (p < 100) snprintf(g_state.ota_status, sizeof g_state.ota_status, "OTA %ld%%", (long)p);
        else { snprintf(g_state.ota_status, sizeof g_state.ota_status, "OTA done v1.0.1");
               strcpy(g_state.fw_version, "1.0.1"); }
        xSemaphoreGive(g_state_mutex);
        say("ota", p < 100 ? "downloading... %ld%%" : "update applied, now running v1.0.1 (real board reboots here)", (long)p);
    }
}

/* ======================================================================
 * Connectivity - Wi-Fi events + recovery, all event-driven
 * ====================================================================== */
static void on_wifi_event(WiFiEvent_t e)
{
    if (e == ARDUINO_EVENT_WIFI_STA_GOT_IP)        xEventGroupSetBits(g_sys_events, EVT_WIFI_UP);
    else if (e == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) xEventGroupSetBits(g_sys_events, EVT_WIFI_DOWN);
}

static void connectivity_task(void *arg)
{
    int backoff_s = 5;
    WiFi.mode(WIFI_STA);
    WiFi.onEvent(on_wifi_event);
    say("wifi", "connecting to %s", WIFI_SSID);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    for (;;) {
        EventBits_t b = xEventGroupWaitBits(g_sys_events,
                          EVT_WIFI_UP | EVT_WIFI_DOWN | EVT_REHANDSHAKE | EVT_REPROVISION,
                          pdTRUE, pdFALSE, pdMS_TO_TICKS(backoff_s * 1000));
        if (b & EVT_WIFI_UP) {
            backoff_s = 5;
            say("wifi", "connected, IP %s", WiFi.localIP().toString().c_str());
            say("cloud", "RainMaker MQTT handshake ... OK");
            xEventGroupSetBits(g_sys_events, EVT_CLOUD_UP);
        }
        if (b & EVT_WIFI_DOWN) {
            xEventGroupClearBits(g_sys_events, EVT_CLOUD_UP);
            say("wifi", "disconnected - retry in %d s", backoff_s);
        }
        if (b & EVT_REPROVISION) {
            say("wifi", "long press: forgetting Wi-Fi, starting provisioning (BLE QR on the real board)");
            xEventGroupClearBits(g_sys_events, EVT_CLOUD_UP);
            WiFi.disconnect(true, true);
            vTaskDelay(pdMS_TO_TICKS(1000));
            WiFi.mode(WIFI_STA);
            WiFi.begin(WIFI_SSID, WIFI_PASS);   /* sim: "provisioned" straight back to Wokwi-GUEST */
            continue;
        }
        if (b & EVT_REHANDSHAKE) {
            say("wifi", "button: re-handshake requested");
            xEventGroupClearBits(g_sys_events, EVT_CLOUD_UP);
            WiFi.disconnect();
            WiFi.begin(WIFI_SSID, WIFI_PASS);
            continue;
        }
        /* timeout with no Wi-Fi: try again, back off up to 30 s */
        if (b == 0 && WiFi.status() != WL_CONNECTED) {
            say("wifi", "reconnecting...");
            WiFi.disconnect();
            WiFi.begin(WIFI_SSID, WIFI_PASS);
            if (backoff_s < 30) backoff_s *= 2;
        }
    }
}

/* ======================================================================
 * Buttons: Wi-Fi button (short = re-handshake, 5 s = forget Wi-Fi)
 *          BOOT button = local fan toggle
 * ISR only wakes the task; timing is done in the task.
 * ====================================================================== */
static void IRAM_ATTR btn_isr(void *arg)
{
    BaseType_t hp = pdFALSE;
    vTaskNotifyGiveFromISR(s_button_task, &hp);
    portYIELD_FROM_ISR(hp);
}

static void button_task(void *arg)
{
    TickType_t wifi_down_at = 0; bool wifi_held = false, local_held = false;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
        vTaskDelay(pdMS_TO_TICKS(DEBOUNCE_MS));
        bool w = gpio_get_level(PIN_BTN_WIFI) == 0;
        bool l = gpio_get_level(PIN_BTN_LOCAL) == 0;

        if (w && !wifi_held) { wifi_held = true; wifi_down_at = xTaskGetTickCount(); }
        if (wifi_held && w && xTaskGetTickCount() - wifi_down_at >= pdMS_TO_TICKS(LONG_PRESS_MS)) {
            xEventGroupSetBits(g_sys_events, EVT_REPROVISION);
            beep(100);
            wifi_down_at = portMAX_DELAY;           /* fire once per hold */
        }
        if (!w && wifi_held) {
            wifi_held = false;
            if (wifi_down_at != portMAX_DELAY) xEventGroupSetBits(g_sys_events, EVT_REHANDSHAKE);
        }

        if (l && !local_held) {
            local_held = true;
            xSemaphoreTake(g_state_mutex, portMAX_DELAY);
            bool fan = g_state.fan_on;
            xSemaphoreGive(g_state_mutex);
            ctrl_cmd_t c = { CMD_FAN, SRC_LOCAL_BUTTON, fan ? 0.0f : 1.0f };
            xQueueSend(g_ctrl_q, &c, 0);
        }
        if (!l) local_held = false;
    }
}

/* ======================================================================
 * Serial console = RainMaker app + voice assistant + OTA push (sim only)
 * ====================================================================== */
static void push_cmd(cmd_type_t t, cmd_src_t s, float v)
{
    ctrl_cmd_t c = { t, s, v };
    if (xQueueSend(g_ctrl_q, &c, pdMS_TO_TICKS(50)) != pdPASS) say("console", "control queue full");
}

static void handle_line(char *line)
{
    for (char *p = line; *p; p++) *p = tolower((unsigned char)*p);
    float v;
    if      (!strcmp(line, "fan on"))  push_cmd(CMD_FAN, SRC_APP, 1);
    else if (!strcmp(line, "fan off")) push_cmd(CMD_FAN, SRC_APP, 0);
    else if (sscanf(line, "temp limit %f", &v) == 1) push_cmd(CMD_TEMP_LIMIT, SRC_APP, v);
    else if (sscanf(line, "gas limit %f", &v) == 1)  push_cmd(CMD_GAS_LIMIT, SRC_APP, v);
    else if (!strcmp(line, "mute"))    push_cmd(CMD_ALARM_MUTE, SRC_APP, 1);
    else if (!strcmp(line, "unmute"))  push_cmd(CMD_ALARM_MUTE, SRC_APP, 0);
    else if (!strcmp(line, "buzzer test")) push_cmd(CMD_BUZZER_TEST, SRC_APP, 0);
    else if (strstr(line, "alexa") || strstr(line, "google")) {
        if (strstr(line, "turn on") && strstr(line, "fan"))       push_cmd(CMD_FAN, SRC_VOICE, 1);
        else if (strstr(line, "turn off") && strstr(line, "fan")) push_cmd(CMD_FAN, SRC_VOICE, 0);
        else if (strstr(line, "help"))                            push_cmd(CMD_VOICE_HELP, SRC_VOICE, 0);
        else                                                      push_cmd(CMD_VOICE_QUERY, SRC_VOICE, 0);
    }
    else if (!strcmp(line, "ota")) {
        say("ota", "new firmware v1.0.1 pushed from RainMaker dashboard");
        xTaskCreate(ota_feeder_task, "ota_dl", 2048, NULL, PRIO_OTA, NULL);
    }
    else if (!strcmp(line, "status")) {
        xSemaphoreTake(g_state_mutex, portMAX_DELAY);
        sys_state_t s = g_state;
        xSemaphoreGive(g_state_mutex);
        say("status", "fw v%s | GAS=%d T=%.1f H=%.1f | fan %s%s | limits %d/%.1fC | alarms gas:%d heat:%d | muted %d | cloud %s",
             s.fw_version, s.last.gas_index, s.last.temperature_c, s.last.humidity_pct,
             s.fan_on ? "ON" : "OFF", s.fan_auto ? " (auto)" : "", s.gas_limit, s.temp_limit, s.gas_alarm, s.temp_alarm, s.alarm_muted,
             (xEventGroupGetBits(g_sys_events) & EVT_CLOUD_UP) ? "UP" : "DOWN");
    }
    else if (*line) say("console", "unknown command: %s", line);
}

static void console_task(void *arg)
{
    char line[64]; int n = 0;
    for (;;) {
        while (Serial.available()) {
            char ch = Serial.read();
            if (ch == '\r') continue;
            if (ch == '\n') { line[n] = 0; handle_line(line); n = 0; }
            else if (n < (int)sizeof(line) - 1) line[n++] = ch;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

/* ======================================================================
 * Display task - OLED refresh every 500 ms
 * ====================================================================== */
static void display_task(void *arg)
{
    char l[40];
    for (;;) {
        xSemaphoreTake(g_state_mutex, portMAX_DELAY);
        sys_state_t s = g_state;
        xSemaphoreGive(g_state_mutex);
        EventBits_t b = xEventGroupGetBits(g_sys_events);

        xSemaphoreTake(g_oled_mutex, portMAX_DELAY);
        snprintf(l, sizeof l, "Fire&Gas    v%s", s.fw_version);     oled_print_line(0, l);
        if (b & EVT_MQ_READY) snprintf(l, sizeof l, "Gas  : %3d /500", s.last.gas_index);
        else                  snprintf(l, sizeof l, "Gas  : warming up");
        oled_print_line(1, l);
        snprintf(l, sizeof l, "Temp : %5.1f C", s.last.temperature_c); oled_print_line(2, l);
        snprintf(l, sizeof l, "Humid: %5.1f %%", s.last.humidity_pct);  oled_print_line(3, l);
        snprintf(l, sizeof l, "Fan  : %s%s", s.fan_on ? "ON" : "OFF", s.fan_auto ? " (auto)" : ""); oled_print_line(4, l);
        snprintf(l, sizeof l, "WiFi : %s", (b & EVT_CLOUD_UP) ? "Cloud OK" : "offline"); oled_print_line(5, l);
        if (s.temp_alarm && s.gas_alarm) oled_print_line(6, "!!! FIRE - GET OUT !!!");
        else if (s.gas_alarm)            oled_print_line(6, "!! SMOKE / GAS !!");
        else if (s.temp_alarm)           oled_print_line(6, "!! HIGH HEAT !!");
        else                             oled_print_line(6, "Status: SAFE");
        oled_print_line(7, s.ota_status);
        xSemaphoreGive(g_oled_mutex);
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

/* ======================================================================
 * Start-up
 * ====================================================================== */
static void my_main(void)
{
    g_print_mutex = xSemaphoreCreateMutex();
    g_state_mutex = xSemaphoreCreateMutex();
    g_oled_mutex  = xSemaphoreCreateMutex();
    g_sample_q    = xQueueCreate(1, sizeof(sample_t));
    g_ctrl_q      = xQueueCreate(8, sizeof(ctrl_cmd_t));
    g_alert_q     = xQueueCreate(8, sizeof(alert_t));
    g_ota_q       = xQueueCreate(8, sizeof(int32_t));
    g_sys_events  = xEventGroupCreate();
    configASSERT(g_print_mutex && g_state_mutex && g_oled_mutex && g_sample_q && g_ctrl_q && g_alert_q && g_ota_q && g_sys_events);

    memset(&g_state, 0, sizeof g_state);
    g_state.temp_limit = DEF_TEMP_LIMIT_C;
    g_state.gas_limit  = DEF_GAS_LIMIT;
    strcpy(g_state.fw_version, "1.0.0");
    strcpy(g_state.ota_status, "OTA idle");

    out_init(PIN_FAN); out_init(PIN_ALARM_LED); out_init(PIN_BUZZER);
    analogReadResolution(12);
    oled_init(); oled_clear();

    say("main", "Smart Fire & Gas Detection System (Wokwi sim)");
    say("main", "type 'status', 'fan on', 'alexa is it safe', 'alexa help', 'ota' ... in this monitor");

    xTaskCreate(buzzer_task,       "buzzer",  2048, NULL, PRIO_NOTIFY + 1, &s_buzzer_task);
    xTaskCreate(button_task,       "button",  3072, NULL, PRIO_BUTTON, &s_button_task);
    btn_init(PIN_BTN_WIFI, btn_isr);
    btn_init(PIN_BTN_LOCAL, btn_isr);
    xTaskCreate(connectivity_task, "conn",    6144, NULL, PRIO_CONNECTIVITY, NULL);
    xTaskCreate(sensor_task,       "sensor",  4096, NULL, PRIO_SENSOR, NULL);
    xTaskCreate(cloud_task,        "cloud",   4096, NULL, PRIO_CLOUD, NULL);
    xTaskCreate(notify_task,       "notify",  4096, NULL, PRIO_NOTIFY, NULL);
    xTaskCreate(control_task,      "control", 4096, NULL, PRIO_CONTROL, NULL);
    xTaskCreate(ota_task,          "ota",     3072, NULL, PRIO_OTA, NULL);
    xTaskCreate(console_task,      "console", 3072, NULL, PRIO_CONSOLE, NULL);
    xTaskCreate(display_task,      "display", 4096, NULL, PRIO_DISPLAY, NULL);
}

void setup() { Serial.begin(115200); delay(300); my_main(); }
void loop()  { vTaskDelay(portMAX_DELAY); }
