/*
 * app_config.h
 * All the shared stuff lives here - timings, alarm limits, task priorities,
 * the data structs and the queues/event group every module uses.
 * If you want to tweak the project, this is usually the only file to touch.
 *
 * OBE/IBM 5043 AES Project, Sep 2026 - Smart Fire & Gas Detection System
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/event_groups.h"

/* ---------- Timing ---------- */
#define GAS_PERIOD_MS           1000    /* MQ-2 checked every 1 s - gas can build up fast */
#define DHT_EVERY_N             2       /* DHT22 can't go faster than 2 s, so every 2nd loop */
#define CLOUD_REPORT_MIN_MS     30000   /* RainMaker limits MQTT messages - report every 30 s, only what changed */
#define ALERT_COOLDOWN_MS       60000   /* same alert at most once a minute (FIRE/SOS ignore this) */
#define BUZZER_ALERT_MS         1500
#define BUZZER_FIRE_MS          4000    /* fire = long beep, even when muted */
#define MQ_WARMUP_MS            60000   /* MQ-2 reads rubbish until the heater warms up */
#define LONG_PRESS_MS           5000    /* hold Wi-Fi button 5 s = forget Wi-Fi */

/* Default alarm limits - both can be changed later from the RainMaker app */
#define DEF_TEMP_LIMIT_C        50.0f   /* heat from a fire */
#define DEF_GAS_LIMIT           200     /* our own 0-500 smoke/gas scale, see sensors.c */
#define HYSTERESIS_TEMP_C       1.0f
#define HYSTERESIS_GAS          20

/* ---------- Task priorities / stacks ---------- */
#define PRIO_CONNECTIVITY       6
#define PRIO_BUTTON             6
#define PRIO_CONTROL            5       /* commands should feel instant */
#define PRIO_NOTIFY             5       /* alarms matter more than reporting */
#define PRIO_SENSOR             4
#define PRIO_CLOUD              3
#define PRIO_OTA                3
#define PRIO_DISPLAY            2
#define STACK_SMALL             3072
#define STACK_LARGE             6144

/* ---------- Data ---------- */
typedef struct {
    float    temperature_c;
    float    humidity_pct;
    int      gas_index;         /* 0 (clean) .. 500 (heavy smoke/gas) */
    int      gas_mv;            /* raw ADC millivolts                 */
    bool     dht_ok;
    uint32_t sample_no;
} sample_t;

typedef enum { CMD_FAN, CMD_BUZZER_TEST, CMD_TEMP_LIMIT, CMD_GAS_LIMIT, CMD_ALARM_MUTE, CMD_SOS } cmd_type_t;
typedef enum { SRC_CLOUD, SRC_LOCAL_BUTTON } cmd_src_t;

typedef struct {
    cmd_type_t type;
    cmd_src_t  src;
    float      value;
} ctrl_cmd_t;

typedef enum {
    ALERT_HIGH_TEMP, ALERT_GAS, ALERT_FIRE, ALERT_TEMP_OK, ALERT_GAS_OK, ALERT_SOS,
    ALERT_COUNT
} alert_type_t;
typedef struct { alert_type_t type; float value; } alert_t;

/* bits in g_sys_events */
#define EVT_WIFI_UP         (1 << 0)
#define EVT_WIFI_DOWN       (1 << 1)
#define EVT_CLOUD_UP        (1 << 2)
#define EVT_REHANDSHAKE     (1 << 3)
#define EVT_REPROVISION     (1 << 4)
#define EVT_MQ_READY        (1 << 5)

/* RTOS objects - all created in main.c before any task starts */
extern QueueHandle_t      g_sample_q;   /* sensor -> cloud (mailbox, len 1)  */
extern QueueHandle_t      g_ctrl_q;     /* app/voice/button -> control task  */
extern QueueHandle_t      g_alert_q;    /* sensor/control -> notification task */
extern QueueHandle_t      g_ota_q;      /* OTA events -> OTA task            */
extern EventGroupHandle_t g_sys_events;
extern SemaphoreHandle_t  g_state_mutex;

/* Current state of the whole system. Several tasks read/write this,
 * so always take g_state_mutex first. */
typedef struct {
    sample_t last;
    bool     fan_on;
    bool     fan_auto;          /* fan was switched on by the gas alarm, not by the user */
    bool     alarm_muted;
    bool     temp_alarm;
    bool     gas_alarm;
    float    temp_limit;
    int      gas_limit;
    char     ota_status[22];
} sys_state_t;
extern sys_state_t g_state;

/* "SAFE" / "HEAT" / "GAS" / "FIRE" for the OLED and the app */
static inline const char *state_text(const sys_state_t *s)
{
    if (s->temp_alarm && s->gas_alarm) return "FIRE";
    if (s->gas_alarm)  return "SMOKE/GAS";
    if (s->temp_alarm) return "HIGH HEAT";
    return "SAFE";
}
