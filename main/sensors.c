/*
 * sensors.c - Task 1 (Sensor Reading Task)
 *
 * MQ-2 (smoke / LPG / gas) is read every 1 s, because a gas leak can build
 * up fast. The DHT22 can't be read quicker than every 2 s, so it's read on
 * every second loop. vTaskDelayUntil keeps the period fixed even if a DHT
 * read takes a bit longer.
 *
 * The newest sample goes into g_sample_q (a 1-slot "mailbox", so the cloud
 * task never works on old data) and any alarm changes go to g_alert_q.
 * FIRE = smoke/gas AND heat at the same time.
 */
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "board_pins.h"
#include "dht22.h"
#include "app_config.h"
#include "sensors.h"

static const char *TAG = "sensors";

#define MQ_ADC_UNIT      ADC_UNIT_1
#define MQ_ADC_CHANNEL   ADC_CHANNEL_4      /* GPIO4 / D2 */
#define MQ_ADC_ATTEN     ADC_ATTEN_DB_12    /* lets us read up to about 3.1 V */
#define MQ_SAMPLES       16                 /* MQ output is noisy, so average a few */
#define MQ_MV_CLEAN      300                /* MQ-2 in clean air - recalibrate yours */
#define MQ_MV_DIRTY      2800               /* roughly lighter gas (unlit) held next to it */
#define GAS_INDEX_MAX    500

static adc_oneshot_unit_handle_t s_adc;
static adc_cali_handle_t         s_cali;
static bool                      s_cali_ok;

static void mq2_init(void)
{
    adc_oneshot_unit_init_cfg_t unit_cfg = { .unit_id = MQ_ADC_UNIT };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &s_adc));
    adc_oneshot_chan_cfg_t ch_cfg = { .atten = MQ_ADC_ATTEN, .bitwidth = ADC_BITWIDTH_DEFAULT };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc, MQ_ADC_CHANNEL, &ch_cfg));

    adc_cali_curve_fitting_config_t cali_cfg = {
        .unit_id = MQ_ADC_UNIT, .chan = MQ_ADC_CHANNEL,
        .atten = MQ_ADC_ATTEN, .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    s_cali_ok = (adc_cali_create_scheme_curve_fitting(&cali_cfg, &s_cali) == ESP_OK);
    if (!s_cali_ok) ESP_LOGW(TAG, "ADC calibration unavailable, using raw scale");
}

static int mq2_read_mv(void)
{
    int sum = 0, n = 0;
    for (int i = 0; i < MQ_SAMPLES; i++) {
        int raw = 0, mv = 0;
        if (adc_oneshot_read(s_adc, MQ_ADC_CHANNEL, &raw) != ESP_OK) continue;
        if (s_cali_ok) adc_cali_raw_to_voltage(s_cali, raw, &mv);
        else           mv = raw * 3100 / 4095;
        sum += mv; n++;
    }
    return n ? sum / n : 0;
}

/* The MQ-2 needs a proper calibration curve to give real ppm, so I just map
 * the voltage onto a 0-500 index (0 = clean, 500 = heavy smoke/gas).
 * If it's too sensitive, change MQ_MV_CLEAN and push it with OTA. */
static int mv_to_gas_index(int mv)
{
    if (mv <= MQ_MV_CLEAN) return 0;
    if (mv >= MQ_MV_DIRTY) return GAS_INDEX_MAX;
    return (mv - MQ_MV_CLEAN) * GAS_INDEX_MAX / (MQ_MV_DIRTY - MQ_MV_CLEAN);
}

static void send_alert(alert_type_t type, float value)
{
    alert_t a = { .type = type, .value = value };
    if (xQueueSend(g_alert_q, &a, 0) != pdPASS) ESP_LOGW(TAG, "alert queue full");
}

/* Only send an alert when we *cross* a limit, not every second while we're
 * above it. Hysteresis stops it flapping around the limit. */
static void check_thresholds(const sample_t *s)
{
    xSemaphoreTake(g_state_mutex, portMAX_DELAY);
    float t_lim = g_state.temp_limit;
    int   g_lim = g_state.gas_limit;
    bool  t_on  = g_state.temp_alarm;
    bool  g_on  = g_state.gas_alarm;
    xSemaphoreGive(g_state_mutex);
    bool was_fire = t_on && g_on;

    if (s->dht_ok) {
        if (!t_on && s->temperature_c > t_lim) {
            t_on = true;  send_alert(ALERT_HIGH_TEMP, s->temperature_c);
        } else if (t_on && s->temperature_c < t_lim - HYSTERESIS_TEMP_C) {
            t_on = false; send_alert(ALERT_TEMP_OK, s->temperature_c);
        }
    }
    if (xEventGroupGetBits(g_sys_events) & EVT_MQ_READY) {
        if (!g_on && s->gas_index > g_lim) {
            g_on = true;  send_alert(ALERT_GAS, s->gas_index);
        } else if (g_on && s->gas_index < g_lim - HYSTERESIS_GAS) {
            g_on = false; send_alert(ALERT_GAS_OK, s->gas_index);
        }
    }

    xSemaphoreTake(g_state_mutex, portMAX_DELAY);
    g_state.temp_alarm = t_on;
    g_state.gas_alarm  = g_on;
    xSemaphoreGive(g_state_mutex);

    if (t_on && g_on && !was_fire) send_alert(ALERT_FIRE, s->temperature_c);
}

static void sensor_task(void *arg)
{
    TickType_t last  = xTaskGetTickCount();
    TickType_t start = last;
    uint32_t n = 0;
    sample_t s = {0};
    for (;;) {
        s.sample_no = ++n;
        if (n % DHT_EVERY_N == 1) {
            float t, h;
            s.dht_ok = (dht22_read(PIN_DHT22, &t, &h) == ESP_OK);
            if (s.dht_ok) { s.temperature_c = t; s.humidity_pct = h; }
            else ESP_LOGW(TAG, "DHT22 read failed");
        }
        s.gas_mv    = mq2_read_mv();
        s.gas_index = mv_to_gas_index(s.gas_mv);
        if (xTaskGetTickCount() - start >= pdMS_TO_TICKS(MQ_WARMUP_MS))
            xEventGroupSetBits(g_sys_events, EVT_MQ_READY);

        if (n % DHT_EVERY_N == 1)
            ESP_LOGI(TAG, "#%lu GAS=%d (%d mV) T=%.1fC H=%.1f%%",
                     (unsigned long)n, s.gas_index, s.gas_mv, s.temperature_c, s.humidity_pct);

        xSemaphoreTake(g_state_mutex, portMAX_DELAY);
        g_state.last = s;
        xSemaphoreGive(g_state_mutex);

        xQueueOverwrite(g_sample_q, &s);   /* cloud task only ever sees the latest reading */
        check_thresholds(&s);
        vTaskDelayUntil(&last, pdMS_TO_TICKS(GAS_PERIOD_MS));
    }
}

void sensors_start(void)
{
    mq2_init();
    xTaskCreate(sensor_task, "sensor", STACK_SMALL, NULL, PRIO_SENSOR, NULL);
}
