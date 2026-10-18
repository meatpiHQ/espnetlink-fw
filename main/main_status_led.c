/**
 * @file main_status_led.c
 * @brief Status-LED composition glue: polls the device state, hands it to
 *        the pure policy (main_status_led_policy.c) and drives the STATUS
 *        slot of led_manager; wires the OTA session onto CRITICAL (fast
 *        red, the WiCAN main_glue.c pattern).
 *
 * Why main: the mapping spans lte_upstream_pppos, gps, wifi_manager and
 * vpn_manager, and the standard keeps cross-component composites in the
 * composition root (the `system` CLI pattern); led_manager stays a service
 * that knows nothing about uplinks.
 *
 * Polling, not events: the sources expose snapshots (the LTE stage string,
 * a GPS fix copy, the VPN status) and one read of each every 500 ms costs
 * microseconds; an LED needs no better than half a second. Applies are
 * change-guarded, so the I2C bus sees traffic only on a transition.
 *
 * Gated by the `status_led` bool of the "system" settings descriptor
 * (default true, reboot-to-apply): off, the LED stays at led_manager's
 * idle indication, the behaviour before 2026-10-18.
 *
 * Memory (§3 footprint, estimated): one task, 4096 B stack static in PSRAM
 * `.bss` (EXT_RAM_BSS_ATTR) + its TCB in internal RAM (FreeRTOS object);
 * ~24 B of internal `.bss` state; no heap, no flash writes. The task logs
 * its stack high-water mark at DEBUG after each transition: measure there.
 */
#include "main_status_led.h"

#include <stdbool.h>
#include <stdint.h>

#include "esp_attr.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "gps.h"
#include "led_manager.h"
#include "lte_upstream_pppos.h"
#include "ota_manager.h"
#include "vpn_manager.h"
#include "wifi_manager.h"

#include "main_compose.h"

static const char *TAG = "main";

#define STATUS_LED_PERIOD_MS 500
#define GPS_FIX_STALE_MS     5000 /* no GGA/RMC for this long = no fix     */
#define GPS_FIX_LOSS_POLLS   4    /* 2 s without a fix before the pattern
                                     drops: GGA quality flaps at the edge */

static StaticTask_t s_tcb;                         /* internal: FreeRTOS  */
static StackType_t s_stack[4096] EXT_RAM_BSS_ATTR; /* PSRAM: no flash I/O */
static bool s_occupied;
static led_manager_state_t s_shown;
static bool s_gps_fix;
static int s_gps_miss;

/* ---- OTA glue: fast red beats everything while an image is being
 *      written; cleared when the session ends either way ---------------- */

static void on_ota_event(ota_manager_state_t state)
{
    static const led_manager_state_t OTA_LED =
        { .mode = LED_MANAGER_BLINK_FAST, .r = 255 };

    if (state == OTA_MANAGER_RECEIVING)
    {
        (void)led_manager_set(LED_MANAGER_PRIO_CRITICAL, &OTA_LED);
    }
    else
    {
        (void)led_manager_clear(LED_MANAGER_PRIO_CRITICAL);
    }
}

esp_err_t main_status_led_init(void)
{
    return ota_manager_set_event_cb(on_ota_event);
}

/* ---- inputs ------------------------------------------------------------ */

static bool gps_fix_fresh(void)
{
    gps_fix_snapshot_t fix;

    if (gps_get_fix(&fix) != ESP_OK)
    {
        return false; /* no sentence parsed yet */
    }

    uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);

    if ((uint32_t)(now_ms - fix.last_update_ms) > GPS_FIX_STALE_MS)
    {
        return false; /* module silent: off, in reset, UART lost */
    }

    /* GGA quality (0 = none) and the RMC validity flag say the same thing
       on alternate sentences; either is a fix */
    return fix.fix_quality > 0 || fix.valid;
}

static bool gps_fix_debounced(void)
{
    if (gps_fix_fresh())
    {
        s_gps_miss = 0;
        s_gps_fix = true;
    }
    else if (s_gps_fix && ++s_gps_miss >= GPS_FIX_LOSS_POLLS)
    {
        s_gps_fix = false;
    }

    return s_gps_fix;
}

static void gather(status_led_inputs_t *in)
{
    bool lte_enabled = lte_upstream_pppos_settings_is_configured() &&
                       lte_upstream_pppos_settings()->enabled;
    lte_sim_state_t sim = lte_upstream_pppos_sim_state();
    bool sim_fault = (sim == LTE_SIM_MISSING || sim == LTE_SIM_PIN ||
                      sim == LTE_SIM_PIN_WRONG);
    vpn_manager_status_t vpn;

    in->lte = status_led_lte_from(lte_enabled,
                                  lte_upstream_pppos_stage_str(), sim_fault);
    in->sta_connected = wifi_manager_is_sta_connected();
    in->vpn_connected = (vpn_manager_status(&vpn) == ESP_OK &&
                         vpn.state == VPN_STATE_CONNECTED);
    in->gps_fix = gps_fix_debounced();
}

static bool same_state(const led_manager_state_t *a,
                       const led_manager_state_t *b)
{
    return a->mode == b->mode && a->r == b->r && a->g == b->g &&
           a->b == b->b;
}

/* ---- the poll task ------------------------------------------------------- */

static void status_led_task(void *arg)
{
    (void)arg;

    for (;;)
    {
        status_led_inputs_t in;
        led_manager_state_t want = { .mode = LED_MANAGER_OFF };

        gather(&in);

        bool occupy = status_led_policy(&in, &want);

        if (occupy != s_occupied || (occupy && !same_state(&want, &s_shown)))
        {
            esp_err_t err = occupy
                ? led_manager_set(LED_MANAGER_PRIO_STATUS, &want)
                : led_manager_clear(LED_MANAGER_PRIO_STATUS);

            if (err == ESP_OK)
            {
                s_occupied = occupy;
                s_shown = want;

                /* one line per transition (§10): the LED's own log */
                if (occupy)
                {
                    ESP_LOGI(TAG, "status LED: %s %s (lte %s, sta %s, "
                                  "vpn %s, gps %s)",
                             status_led_color_name(&want),
                             status_led_mode_name(want.mode),
                             status_led_lte_name(in.lte),
                             in.sta_connected ? "up" : "down",
                             in.vpn_connected ? "up" : "down",
                             in.gps_fix ? "fix" : "no fix");
                }
                else
                {
                    ESP_LOGI(TAG, "status LED: idle (nothing to report)");
                }

                ESP_LOGD(TAG, "status_led stack headroom %u B",
                         (unsigned)uxTaskGetStackHighWaterMark(NULL));
            }
            else
            {
                /* the LED is cosmetic: retried next tick, never an E */
                ESP_LOGD(TAG, "status LED apply: %s", esp_err_to_name(err));
            }
        }

        vTaskDelay(pdMS_TO_TICKS(STATUS_LED_PERIOD_MS));
    }
}

esp_err_t main_status_led_start(void)
{
    if (!main_system_status_led_enabled())
    {
        ESP_LOGI(TAG, "status LED policy off (system.status_led): the LED "
                      "stays at led_manager's idle indication");
        return ESP_OK;
    }

    /* §2: static TCB (internal) + PSRAM stack; the task touches no flash */
    if (xTaskCreateStatic(status_led_task, "status_led",
                          sizeof(s_stack) / sizeof(s_stack[0]), NULL, 3,
                          s_stack, &s_tcb) == NULL)
    {
        return ESP_ERR_NO_MEM;
    }

    return ESP_OK;
}
