/**
 * @file main_rollback.c
 * @brief The verify milestone of the bootloader's application rollback
 *        (CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE, 2026-10-20). An updated
 *        image boots PENDING_VERIFY; the bootloader boots the previous slot
 *        at the next reset unless the app confirms the image first
 *        (esp_ota_mark_app_valid_cancel_rollback, through
 *        ota_manager_confirm_running()). The run must earn the confirm
 *        (TASK_fw_update.md 6.6):
 *
 *   - LTE attached (lte_upstream_pppos_get_status().attached), or 120 s of
 *     uptime: the uplink is the product, and a unit without a SIM or
 *     without coverage still settles;
 *   - before every planned restart (restart_tracker's pre-restart hook):
 *     the WiCAN's ensure-share pass can restart a fresh dongle within 10 s
 *     of its boot, and a settings submit two minutes after an update must
 *     not land on the old firmware;
 *   - before a deep sleep (main_cli_system.c): the wake runs the bootloader
 *     like any reset.
 *
 * A panic, a watchdog or a power cut before any of these leaves the image
 * PENDING_VERIFY and the next boot runs the previous image. That needs a
 * bootloader built with the option (CONFIG_BOOTLOADER_PROJECT_VER 2, a USB
 * flash: OTA never rewrites the bootloader); a field unit's bootloader 1
 * leaves the state at NEW, and the confirm only tidies otadata there.
 *
 * Why main: the milestone reads lte_upstream_pppos and the composition
 * decides what "healthy" means; ota_manager stays the shared service.
 *
 * Memory (§3 footprint): the milestone task lives only while the image is
 * unconfirmed (4 KB stack from the internal heap, gone at the confirm:
 * esp_ota writes flash, so PSRAM is out, §2). The confirm runs inline on
 * an internal stack, or on a one-shot 4 KB helper when the caller's stack
 * is in PSRAM. Steady state: one semaphore and a few bytes of `.bss`.
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "esp_log.h"
#include "esp_memory_utils.h"
#include "esp_ota_ops.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "lte_upstream_pppos.h"
#include "ota_manager.h"
#include "restart_tracker.h"

#include "main_compose.h"

static const char *TAG = "main";

#define ROLLBACK_SETTLE_S        120  /* the milestone without LTE          */
#define ROLLBACK_POLL_MS         1000
#define ROLLBACK_CONFIRM_TRIES   3    /* otadata writes before giving up    */
#define ROLLBACK_TASK_STACK      4096 /* internal heap: esp_ota writes flash */
#define ROLLBACK_HELPER_WAIT_MS  3000

static volatile bool s_pending;        /* the running image awaits its confirm */
static SemaphoreHandle_t s_helper_done;
static StaticSemaphore_t s_helper_done_buf; /* internal: FreeRTOS object      */
static const char *s_helper_why;
static esp_err_t s_helper_err;

/* ---- the image's state --------------------------------------------------- */

/** True while the running image is NEW or PENDING_VERIFY. @p out (nullable)
 *  gets the state; erased otadata (the first USB flash) reads UNDEFINED. */
static bool image_pending(esp_ota_img_states_t *out)
{
    const esp_partition_t *running = esp_ota_get_running_partition();
    esp_ota_img_states_t st = ESP_OTA_IMG_UNDEFINED;

    if (running != NULL &&
        esp_ota_get_state_partition(running, &st) != ESP_OK)
    {
        st = ESP_OTA_IMG_UNDEFINED;
    }

    if (out != NULL)
    {
        *out = st;
    }

    return st == ESP_OTA_IMG_NEW || st == ESP_OTA_IMG_PENDING_VERIFY;
}

/** CONFIG_BOOTLOADER_PROJECT_VER of the bootloader on the flash: 1 = built
 *  without the rollback option, 2 = with it, 0 = no descriptor (pre-5.1). */
static uint32_t bootloader_version(void)
{
    esp_bootloader_desc_t desc;

    return (esp_ota_get_bootloader_description(NULL, &desc) == ESP_OK)
               ? desc.version : 0;
}

/** On an INTERNAL stack only: one otadata write. */
static esp_err_t confirm_here(const char *why)
{
    if (!image_pending(NULL))
    {
        s_pending = false; /* an OTA begin confirmed it, or nothing to do */
        return ESP_OK;
    }

    esp_err_t err = ota_manager_confirm_running();

    if (err == ESP_OK)
    {
        s_pending = false;
        ESP_LOGI(TAG, "running image confirmed: %s", why);
    }
    else
    {
        ESP_LOGW(TAG, "running image not confirmed (%s): %s", why,
                 esp_err_to_name(err));
    }

    return err;
}

/* ---- the confirm from any task ------------------------------------------- */

static void helper_task(void *arg)
{
    (void)arg;
    s_helper_err = confirm_here(s_helper_why);
    xSemaphoreGive(s_helper_done);
    vTaskDelete(NULL);
}

esp_err_t main_rollback_confirm(const char *why)
{
    int probe;

    if (!image_pending(NULL))
    {
        s_pending = false;
        return ESP_OK;
    }

    if (!esp_ptr_external_ram(&probe))
    {
        return confirm_here(why);
    }

    /* the caller's stack is in PSRAM: the flash write needs an internal one */
    if (s_helper_done == NULL)
    {
        return ESP_ERR_INVALID_STATE;
    }

    (void)xSemaphoreTake(s_helper_done, 0); /* a stale give from a timeout */
    s_helper_why = why;
    s_helper_err = ESP_FAIL;

    if (xTaskCreate(helper_task, "fw_confirm", ROLLBACK_TASK_STACK, NULL, 10,
                    NULL) != pdPASS)
    {
        ESP_LOGW(TAG, "running image not confirmed (%s): no internal stack",
                 why);
        return ESP_ERR_NO_MEM;
    }

    if (xSemaphoreTake(s_helper_done, pdMS_TO_TICKS(ROLLBACK_HELPER_WAIT_MS))
            != pdTRUE)
    {
        ESP_LOGW(TAG, "running image not confirmed (%s): timed out", why);
        return ESP_ERR_TIMEOUT;
    }

    return s_helper_err;
}

/** Every planned restart, in the caller's context (restart_tracker). */
static void pre_restart_hook(restart_tracker_planned_reason_t reason,
                             restart_tracker_source_t source, uint32_t flags)
{
    char why[64];

    (void)flags;
    snprintf(why, sizeof(why), "planned restart (%s/%s)",
             restart_tracker_planned_reason_to_str(reason),
             restart_tracker_source_to_str(source));
    (void)main_rollback_confirm(why);
}

/* ---- the milestone task -------------------------------------------------- */

static void milestone_task(void *arg)
{
    int failures = 0;

    (void)arg;

    while (s_pending)
    {
        lte_status_t lte;
        uint32_t up_s = (uint32_t)(esp_timer_get_time() / 1000000LL);
        const char *why = NULL;
        char text[48];

        if (lte_upstream_pppos_get_status(&lte) == ESP_OK && lte.valid &&
            lte.attached)
        {
            snprintf(text, sizeof(text), "LTE attached at %lu s",
                     (unsigned long)up_s);
            why = text;
        }
        else if (up_s >= ROLLBACK_SETTLE_S)
        {
            snprintf(text, sizeof(text), "%u s of uptime",
                     (unsigned)ROLLBACK_SETTLE_S);
            why = text;
        }

        if (why != NULL &&
            (confirm_here(why) == ESP_OK ||
             ++failures >= ROLLBACK_CONFIRM_TRIES))
        {
            break;
        }

        vTaskDelay(pdMS_TO_TICKS(ROLLBACK_POLL_MS));
    }

    vTaskDelete(NULL);
}

/* ---- lifecycle ----------------------------------------------------------- */

esp_err_t main_rollback_init(void)
{
    s_helper_done = xSemaphoreCreateBinaryStatic(&s_helper_done_buf);
    return restart_tracker_set_pre_restart_hook(pre_restart_hook);
}

esp_err_t main_rollback_start(void)
{
    const esp_partition_t *running = esp_ota_get_running_partition();
    const char *label = (running != NULL) ? running->label : "?";
    esp_ota_img_states_t st = ESP_OTA_IMG_UNDEFINED;
    uint32_t bl = bootloader_version();

    if (!image_pending(&st))
    {
        ESP_LOGI(TAG, "running image %s is %s (bootloader %lu%s)", label,
                 ota_manager_img_state_str(st), (unsigned long)bl,
                 (bl >= 2) ? ", rollback-capable" : "");
        return ESP_OK;
    }

    s_pending = true;
    ESP_LOGW(TAG, "running image %s is %s (bootloader %lu): confirmed at LTE "
                  "attached, at %u s of uptime, or before a planned restart "
                  "or deep sleep; %s",
             label, ota_manager_img_state_str(st), (unsigned long)bl,
             (unsigned)ROLLBACK_SETTLE_S,
             (bl >= 2) ? "a reset before that boots the previous image"
                       : "this bootloader does not fall back");

    if (xTaskCreate(milestone_task, "fw_verify", ROLLBACK_TASK_STACK, NULL, 5,
                    NULL) != pdPASS)
    {
        /* no 4 KB of internal heap at boot: confirm now rather than leave
           the image to fall back at the next power cycle */
        ESP_LOGW(TAG, "verify milestone task alloc failed: confirming now");
        return confirm_here("no milestone task");
    }

    return ESP_OK;
}

void main_rollback_describe(char *buf, size_t len)
{
    esp_ota_img_states_t st = ESP_OTA_IMG_UNDEFINED;
    bool pending = image_pending(&st);
    uint32_t bl = bootloader_version();

    snprintf(buf, len, "%s%s, bootloader %lu%s", ota_manager_img_state_str(st),
             pending ? " (confirm at LTE attached or 120 s)" : "",
             (unsigned long)bl,
             (bl >= 2) ? " (rollback-capable)" : " (no rollback)");
}
