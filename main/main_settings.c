/**
 * @file main_settings.c
 * @brief The "system" settings descriptor (device-wide keys that have no
 *        component home): device_name (the legacy DEVICE_NAME) and
 *        status_led (the status-LED policy gate, main_status_led.c).
 */
#include <string.h>

#include "cJSON.h"
#include "settings_manager.h"

#include "main_compose.h"

static const settings_field_t FIELDS[] =
{
    SETTINGS_STR("device_name", 32, "ESPNetLink"), /* legacy DEVICE_NAME */
    /* 2026-10-18: drive the RGB LED from the device state (color = uplink,
       pattern = GNSS fix; main_status_led.c). false = the LED stays at
       led_manager's idle indication. Non-breaking addition (§5): the
       schema default fills it on existing devices, no version bump. */
    SETTINGS_BOOL("status_led", true),
};

static char s_device_name[33] = "ESPNetLink";
static bool s_status_led = true;

const char *main_system_device_name(void)
{
    return s_device_name;
}

bool main_system_status_led_enabled(void)
{
    return s_status_led;
}

static esp_err_t on_apply(const cJSON *settings)
{
    const cJSON *name = cJSON_GetObjectItemCaseSensitive(settings,
                                                         "device_name");

    if (cJSON_IsString(name) && name->valuestring != NULL)
    {
        strlcpy(s_device_name, name->valuestring, sizeof(s_device_name));
    }

    s_status_led = !cJSON_IsFalse(
        cJSON_GetObjectItemCaseSensitive(settings, "status_led"));

    return ESP_OK;
}

esp_err_t main_register_settings(void)
{
    static const settings_descriptor_t DESC =
    {
        .name        = "system",
        .version     = 1,
        .fields      = FIELDS,
        .field_count = sizeof(FIELDS) / sizeof(FIELDS[0]),
        .on_apply    = on_apply,
    };

    return settings_manager_register(&DESC);
}
