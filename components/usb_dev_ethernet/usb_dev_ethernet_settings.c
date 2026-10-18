/**
 * @file usb_dev_ethernet_settings.c
 * @brief settings_manager descriptor for usb_dev_ethernet (standard §4.1).
 *
 * One field: `class`: which USB communications class the device presents
 * on the USB Ethernet link (192.168.7.1). The default follows Kconfig
 * USBNET_CLASS: RNDIS since 2026-10-12 (the WiCAN pairs in usb_rndis mode
 * by default, so a fresh pair needs no dongle restart); CDC-NCM is the
 * class with an in-box driver on Windows 11 / macOS / Linux (Windows 11
 * 24H2 dropped the legacy RNDIS driver). Reboot-to-apply: the class
 * shapes the USB descriptor tables, so it is consumed once at
 * usb_dev_ethernet_start(). A WiCAN host in `usb_rndis` mode sets this
 * remotely over PUT /api/settings/usb_dev_ethernet + /api/settings/submit;
 * on the console it is `config set USB_CLASS ncm|rndis` + `reboot`
 * (main/main_cli.c, 2026-10-19).
 */
#include <string.h>

#include "esp_err.h"

#include "cJSON.h"
#include "settings_manager.h"

#include "sdkconfig.h"

#include "usb_dev_ethernet.h"

#if CONFIG_USBNET_CLASS_RNDIS
#define USBNET_CLASS_DEFAULT "rndis"
#else
#define USBNET_CLASS_DEFAULT "ncm"
#endif

static const settings_field_t FIELDS[] =
{
    SETTINGS_STR_ENUM("class", "ncm,rndis", USBNET_CLASS_DEFAULT),
};

static usb_dev_ethernet_class_t s_class = USB_DEV_ETHERNET_CLASS_NCM;

usb_dev_ethernet_class_t usb_dev_ethernet_class(void)
{
    return s_class;
}

static esp_err_t on_apply(const cJSON *settings)
{
    const cJSON *item = cJSON_GetObjectItemCaseSensitive(settings, "class");
    const char *cls = (cJSON_IsString(item) && item->valuestring != NULL)
                          ? item->valuestring
                          : USBNET_CLASS_DEFAULT;

    s_class = (strcmp(cls, "rndis") == 0) ? USB_DEV_ETHERNET_CLASS_RNDIS
                                          : USB_DEV_ETHERNET_CLASS_NCM;
    return ESP_OK;
}

esp_err_t usb_dev_ethernet_register_settings(void)
{
    static const settings_descriptor_t DESC =
    {
        .name        = "usb_dev_ethernet",
        .version     = 1,
        .fields      = FIELDS,
        .field_count = sizeof(FIELDS) / sizeof(FIELDS[0]),
        .on_apply    = on_apply,
    };

    return settings_manager_register(&DESC);
}
