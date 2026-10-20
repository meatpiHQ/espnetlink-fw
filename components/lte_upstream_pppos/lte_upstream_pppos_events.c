/**
 * @file lte_upstream_pppos_events.c
 * @brief The PPP status and IP event handlers of the LTE engine and their
 *        registration: moved verbatim from lte_upstream_pppos.c (standard
 *        section 1 split, 2026-10-20; the engine file had grown past 700
 *        lines). Shared engine state comes from lte_upstream_pppos_private.h.
 */
#include "lte_upstream_pppos.h"

#include "sdkconfig.h"

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"

#include "esp_err.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_netif_ppp.h"

#include "driver/gpio.h"

#include "dev_status_manager.h"
#include "hw_config.h"
#include "usb_dev_ethernet.h"

#include "lte_upstream_pppos_private.h"

#if CONFIG_PPP_SUPPORT

static const char *TAG = "lte_upstream_pppos"; /* §10: TAG == component dir */

static void on_ppp_changed(void *arg, esp_event_base_t event_base, int32_t event_id,
                           void *event_data)
{
    (void)arg;
    (void)event_base;
    (void)event_data;

    switch (event_id)
    {
    case NETIF_PPP_ERRORNONE:
        ESP_LOGI(TAG, "PPP status: OK");
        break;
    case NETIF_PPP_ERRORPARAM:
        ESP_LOGE(TAG, "PPP error: invalid parameter");
        break;
    case NETIF_PPP_ERROROPEN:
        ESP_LOGE(TAG, "PPP error: unable to open session");
        break;
    case NETIF_PPP_ERRORDEVICE:
        ESP_LOGE(TAG, "PPP error: invalid I/O device");
        break;
    case NETIF_PPP_ERRORALLOC:
        ESP_LOGE(TAG, "PPP error: alloc failed");
        break;
    case NETIF_PPP_ERRORUSER:
        ESP_LOGI(TAG, "PPP status: user interrupt (expected during mode changes/stop)");
        break;
    case NETIF_PPP_ERRORCONNECT:
        ESP_LOGW(TAG, "PPP error: connection lost");
        break;
    case NETIF_PPP_ERRORAUTHFAIL:
        ESP_LOGE(TAG, "PPP error: auth failed (check APN/user/pass and PPP auth config)");
        break;
    case NETIF_PPP_ERRORPROTOCOL:
        ESP_LOGE(TAG, "PPP error: protocol error");
        break;
    case NETIF_PPP_ERRORPEERDEAD:
        ESP_LOGE(TAG, "PPP error: peer not responding (timeout)");
        break;
    case NETIF_PPP_ERRORIDLETIMEOUT:
        ESP_LOGW(TAG, "PPP error: idle timeout");
        break;
    case NETIF_PPP_ERRORCONNECTTIME:
        ESP_LOGE(TAG, "PPP error: connect time");
        break;
    case NETIF_PPP_ERRORLOOPBACK:
        ESP_LOGE(TAG, "PPP error: loopback");
        break;
    default:
        ESP_LOGI(TAG, "PPP status event %ld", (long)event_id);
        break;
    }
}

static void on_ip_event(void *arg, esp_event_base_t event_base, int32_t event_id,
                        void *event_data)
{
    (void)arg;
    (void)event_base;

    if (event_id == IP_EVENT_PPP_GOT_IP)
    {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        esp_netif_t *netif = event->esp_netif;

        esp_netif_dns_info_t dns_info;
        uint32_t dns_main_addr = 0;

        gpio_set_level(LED_RED_PIN, 0); /* active-low: LED ON */
        ESP_LOGI(TAG, "PPP GOT IP");
        ESP_LOGI(TAG, "IP      : " IPSTR, IP2STR(&event->ip_info.ip));
        ESP_LOGI(TAG, "Netmask : " IPSTR, IP2STR(&event->ip_info.netmask));
        ESP_LOGI(TAG, "Gateway : " IPSTR, IP2STR(&event->ip_info.gw));
        if (esp_netif_get_dns_info(netif, ESP_NETIF_DNS_MAIN, &dns_info) == ESP_OK)
        {
            ESP_LOGI(TAG, "DNS1    : " IPSTR, IP2STR(&dns_info.ip.u_addr.ip4));
            dns_main_addr = dns_info.ip.u_addr.ip4.addr;
        }
        if (esp_netif_get_dns_info(netif, ESP_NETIF_DNS_BACKUP, &dns_info) == ESP_OK)
        {
            ESP_LOGI(TAG, "DNS2    : " IPSTR, IP2STR(&dns_info.ip.u_addr.ip4));
        }

        portENTER_CRITICAL(&s_status_mux);
        s_status.current_ip = event->ip_info.ip;
        portEXIT_CRITICAL(&s_status_mux);

        if (s_enable_usb_share)
        {
            esp_err_t share_err = usb_dev_ethernet_enable_sharing(dns_main_addr);
            if (share_err != ESP_OK)
            {
                ESP_LOGW(TAG, "usb_dev_ethernet_enable_sharing failed: %s",
                         esp_err_to_name(share_err));
            }
        }

        /* Sync system clock from modem network time (runs in a short-lived
         * task because AT commands block and event handlers must be fast) */
        xTaskCreate(lte_time_sync_task, "lte_tsync", 3072, NULL, 5, NULL);

        if (s_evt)
        {
            xEventGroupClearBits(s_evt, BIT_DISCONNECTED);
            xEventGroupSetBits(s_evt, BIT_CONNECTED);
        }

        /* ESPNetLink: publish the WAN uplink into dev_status. The
         * eth_connected bit's WiCAN semantic is "the uplink this dongle
         * provides" (their usb_host side sets it for THIS device's
         * RNDIS): on the dongle itself, LTE PPP is that same uplink.
         * Consumers gating on DEV_STATUS_NETWORK_CONNECTED_MASK
         * (vpn_manager, ha_webhooks, /api/status network_connected)
         * work unmodified. */
        dev_status_manager_set(DEV_STATUS_BIT_ETH_CONNECTED);
    }
    else if (event_id == IP_EVENT_PPP_LOST_IP)
    {
        gpio_set_level(LED_RED_PIN, 1); /* active-low: LED OFF */
        ESP_LOGW(TAG, "PPP LOST IP");
        portENTER_CRITICAL(&s_status_mux);
        s_status.current_ip.addr = 0;
        portEXIT_CRITICAL(&s_status_mux);
        if (s_evt)
        {
            xEventGroupClearBits(s_evt, BIT_CONNECTED);
            xEventGroupSetBits(s_evt, BIT_DISCONNECTED);
        }

        dev_status_manager_clear(DEV_STATUS_BIT_ETH_CONNECTED);
    }
}

esp_err_t lte_register_handlers(void)
{
    esp_err_t err;

    err = esp_event_handler_register(IP_EVENT, ESP_EVENT_ANY_ID, &on_ip_event, NULL);
    if (err != ESP_OK)
    {
        return err;
    }

    err = esp_event_handler_register(NETIF_PPP_STATUS, ESP_EVENT_ANY_ID, &on_ppp_changed, NULL);
    if (err != ESP_OK)
    {
        (void)esp_event_handler_unregister(IP_EVENT, ESP_EVENT_ANY_ID, &on_ip_event);
        return err;
    }

    return ESP_OK;
}

void lte_unregister_handlers(void)
{
    (void)esp_event_handler_unregister(IP_EVENT, ESP_EVENT_ANY_ID, &on_ip_event);
    (void)esp_event_handler_unregister(NETIF_PPP_STATUS, ESP_EVENT_ANY_ID, &on_ppp_changed);
}

#endif /* CONFIG_PPP_SUPPORT */
