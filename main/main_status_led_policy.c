/**
 * @file main_status_led_policy.c
 * @brief PURE status-LED policy: device state in, STATUS indication out.
 *        No RTOS, no I2C, no component calls (main/host_test runs it on
 *        the host). The table is in main_status_led.h.
 *
 * Why the shape: faults keep a fixed pattern (the GNSS never modulates
 * red), so a red light always means "the uplink needs attention" and the
 * blink says whether the device is retrying by itself (slow blink) or
 * waiting for a person (solid). Everything else carries the fix as the
 * pattern, which is the pair the field asks about first: "is it online,
 * and does it know where it is".
 *
 * Single-color states drive their channel at 255. The connecting state is
 * amber (red 255, green STATUS_LED_AMBER_GREEN): the green die is far
 * brighter than the red one, so equal levels read as lime and could not be
 * told from the green "up" state. Bench 2026-10-23: the AW2023 pattern
 * engine holds that ratio through a breath, so amber keeps its hue with a
 * fix too.
 */
#include "main_status_led.h"

#include <stddef.h>
#include <string.h>

#define LVL 255

static void set_rgb(led_manager_state_t *out, led_manager_mode_t mode,
                    uint8_t r, uint8_t g, uint8_t b)
{
    out->mode = mode;
    out->r = r;
    out->g = g;
    out->b = b;
}

static led_manager_mode_t fix_pattern(bool gps_fix)
{
    return gps_fix ? LED_MANAGER_BREATHE : LED_MANAGER_SOLID;
}

/* uplink up: green, or blue once the VPN peer is up */
static void uplink_up(bool vpn_connected, bool gps_fix,
                      led_manager_state_t *out)
{
    if (vpn_connected)
    {
        set_rgb(out, fix_pattern(gps_fix), 0, 0, LVL);
    }
    else
    {
        set_rgb(out, fix_pattern(gps_fix), 0, LVL, 0);
    }
}

bool status_led_policy(const status_led_inputs_t *in,
                       led_manager_state_t *out)
{
    switch (in->lte)
    {
        case STATUS_LED_LTE_SIM_FAULT:
            set_rgb(out, LED_MANAGER_SOLID, LVL, 0, 0);
            return true;

        case STATUS_LED_LTE_LOST:
            set_rgb(out, LED_MANAGER_BLINK_SLOW, LVL, 0, 0);
            return true;

        case STATUS_LED_LTE_CONNECTED:
            uplink_up(in->vpn_connected, in->gps_fix, out);
            return true;

        case STATUS_LED_LTE_CONNECTING:
            set_rgb(out, fix_pattern(in->gps_fix), LVL,
                    STATUS_LED_AMBER_GREEN, 0);
            return true;

        case STATUS_LED_LTE_OFF:
        default:
            break;
    }

    /* LTE off: the WiFi station is the uplink when it holds an IP; a
       station that is merely configured says nothing (the stock mode has
       STA with no network, which would read as "connecting" forever) */
    if (in->sta_connected)
    {
        uplink_up(in->vpn_connected, in->gps_fix, out);
        return true;
    }

    set_rgb(out, LED_MANAGER_OFF, 0, 0, 0);
    return false;
}

status_led_lte_t status_led_lte_from(bool enabled, const char *stage,
                                     bool sim_fault)
{
    if (!enabled)
    {
        return STATUS_LED_LTE_OFF;
    }

    if (stage != NULL && strcmp(stage, "connected") == 0)
    {
        return STATUS_LED_LTE_CONNECTED;
    }

    if (sim_fault)
    {
        return STATUS_LED_LTE_SIM_FAULT;
    }

    if (stage != NULL && (strcmp(stage, "ppp_disconnected") == 0 ||
                          strcmp(stage, "network_detached") == 0))
    {
        return STATUS_LED_LTE_LOST;
    }

    return STATUS_LED_LTE_CONNECTING; /* not_started, connecting, unknown */
}

const char *status_led_color_name(const led_manager_state_t *s)
{
    if (s->mode == LED_MANAGER_OFF || (s->r == 0 && s->g == 0 && s->b == 0))
    {
        return "off";
    }

    bool r = s->r > 0;
    bool g = s->g > 0;
    bool b = s->b > 0;

    if (r && g && b)
    {
        return "white";
    }
    if (r && g)
    {
        return "amber";
    }
    if (g && b)
    {
        return "cyan";
    }
    if (r && b)
    {
        return "magenta";
    }
    if (r)
    {
        return "red";
    }
    if (g)
    {
        return "green";
    }

    return "blue";
}

const char *status_led_mode_name(led_manager_mode_t mode)
{
    switch (mode)
    {
        case LED_MANAGER_SOLID:      return "solid";
        case LED_MANAGER_BLINK_SLOW: return "blink_slow";
        case LED_MANAGER_BLINK_FAST: return "blink_fast";
        case LED_MANAGER_BREATHE:    return "breathe";
        default:                     return "off";
    }
}

const char *status_led_lte_name(status_led_lte_t lte)
{
    switch (lte)
    {
        case STATUS_LED_LTE_CONNECTING: return "connecting";
        case STATUS_LED_LTE_CONNECTED:  return "connected";
        case STATUS_LED_LTE_LOST:       return "lost";
        case STATUS_LED_LTE_SIM_FAULT:  return "sim_fault";
        default:                        return "off";
    }
}
