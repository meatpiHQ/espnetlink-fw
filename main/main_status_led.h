/**
 * @file main_status_led.h
 * @brief The status-LED policy contract: device state in, one STATUS
 *        indication out. The policy itself (main_status_led_policy.c) is
 *        pure and host-tested (main/host_test); the gatherer, the poll
 *        task and the OTA glue live in main_status_led.c, the lifecycle
 *        calls in main_compose.h.
 *
 * The product has ONE LED visible outside the enclosure, the AW2023 RGB
 * that led_manager owns (the GPIO41 red LED is inside), so every device
 * state has to fit one light. Two orthogonal axes, the table in the root
 * README ("Status LED"):
 *
 *   COLOR   = the uplink   red solid     SIM missing / PIN needed / refused
 *                          red blink     link lost, the supervisor retries
 *                          amber         connecting (starting, registering,
 *                                        dialing)
 *                          green         uplink up (PPP has an IP; the WiFi
 *                                        STA when LTE is off)
 *                          blue          uplink up AND the VPN peer is up
 *   PATTERN = the GNSS     solid         no fix
 *                          breathe       fix
 *
 * Nothing to report (LTE off, no STA uplink) releases STATUS, so the
 * settings-defined idle indication shows (default brand cyan, the boot
 * color).
 */
#pragma once

#include <stdbool.h>

#include "led_manager.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Amber's green level (red is 255). The green die is far brighter than
 *  the red one, so equal levels read as lime, indistinguishable from the
 *  green "up" state; 64 showed as orange on the bench (2026-10-23),
 *  solid and breathing alike. */
#define STATUS_LED_AMBER_GREEN 64

/** The LTE uplink folded into what the LED can say. */
typedef enum
{
    STATUS_LED_LTE_OFF = 0,     /* disabled in settings, or unconfigured    */
    STATUS_LED_LTE_CONNECTING,  /* modem starting, registering, dialing     */
    STATUS_LED_LTE_CONNECTED,   /* PPP holds an IP                          */
    STATUS_LED_LTE_LOST,        /* PPP lost its IP, or the network detached */
    STATUS_LED_LTE_SIM_FAULT,   /* SIM missing, PIN needed, PIN refused     */
} status_led_lte_t;

typedef struct
{
    status_led_lte_t lte;
    bool sta_connected;   /* the WiFi station holds an IP                  */
    bool vpn_connected;   /* vpn_manager: peer handshake verified          */
    bool gps_fix;         /* a fresh GNSS fix (the gatherer debounces it)  */
} status_led_inputs_t;

/**
 * The STATUS indication for @p in. Returns false when STATUS should be
 * released (nothing to report: the idle indication shows); @p out is then
 * LED_MANAGER_OFF. Pure.
 */
bool status_led_policy(const status_led_inputs_t *in,
                       led_manager_state_t *out);

/**
 * Fold the LTE sources into one value: @p enabled is the boot-applied
 * `enabled` setting, @p stage the lte_upstream_pppos_stage_str() spelling
 * ("not_started" | "connecting" | "connected" | "ppp_disconnected" |
 * "network_detached"), @p sim_fault true for SIM missing / PIN needed /
 * PIN refused. A connected link beats a stale SIM verdict; an unknown
 * stage spelling counts as connecting. Pure.
 */
status_led_lte_t status_led_lte_from(bool enabled, const char *stage,
                                     bool sim_fault);

/* Names for the transition log and the tests. Pure. */
const char *status_led_color_name(const led_manager_state_t *s);
const char *status_led_mode_name(led_manager_mode_t mode);
const char *status_led_lte_name(status_led_lte_t lte);

#ifdef __cplusplus
}
#endif
