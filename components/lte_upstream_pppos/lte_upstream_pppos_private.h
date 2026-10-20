/**
 * @file lte_upstream_pppos_private.h
 * @brief Internals shared between lte_upstream_pppos.c and the files split
 *        out of it per §1 (lte_upstream_pppos_cli.c,
 *        lte_upstream_pppos_monitor.c). Not public API.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "sdkconfig.h"

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"

#include "esp_err.h"

#include "lte_upstream_pppos.h"

#if CONFIG_PPP_SUPPORT
#include "esp_modem_api.h"
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* PPP/link state event group + bits (defined in lte_upstream_pppos.c) */
extern EventGroupHandle_t s_evt;
extern const EventBits_t BIT_CONNECTED;
extern const EventBits_t BIT_DISCONNECTED;
extern const EventBits_t BIT_NETWORK_DETACHED;

#if CONFIG_PPP_SUPPORT
/* Engine state (defined in lte_upstream_pppos.c) */
extern esp_modem_dce_t *s_dce;          /* NULL when stopped */
extern volatile bool s_monitor_running;
extern TaskHandle_t s_monitor_task;
extern volatile bool s_supervisor_running;
extern volatile bool s_stop_requested;
extern TaskHandle_t s_supervisor_task;
extern volatile bool s_time_synced;
extern portMUX_TYPE s_status_mux;
extern lte_status_t s_status;           /* protected by s_status_mux */
extern lte_upstream_pppos_config_t s_saved_cfg;

/* lte_upstream_pppos.c: engine lifecycle used by the supervisor task */
esp_err_t lte_inner_start(const lte_upstream_pppos_config_t *cfg);
void lte_inner_stop(void);

/* lte_upstream_pppos_cli.c / lte_upstream_pppos_cli_json.c: the `lte`
 * command's shared pieces (the PSM timer decoder, the -j JSON document) */
int32_t psm_decode_timer(const char *bits8);
int lte_cli_print_json(lte_status_t st, esp_err_t status_err);

/* lte_upstream_pppos_events.c: the PPP status and IP event handlers */
esp_err_t lte_register_handlers(void);
void lte_unregister_handlers(void);
extern bool s_enable_usb_share;   /* lte_upstream_pppos.c; read on GOT_IP */

/* lte_upstream_pppos.c: what the bring-up learned about the SIM (the
 * attach wait in _at.c reports it; GET /api/lte and the health show it) */
void lte_sim_note(lte_sim_state_t s);

/* lte_upstream_pppos.c: the DCE lifetime lock. Hold it around any use of
 * s_dce from outside the engine's own tasks (console commands, send_at);
 * lte_inner_stop holds it while it destroys the DCE. false = busy, or the
 * engine never started (then there is no DCE either). Recursive. */
bool lte_dce_lock(uint32_t timeout_ms);
void lte_dce_unlock(void);

/* lte_upstream_pppos_at.c: the dead-AT-channel rule applied to the engine's
 * own commands (the SIM wait, the attach loop, the configuration commands,
 * the monitor). lte_at_note() feeds every result; lte_at_dead() is latched
 * until lte_inner_start() calls lte_at_health_restart(); s_at_dead wakes the
 * supervisor, which power-cycles the modem and restarts at once. Console
 * queries do not feed it (they have their own bound). */
void lte_at_note(esp_err_t err);
bool lte_at_dead(void);
void lte_at_health_restart(void);
extern volatile bool s_at_dead;

/* lte_upstream_pppos_at.c: SIM readiness + attach/registration wait */
esp_err_t wait_for_cellular_attach(esp_modem_dce_t *dce, uint32_t timeout_ms,
                                   const char *pin,
                                   bool reboot_on_timeout,
                                   uint32_t reboot_wait_ms);

/* lte_upstream_pppos_monitor.c: task entry + creation helpers */
void lte_time_sync_task(void *arg);
TaskHandle_t lte_monitor_start(void);
TaskHandle_t lte_supervisor_start(void);
#endif /* CONFIG_PPP_SUPPORT */

#ifdef __cplusplus
}
#endif
