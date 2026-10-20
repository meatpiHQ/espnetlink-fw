#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "esp_netif.h"

#include "modem_manager.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    modem_mgr_config_t modem;

    const char *apn;
    const char *user;
    const char *pass;
    const char *pin;   // SIM PIN (NULL if PIN lock is disabled, which is the default for most IoT SIMs)

    bool init_modem_manager;

    int baud_rate;
    bool hw_flow_control;

    // If true, the module will call usb_dev_ethernet_enable_sharing() when PPP gets an IP.
    // This is optional glue for "LTE sharing over USB NCM".
    bool enable_usb_ncm_sharing;

    uint32_t connect_timeout_ms;
    uint32_t reg_timeout_ms;       /* LTE registration wait timeout in ms (0 = default 120 s) */

    /* If LTE registration times out, optionally issue a soft modem reboot.
     * AT+CFUN=1,1 triggers a full modem restart (Quectel BG95 and many others).
     * When enabled, the component will send the command once and then fail the
     * start attempt so the supervisor can retry from a clean state.
     */
    bool     reboot_on_reg_timeout;  /* default: false */
    uint32_t reboot_wait_ms;         /* delay after CFUN (0 = default 15000 ms) */

    bool use_cmux;                 /* true (default) = CMUX (PPP+AT), false = direct DATA mode
                                    * Direct mode gives higher throughput but AT commands are
                                    * unavailable while PPP is running (no signal monitor). */

    /* --- USB transport (alternative to UART) --------------------------------
     * When use_usb = true the component opens the modem's native USB CDC-ACM
     * port and uses it as the DTE instead of UART.  All other config fields
     * (apn, user, pass, pin, reg_timeout_ms, use_cmux, …) still apply.
     * The modem still needs to be powered on – modem_manager (UART) handles
     * that before the USB DTE is created.
     *
     * BG95 defaults:  vid=0x2C7C  pid=0x0095  usb_interface=2
     * Leave vid/pid/usb_interface at 0 to use those defaults.
     */
    bool     use_usb;            /* true = use BG95 USB CDC-ACM port instead of UART */
    uint16_t usb_vid;            /* USB Vendor ID  (0 = use 0x2C7C)  */
    uint16_t usb_pid;            /* USB Product ID (0 = use 0x0095)  */
    uint8_t  usb_interface;      /* CDC-ACM interface for AT/data port (0 = use 2) */
    int8_t   usb_sel_gpio;       /* GPIO to control USB MUX (-1 = not used)  */
    bool     usb_sel_level;      /* Logic level to assert on usb_sel_gpio    */
} lte_upstream_pppos_config_t;

// Snapshot of LTE modem status — filled by lte_upstream_pppos_get_status().
typedef struct {
    bool  valid;             // true once the monitor task has completed at least one poll
    int   rssi;              // AT+CSQ raw value (0-31, 99=unknown)
    int   rssi_dbm;          // dBm: rssi*2-113 (meaningless when rssi==99)
    int   ber;               // bit-error-rate class (0-7, 99=unknown)
    bool  attached;          // network attachment state (CEREG/CREG)
    bool  ppp_connected;     // true after IP_EVENT_PPP_GOT_IP, false after LOST_IP
    esp_ip4_addr_t current_ip; // last IP assigned by PPP; zeroed when lost
    char  operator_name[64]; // operator name from AT+COPS (empty until first query)
    int   operator_act;      // access technology (7=LTE, 2=UTRAN, etc.)
    char  network_type[32];  // human-readable from AT+QNWINFO: "CAT-M1", "NB-IoT", "LTE", "HSPA+", "GSM", etc.
} lte_status_t;

esp_err_t lte_upstream_pppos_start(const lte_upstream_pppos_config_t *cfg);

esp_err_t lte_upstream_pppos_wait_for_ip(uint32_t timeout_ms);

esp_err_t lte_upstream_pppos_stop(void);

// Copy the latest modem status into *out. Thread-safe (spinlock-protected).
// Returns ESP_ERR_INVALID_STATE if the monitor has not yet run.
esp_err_t lte_upstream_pppos_get_status(lte_status_t *out);

/* The SIM as the bring-up found it (2026-10-07, for the WiCAN's Quick
 * Setup checks: "SIM found / not found / PIN locked" before any attach).
 * Learned once per start from the SIM-ready wait (AT+CIMI) and the PIN
 * read; survives a failed attach, so a dongle with no SIM says so instead
 * of an empty status. */
typedef enum
{
    LTE_SIM_UNKNOWN = 0,   /* not looked yet (modem still starting)     */
    LTE_SIM_READY,         /* IMSI readable                             */
    LTE_SIM_MISSING,       /* no IMSI within the wait: absent or dead   */
    LTE_SIM_PIN,           /* the SIM wants a PIN this config lacks     */
    LTE_SIM_PIN_WRONG,     /* the SIM refused the PIN this config holds:
                              not retried until a new PIN is set
                              (2026-10-13; three wrong tries lock the SIM) */
} lte_sim_state_t;

lte_sim_state_t lte_upstream_pppos_sim_state(void);

/** "unknown" | "ready" | "missing" | "pin" | "pin_wrong": the wire
 *  spelling (pure). */
const char *lte_upstream_pppos_sim_str(lte_sim_state_t s);

/** Parse the modem's answer to AT+QPINC="SC" (`+QPINC: "SC",<pin left>,<puk
 *  left>`, BG95): the tries the SIM still allows. Pure; false when the
 *  answer carries no such line (the counters are then untouched). */
bool lte_upstream_pppos_qpinc_remaining(const char *resp, int *pin_left,
                                        int *puk_left);

/** Parse the modem's answer to AT+CBC (`+CBC: <bcs>,<bcl>,<voltage mV>`,
 *  BG95): the supply voltage at the module's VBAT pins, the only reading
 *  of the TPS62088 rail without a probe (the production test, 2026-10-14;
 *  `lte -j` carries it as `vbat_mv`). Pure; false when the answer carries
 *  no plausible voltage. */
bool lte_upstream_pppos_cbc_mv(const char *resp, int *mv);

/** Parse the modem's answer to AT+QTEMP: the hottest value it lists (the
 *  BG96 spelling `+QTEMP: <pmic>,<xo>,<pa>` and the BG95 one, one
 *  `+QTEMP: "<sensor>","<deg C>"` line per sensor; `lte -j` carries it as
 *  `modem_temp_c`). Pure; false when no temperature is present. */
bool lte_upstream_pppos_qtemp_c(const char *resp, int *temp_c);

/**
 * The dead-AT-channel rule (pure, host-tested): consecutive command
 * timeouts. An answer of any kind (OK or ERROR) resets the count; the
 * LTE_UPSTREAM_PPPOS_AT_DEAD_AFTER-th timeout in a row latches the channel dead until the
 * next bring-up resets it, and the engine power-cycles the modem instead of
 * waiting out its attach, operator-scan and CFUN timeouts (about 8 minutes
 * on a modem that stopped answering after a warm reboot, 2026-10-20).
 */
#define LTE_UPSTREAM_PPPOS_AT_DEAD_AFTER 5

typedef struct
{
    int  timeouts; /* consecutive timeouts so far */
    bool dead;     /* latched until lte_upstream_pppos_at_health_reset() */
} lte_upstream_pppos_at_health_t;

void lte_upstream_pppos_at_health_reset(lte_upstream_pppos_at_health_t *h);
/** Note one command result. Returns true exactly when the channel turns dead. */
bool lte_upstream_pppos_at_health_note(lte_upstream_pppos_at_health_t *h, bool timed_out);

/** The bring-up stage as one word (pure; the `lte -j` console spelling):
 *  "not_started" | "connecting" | "connected" | "ppp_disconnected" |
 *  "network_detached". */
const char *lte_upstream_pppos_stage_from(bool started, bool connected,
                                          bool disconnected, bool detached);

/** The current stage from the live event bits (never NULL). */
const char *lte_upstream_pppos_stage_str(void);

/**
 * Send a raw AT command to the modem and return the response.
 *
 * Requires CMUX mode (use_cmux=true) so an AT channel is available
 * while PPP is running.  Thread-safe.
 *
 * @param cmd        AT command string (e.g. "AT+QLTS=2")
 * @param resp       Buffer for response text (NUL-terminated)
 * @param resp_len   Size of resp buffer
 * @param timeout_ms Timeout in milliseconds
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if DCE unavailable.
 */
esp_err_t lte_upstream_pppos_send_at(const char *cmd, char *resp,
                                     size_t resp_len, uint32_t timeout_ms);

/**
 * @brief Check whether the system clock has been synchronised from modem
 *        network time (AT+QLTS=2 / NITZ).
 *
 * @return true if settimeofday() has been called at least once with
 *         a valid modem timestamp, false otherwise.
 */
bool lte_upstream_pppos_is_time_synced(void);

/**
 * @brief Mark system time as synchronised (e.g. after a manual settimeofday).
 */
void lte_upstream_pppos_mark_time_synced(void);

// Register the `lte` console command. Called by usb_cli_console.
void lte_upstream_pppos_console_register(void);

/** Register `GET /api/lte` (web UI status page; §9.1 feature route).
 *  Called by main in HTTP-bearing compositions. */
esp_err_t lte_upstream_pppos_register_http(void);

/* -----------------------------------------------------------------------
 * Settings (standard §4.1: descriptor "lte_upstream_pppos" in
 * lte_upstream_pppos_settings.c)
 * ----------------------------------------------------------------------- */

/** Boot-applied configuration (reboot-to-apply; §4.2). */
typedef struct
{
    bool enabled;           /* legacy LTE_ENABLED */
    char apn[64];           /* legacy APN         */
    char apn_user[33];      /* legacy APN_USER    */
    char apn_password[33];  /* legacy APN_PASS    */
    char apn_pin[9];        /* legacy APN_PIN     */
    bool ncm_share;         /* legacy NCM_SHARE   */
    bool cli;               /* §6b console-commands gate */
} lte_upstream_pppos_settings_t;

/** Register the "lte_upstream_pppos" settings descriptor. Called by main
 *  between settings_manager_init() and settings_manager_start(). */
esp_err_t lte_upstream_pppos_register_settings(void);

/** Boot-applied settings (valid after the settings apply pass). */
const lte_upstream_pppos_settings_t *lte_upstream_pppos_settings(void);
bool lte_upstream_pppos_settings_is_configured(void);

#ifdef __cplusplus
}
#endif
