/**
 * @file lte_upstream_pppos_cli.c
 * @brief `lte` console command: status/signal/network/PPP/operator/IP
 *        summaries and the radio-quality + PSM/eDRX report; the JSON dump
 *        (`-j`) lives in lte_upstream_pppos_cli_json.c (section 1 split,
 *        2026-10-20).
 *
 * Moved verbatim from lte_upstream_pppos.c (§1 split). Engine state it
 * reads (event group, DCE handle) comes from lte_upstream_pppos_private.h.
 * No logging here, so no TAG (§10: the component TAG lives in the engine).
 */

#include <stdio.h>
#include <string.h>

#include "sdkconfig.h"

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"

#include "esp_console.h"
#include "cmdline_manager.h"
#include "esp_err.h"
#include "esp_netif.h"

#include "lte_upstream_pppos.h"
#include "cJSON.h"

#include "lte_upstream_pppos_private.h"

#if CONFIG_PPP_SUPPORT
#include "esp_modem_api.h"
#endif

/* -----------------------------------------------------------------------
 * PSM T3412/T3324 timer decoder (3GPP TS 24.008 Table 10.5.163a/172)
 * Input : 8-char binary string e.g. "00100001"
 * Returns: seconds, or -1 if deactivated.
 * ----------------------------------------------------------------------- */
int32_t psm_decode_timer(const char *bits8)
{
    if (!bits8 || strlen(bits8) < 8) { return -1; }
    int unit_bits = ((bits8[0]-'0')<<2)|((bits8[1]-'0')<<1)|(bits8[2]-'0');
    int value = 0;
    for (int i = 3; i < 8; i++) { value = (value << 1) | (bits8[i] - '0'); }
    if (unit_bits == 7) { return -1; } /* deactivated */
    static const int32_t t3412_sec[] = { 10*60, 3600, 10*3600, 2, 30, 60, 320*3600, -1 };
    return t3412_sec[unit_bits] * value;
}

static void psm_print_duration(int32_t secs)
{
    if (secs < 0)  { printf("deactivated"); return; }
    if (secs == 0) { printf("0 s"); return; }
    int h = secs / 3600;  secs %= 3600;
    int m = secs / 60;    secs %= 60;
    if (h) printf("%dh ", h);
    if (m) printf("%dm ", m);
    if (secs || (!h && !m)) printf("%ds", (int)secs);
}

static int cmd_lte_body(int argc, char **argv);

/* `-j` and `-q` query the modem live: they run under the DCE lifetime lock
 * so a supervisor restart cannot destroy the DCE underneath them
 * (2026-10-16). Everything else reads cached state. */
static int cmd_lte(int argc, char **argv)
{
#if CONFIG_PPP_SUPPORT
    bool live = argc >= 2 &&
                (strcmp(argv[1], "-j") == 0 || strcmp(argv[1], "-q") == 0);

    if (live && !lte_dce_lock(2000))
    {
        if (strcmp(argv[1], "-j") == 0)
        {
            /* the engine is restarting or never started: still one JSON
             * line for the tooling */
            printf("{\"stage\":\"%s\",\"sim\":\"%s\",\"modem_available\":false,"
                   "\"busy\":true}\n",
                   lte_upstream_pppos_stage_str(),
                   lte_upstream_pppos_sim_str(lte_upstream_pppos_sim_state()));
            return 0;
        }

        printf("lte -q: modem busy (session restarting)\n");
        return 1;
    }

    int ret = cmd_lte_body(argc, argv);

    if (live)
    {
        lte_dce_unlock();
    }

    return ret;
#else
    return cmd_lte_body(argc, argv);
#endif
}

static int cmd_lte_body(int argc, char **argv)
{
    if (argc < 2)
    {
        printf("Usage: lte -s | -r | -n | -p | -o | -i | -q | -j\n");
        printf("  -s  full status\n");
        printf("  -r  signal quality (RSSI/BER)\n");
        printf("  -n  network attachment\n");
        printf("  -p  PPP connection status\n");
        printf("  -o  operator name\n");
        printf("  -i  current IP address\n");
        printf("  -q  radio quality + PSM/eDRX power-saving state\n");
        printf("  -j  all parameters as JSON\n");
        return 0;
    }

    const char *flag = argv[1];

    lte_status_t st = {0};
    esp_err_t err = lte_upstream_pppos_get_status(&st);

    if (err == ESP_ERR_NOT_SUPPORTED)
    {
        printf("LTE: PPP support not compiled in\n");
        return 1;
    }

    /* -i works before the monitor has run; uses event bits directly */
    if (strcmp(flag, "-i") == 0)
    {
        if (!s_evt)
        {
            printf("No IP (LTE not started)\n");
            return 0;
        }
        EventBits_t bits = xEventGroupGetBits(s_evt);
        if ((bits & BIT_CONNECTED) && !(bits & BIT_DISCONNECTED))
        {
            printf("IP: " IPSTR "\n", IP2STR(&st.current_ip));
        }
        else
        {
            const char *reason =
                (bits & BIT_NETWORK_DETACHED) ? "network detached" :
                (bits & BIT_DISCONNECTED)     ? "PPP disconnected" :
                                                "connecting";
            printf("No IP (%s)\n", reason);
        }
        return 0;
    }

    /* -j works at any stage – queries modem directly for debug info */
    if (strcmp(flag, "-j") == 0)
    {
        return lte_cli_print_json(st, err); /* lte_upstream_pppos_cli_json.c */
    }

    if (err == ESP_ERR_INVALID_STATE || !st.valid)
    {
        if (!s_evt)
        {
            printf("LTE: not started\n");
        }
        else
        {
            EventBits_t bits = xEventGroupGetBits(s_evt);
            const char *ppp =
                (bits & BIT_CONNECTED)    ? "connected" :
                (bits & BIT_DISCONNECTED) ? "disconnected" :
                                            "connecting";
            const char *net =
                (bits & BIT_NETWORK_DETACHED) ? ", network detached" : "";
            printf("LTE: starting up (PPP %s%s) – signal data available after first monitor poll (~15s)\n",
                   ppp, net);
        }
        return 1;
    }

    if (strcmp(flag, "-r") == 0)
    {
        if (st.rssi == 99)
        {
            printf("RSSI: unknown\n");
        }
        else
        {
            printf("RSSI: %d (%d dBm), BER: %d\n", st.rssi, st.rssi_dbm, st.ber);
        }
        return 0;
    }

    if (strcmp(flag, "-n") == 0)
    {
        printf("Network: %s\n", st.attached ? "attached" : "detached");
        return 0;
    }

    if (strcmp(flag, "-p") == 0)
    {
        printf("PPP: %s\n", st.ppp_connected ? "connected" : "disconnected");
        return 0;
    }

    if (strcmp(flag, "-o") == 0)
    {
        if (st.operator_name[0] != '\0')
        {
            printf("Operator: %s (act=%d)\n", st.operator_name, st.operator_act);
        }
        else
        {
            printf("Operator: (not yet queried)\n");
        }
        return 0;
    }

    if (strcmp(flag, "-s") == 0)
    {
        printf("--- LTE Status ---\n");

        if (st.rssi == 99)
        {
            printf("  Signal   : unknown\n");
        }
        else
        {
            printf("  Signal   : RSSI=%d (%d dBm)  BER=%d\n", st.rssi, st.rssi_dbm, st.ber);
        }

        printf("  Network  : %s\n", st.attached ? "attached" : "detached");
        printf("  Net type : %s\n", st.network_type[0] ? st.network_type : "(not yet queried)");
        printf("  PPP      : %s\n", st.ppp_connected ? "connected" : "disconnected");

        if (st.operator_name[0] != '\0')
        {
            printf("  Operator : %s  (act=%d)\n", st.operator_name, st.operator_act);
        }
        else
        {
            printf("  Operator : (not yet queried)\n");
        }

        return 0;
    }

    if (strcmp(flag, "-q") == 0)
    {
        if (!s_dce)
        {
            printf("lte -q: modem not running\n");
            return 1;
        }

        char resp[256];

        /* --- Extended signal quality --- */
        printf("--- Radio Quality ---\n");
        memset(resp, 0, sizeof(resp));
        if (esp_modem_at(s_dce, "AT+QCSQ", resp, 3000) == ESP_OK)
        {
            char *p = resp; while (*p == '\r' || *p == '\n' || *p == ' ') p++;
            printf("  QCSQ     : %s\n", p);
            int rsrp = 0, sinr = 0, rsrq = 0;
            if (sscanf(resp, "+QCSQ: \"%*[^\"]\",%*d,%d,%d,%d", &rsrp, &sinr, &rsrq) == 3)
            {
                printf("  RSRP     : %d dBm    (good > -100)\n", rsrp);
                /* BG95 SINR unit = 0.2 dB; actual dB = raw * 0.2 */
                printf("  SINR     : %.1f dB  (good > 0, raw=%d)\n", sinr * 0.2f, sinr);
                printf("  RSRQ     : %d dB    (good > -15)\n",  rsrq);
                if (rsrp < -110) printf("  WARNING  : RSRP very low - poor coverage may limit speed\n");
                if (sinr < 0)    printf("  WARNING  : Negative SINR - heavy interference\n");
            }
        }
        else
        {
            printf("  QCSQ     : (not supported)\n");
        }

        memset(resp, 0, sizeof(resp));
        if (esp_modem_at(s_dce, "AT+QENG=\"servingcell\"", resp, 3000) == ESP_OK)
        {
            char *p = resp; while (*p == '\r' || *p == '\n' || *p == ' ') p++;
            printf("  QENG     : %s\n", p);
        }

        /* --- PSM --- */
        printf("\n--- PSM (Power Saving Mode) ---\n");
        memset(resp, 0, sizeof(resp));
        if (esp_modem_at(s_dce, "AT+CPSMS?", resp, 3000) == ESP_OK)
        {
            char *p = resp; while (*p == '\r' || *p == '\n' || *p == ' ') p++;
            printf("  CPSMS    : %s\n", p);
            int mode = -1;
            char tau_bits[16] = {0}, act_bits[16] = {0};
            sscanf(resp, "+CPSMS: %d,,\"%*[^\"]\",\"%15[^\"]\",\"%15[^\"]\"",
                   &mode, tau_bits, act_bits);
            if (mode < 0) sscanf(resp, "+CPSMS: %d", &mode);
            printf("  Mode     : %s\n", mode == 1 ? "ENABLED" :
                                        mode == 0 ? "disabled" : "unknown");
            if (tau_bits[0])
            {
                int32_t tau_s = psm_decode_timer(tau_bits);
                printf("  TAU T3412: %s -> ", tau_bits);
                psm_print_duration(tau_s);
                printf(" (modem sleeps between these periods)\n");
            }
            if (act_bits[0])
            {
                int32_t act_s = psm_decode_timer(act_bits);
                printf("  Active T3324: %s -> ", act_bits);
                psm_print_duration(act_s);
                printf(" (modem stays awake after TAU for this long)\n");
                if (act_s >= 0 && act_s < 10)
                    printf("  WARNING  : Active time < 10s - PSM may kill throughput on first TX\n");
            }
            if (mode == 1)
                printf("  TIP      : Disable PSM with AT+CPSMS=0 to maximise throughput\n");
        }
        else
        {
            printf("  CPSMS    : (not supported)\n");
        }

        /* --- eDRX --- */
        printf("\n--- eDRX (extended Discontinuous Reception) ---\n");
        memset(resp, 0, sizeof(resp));
        if (esp_modem_at(s_dce, "AT+CEDRXRDP", resp, 3000) == ESP_OK)
        {
            char *p = resp; while (*p == '\r' || *p == '\n' || *p == ' ') p++;
            printf("  CEDRXRDP : %s\n", p);
            int act_type = -1;
            char nw_edrx[8] = {0}, ptw[8] = {0};
            /* Try full 4-field form first; fall back to single-int form (+CEDRXRDP: 0) */
            bool edrx_full = (sscanf(resp, "+CEDRXRDP: %d,\"%*[^\"]\",\"%7[^\"]\",\"%7[^\"]\"",
                                     &act_type, nw_edrx, ptw) == 3);
            if (!edrx_full)
            {
                sscanf(resp, "+CEDRXRDP: %d", &act_type);
            }
            if (!edrx_full || nw_edrx[0] == '\0' || strcmp(nw_edrx, "0000") == 0)
            {
                printf("  eDRX     : not negotiated / disabled by network\n");
            }
            else
            {
                int n = 0;
                for (int i = 0; i < 4; i++) n = (n << 1) | (nw_edrx[i] - '0');
                float cycle_s = (float)(1 << n) * 10.24f;
                printf("  NW eDRX cycle : %.1f s\n", cycle_s);
                if (cycle_s > 20.0f)
                    printf("  WARNING  : Long eDRX cycle (%.0fs) adds latency/stall on first packet\n",
                           cycle_s);
            }
        }
        else
        {
            printf("  CEDRXRDP : (not supported)\n");
        }

        return 0;
    }

    printf("lte: unknown flag '%s'. Use -s, -r, -n, -p, -o, -i, -q or -j\n", flag);
    return 1;
}

void lte_upstream_pppos_console_register(void)
{
    static bool registered = false;
    if (registered)
    {
        return;
    }
    registered = true;

    const esp_console_cmd_t cmd = {
        .command = "lte",
        .help    = "LTE modem status. Flags: -s full status, -r signal/RSSI, -n network attachment, -p PPP status, -o operator, -i IP address, -q radio quality/PSM/eDRX, -j JSON",
        .hint    = "-s|-r|-n|-p|-o|-i|-q|-j",
        .func    = &cmd_lte,
    };
    (void)cmdline_manager_register(&cmd);
}
