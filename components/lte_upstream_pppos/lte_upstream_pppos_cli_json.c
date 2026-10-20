/**
 * @file lte_upstream_pppos_cli_json.c
 * @brief `lte -j`: the whole modem state as one JSON line (cached status,
 *        then the live AT queries through live_at()). Moved verbatim from
 *        lte_upstream_pppos_cli.c (standard section 1 split, 2026-10-20:
 *        the command file had reached 702 lines). psm_decode_timer() is
 *        shared with the `-q` report and stays in the command file.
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

#if CONFIG_PPP_SUPPORT
/* One live AT query of `lte -j`. A modem whose AT channel has died (every
 * command timing out: a UART break corrupting the DTE, bench 2026-10-20)
 * must not cost one timeout per query, each queued behind the engine's own
 * timing-out commands: the first ESP_ERR_TIMEOUT marks the modem
 * unresponsive and every later query is skipped (ESP_ERR_INVALID_STATE,
 * the field stays null). */
static esp_err_t live_at(esp_modem_dce_t *dce, const char *cmd, char *resp,
                         int timeout_ms, bool *unresponsive)
{
    if (*unresponsive)
    {
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err = esp_modem_at(dce, cmd, resp, timeout_ms);

    if (err == ESP_ERR_TIMEOUT)
    {
        *unresponsive = true;
    }

    return err;
}
#endif

int lte_cli_print_json(lte_status_t st, esp_err_t status_err)
{
    (void)status_err;

    /* Strip double-quote characters from a string in-place so raw AT
     * responses don't produce ugly escaped quotes in the JSON output. */
    #define STRIP_QUOTES(s) do { \
        char *_r = (s), *_w = (s); \
        while (*_r) { if (*_r != '"') *_w++ = *_r; _r++; } \
        *_w = '\0'; \
    } while(0)

    cJSON *root = cJSON_CreateObject();
    if (!root)
    {
        printf("{\"error\":\"out of memory\"}\n");
        return 1;
    }

    /* --- stage / state (the one spelling GET /api/lte uses too) --- */
    cJSON_AddStringToObject(root, "stage", lte_upstream_pppos_stage_str());
    /* the SIM as the bring-up found it (sim_status below is the live
     * AT+CPIN? answer; this one is also there without a console) */
    cJSON_AddStringToObject(root, "sim", lte_upstream_pppos_sim_str(
                                             lte_upstream_pppos_sim_state()));

    /* --- cached monitor status (may be all-zero if monitor hasn't run) --- */
    cJSON_AddBoolToObject(root, "status_valid", st.valid);
    cJSON_AddNumberToObject(root, "rssi", st.rssi);
    cJSON_AddNumberToObject(root, "rssi_dbm", st.rssi_dbm);
    cJSON_AddNumberToObject(root, "ber", st.ber);
    cJSON_AddBoolToObject(root, "attached", st.attached);
    cJSON_AddBoolToObject(root, "ppp_connected", st.ppp_connected);

    char ip_str[16];
    snprintf(ip_str, sizeof(ip_str), IPSTR, IP2STR(&st.current_ip));
    cJSON_AddStringToObject(root, "ip", ip_str);

    cJSON_AddStringToObject(root, "operator", st.operator_name);
    cJSON_AddNumberToObject(root, "operator_act", st.operator_act);
    cJSON_AddStringToObject(root, "network_type",
                            st.network_type[0] ? st.network_type : "");

    /* --- live AT queries (work any time the DCE exists, even before PPP) --- */
#if CONFIG_PPP_SUPPORT
    cJSON_AddBoolToObject(root, "modem_available", s_dce != NULL);
    if (s_dce)
    {
        char resp[256];
        bool unresponsive = false;

        /* SIM IMSI */
        memset(resp, 0, sizeof(resp));
        if (live_at(s_dce, "AT+CIMI", resp, 2000, &unresponsive) == ESP_OK && resp[0])
            cJSON_AddStringToObject(root, "imsi", resp);
        else
            cJSON_AddNullToObject(root, "imsi");

        /* SIM ICCID */
        memset(resp, 0, sizeof(resp));
        if (live_at(s_dce, "AT+CCID", resp, 2000, &unresponsive) == ESP_OK && resp[0])
        {
            /* Strip +CCID: prefix if present */
            char *p = resp;
            if (strncmp(p, "+CCID: ", 7) == 0) p += 7;
            while (*p == ' ') p++;
            cJSON_AddStringToObject(root, "iccid", p);
        }
        else
            cJSON_AddNullToObject(root, "iccid");

        /* IMEI */
        memset(resp, 0, sizeof(resp));
        if (live_at(s_dce, "AT+GSN", resp, 2000, &unresponsive) == ESP_OK && resp[0])
            cJSON_AddStringToObject(root, "imei", resp);
        else
            cJSON_AddNullToObject(root, "imei");

        /* Modem model */
        memset(resp, 0, sizeof(resp));
        if (live_at(s_dce, "AT+CGMM", resp, 2000, &unresponsive) == ESP_OK && resp[0])
            cJSON_AddStringToObject(root, "modem_model", resp);

        /* Firmware version */
        memset(resp, 0, sizeof(resp));
        if (live_at(s_dce, "AT+QGMR", resp, 2000, &unresponsive) == ESP_OK && resp[0])
            cJSON_AddStringToObject(root, "modem_fw", resp);

        /* Supply voltage at the modem's VBAT pins (the TPS62088 rail)
         * and the hottest modem sensor: the production test's only
         * rail reading without a probe (2026-10-14) */
        memset(resp, 0, sizeof(resp));
        if (live_at(s_dce, "AT+CBC", resp, 2000, &unresponsive) == ESP_OK)
        {
            int mv = 0;
            if (lte_upstream_pppos_cbc_mv(resp, &mv))
                cJSON_AddNumberToObject(root, "vbat_mv", mv);
        }

        memset(resp, 0, sizeof(resp));
        if (live_at(s_dce, "AT+QTEMP", resp, 2000, &unresponsive) == ESP_OK)
        {
            int temp_c = 0;
            if (lte_upstream_pppos_qtemp_c(resp, &temp_c))
                cJSON_AddNumberToObject(root, "modem_temp_c", temp_c);
        }

        /* SIM PIN status */
        memset(resp, 0, sizeof(resp));
        if (live_at(s_dce, "AT+CPIN?", resp, 2000, &unresponsive) == ESP_OK && resp[0])
        {
            char *p = resp;
            if (strncmp(p, "+CPIN: ", 7) == 0) p += 7;
            cJSON_AddStringToObject(root, "sim_status", p);
        }
        else
            cJSON_AddNullToObject(root, "sim_status");

        /* Registration state: CEREG */
        memset(resp, 0, sizeof(resp));
        if (live_at(s_dce, "AT+CEREG?", resp, 2000, &unresponsive) == ESP_OK && resp[0])
        {
            char *p = resp;
            while (*p == '\r' || *p == '\n' || *p == ' ') p++;
            cJSON_AddStringToObject(root, "cereg", p);
        }

        /* Registration state: CREG */
        memset(resp, 0, sizeof(resp));
        if (live_at(s_dce, "AT+CREG?", resp, 2000, &unresponsive) == ESP_OK && resp[0])
        {
            char *p = resp;
            while (*p == '\r' || *p == '\n' || *p == ' ') p++;
            cJSON_AddStringToObject(root, "creg", p);
        }

        /* Signal quality */
        memset(resp, 0, sizeof(resp));
        if (live_at(s_dce, "AT+CSQ", resp, 2000, &unresponsive) == ESP_OK && resp[0])
        {
            char *p = resp;
            while (*p == '\r' || *p == '\n' || *p == ' ') p++;
            cJSON_AddStringToObject(root, "csq", p);
        }

        /* QCSQ (extended signal) */
        memset(resp, 0, sizeof(resp));
        if (live_at(s_dce, "AT+QCSQ", resp, 3000, &unresponsive) == ESP_OK)
        {
            int rsrp = 0, sinr = 0, rsrq = 0;
            if (sscanf(resp, "+QCSQ: \"%*[^\"]\",%*d,%d,%d,%d",
                       &rsrp, &sinr, &rsrq) == 3)
            {
                cJSON_AddNumberToObject(root, "rsrp", rsrp);
                cJSON_AddNumberToObject(root, "sinr_raw", sinr);
                cJSON_AddNumberToObject(root, "sinr_db", sinr * 0.2);
                cJSON_AddNumberToObject(root, "rsrq", rsrq);
            }
        }

        /* QNWINFO (network type) */
        memset(resp, 0, sizeof(resp));
        if (live_at(s_dce, "AT+QNWINFO", resp, 2000, &unresponsive) == ESP_OK && resp[0])
        {
            char *p = resp;
            while (*p == '\r' || *p == '\n' || *p == ' ') p++;
            STRIP_QUOTES(p);
            cJSON_AddStringToObject(root, "qnwinfo", p);
        }

        /* Serving cell */
        memset(resp, 0, sizeof(resp));
        if (live_at(s_dce, "AT+QENG=\"servingcell\"", resp, 3000, &unresponsive) == ESP_OK &&
            resp[0])
        {
            char *p = resp;
            while (*p == '\r' || *p == '\n' || *p == ' ') p++;
            STRIP_QUOTES(p);
            cJSON_AddStringToObject(root, "serving_cell", p);
        }

        /* PDP context */
        memset(resp, 0, sizeof(resp));
        if (live_at(s_dce, "AT+CGDCONT?", resp, 2000, &unresponsive) == ESP_OK && resp[0])
        {
            char *p = resp;
            while (*p == '\r' || *p == '\n' || *p == ' ') p++;
            STRIP_QUOTES(p);
            cJSON_AddStringToObject(root, "pdp_context", p);
        }

        /* Operator */
        memset(resp, 0, sizeof(resp));
        if (live_at(s_dce, "AT+COPS?", resp, 2000, &unresponsive) == ESP_OK && resp[0])
        {
            char *p = resp;
            while (*p == '\r' || *p == '\n' || *p == ' ') p++;
            STRIP_QUOTES(p);
            cJSON_AddStringToObject(root, "cops", p);
        }

        /* PSM */
        memset(resp, 0, sizeof(resp));
        if (live_at(s_dce, "AT+CPSMS?", resp, 3000, &unresponsive) == ESP_OK)
        {
            int mode = -1;
            char tau_bits[16] = {0}, act_bits[16] = {0};
            sscanf(resp, "+CPSMS: %d,,\"%*[^\"]\",\"%15[^\"]\",\"%15[^\"]\"",
                   &mode, tau_bits, act_bits);
            if (mode < 0) sscanf(resp, "+CPSMS: %d", &mode);
            cJSON_AddBoolToObject(root, "psm_enabled", mode == 1);
            if (tau_bits[0])
                cJSON_AddNumberToObject(root, "psm_tau_s",
                                        psm_decode_timer(tau_bits));
            if (act_bits[0])
                cJSON_AddNumberToObject(root, "psm_active_s",
                                        psm_decode_timer(act_bits));
        }

        /* eDRX */
        memset(resp, 0, sizeof(resp));
        if (live_at(s_dce, "AT+CEDRXRDP", resp, 3000, &unresponsive) == ESP_OK)
        {
            int act_type = -1;
            char nw_edrx[8] = {0};
            bool edrx_full = (sscanf(resp,
                "+CEDRXRDP: %d,\"%*[^\"]\",\"%7[^\"]\",\"%*[^\"]\"",
                &act_type, nw_edrx) == 2);
            if (!edrx_full)
                sscanf(resp, "+CEDRXRDP: %d", &act_type);
            if (edrx_full && nw_edrx[0] && strcmp(nw_edrx, "0000") != 0)
            {
                int n = 0;
                for (int i = 0; i < 4; i++)
                    n = (n << 1) | (nw_edrx[i] - '0');
                cJSON_AddNumberToObject(root, "edrx_cycle_s",
                                        (double)(1 << n) * 10.24);
            }
            else
            {
                cJSON_AddNullToObject(root, "edrx_cycle_s");
            }
        }

        /* Band config */
        memset(resp, 0, sizeof(resp));
        if (live_at(s_dce, "AT+QCFG=\"band\"", resp, 2000, &unresponsive) == ESP_OK && resp[0])
        {
            char *p = resp;
            while (*p == '\r' || *p == '\n' || *p == ' ') p++;
            STRIP_QUOTES(p);
            cJSON_AddStringToObject(root, "band_cfg", p);
        }

        /* Scan mode */
        memset(resp, 0, sizeof(resp));
        if (live_at(s_dce, "AT+QCFG=\"nwscanmode\"", resp, 2000, &unresponsive) == ESP_OK &&
            resp[0])
        {
            char *p = resp;
            while (*p == '\r' || *p == '\n' || *p == ' ') p++;
            STRIP_QUOTES(p);
            cJSON_AddStringToObject(root, "nwscanmode", p);
        }

        /* IoT operation mode */
        memset(resp, 0, sizeof(resp));
        if (live_at(s_dce, "AT+QCFG=\"iotopmode\"", resp, 2000, &unresponsive) == ESP_OK &&
            resp[0])
        {
            char *p = resp;
            while (*p == '\r' || *p == '\n' || *p == ' ') p++;
            STRIP_QUOTES(p);
            cJSON_AddStringToObject(root, "iotopmode", p);
        }

        /* false: a query timed out and the rest were skipped (the
         * modem's AT channel is dead; power-cycle it) */
        cJSON_AddBoolToObject(root, "modem_responsive", !unresponsive);
    }
#else
    cJSON_AddBoolToObject(root, "modem_available", false);
#endif /* CONFIG_PPP_SUPPORT */

    #undef STRIP_QUOTES

    char *json_str = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (json_str)
    {
        printf("%s\n", json_str);
        cJSON_free(json_str);
    }
    else
    {
        printf("{\"error\":\"json print failed\"}\n");
    }
    return 0;
}
