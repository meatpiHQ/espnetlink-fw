/*
 * This file is part of the ESPNetLink project.
 *
 * Copyright (C) 2022  Meatpi Electronics.
 * Written by Ali Slim <ali@meatpi.com>
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

/**
 * @file modem_manager_config.c
 * @brief AT+IFC / AT+IPR negotiation (RTS/CTS flow control, 3 Mbaud, the
 *        stored profile) and the firmware-version log of the BG95 modem.
 *
 * Moved verbatim from modem_manager_probe.c (standard section 1 split,
 * 2026-10-20: that file crossed 700 lines with the quick scan). The AT line
 * helpers it uses (at_write, at_expect_ok, at_read_line, at_probe) stay in
 * modem_manager_probe.c and come through modem_manager_private.h.
 */

#include <string.h>
#include <stdio.h>
#include <stdbool.h>

#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/uart.h"

#include "modem_manager.h"
#include "modem_manager_parse.h"
#include "modem_manager_private.h"

static const char *TAG = "modem_manager"; /* §10: TAG == component dir */

/**
 * @brief Query modem with AT command and parse response with expected prefix
 * @param cmd AT command without CR terminator (e.g., "AT+IFC?")
 * @param prefix Expected response prefix (e.g., "+IFC")
 * @param out Buffer to store parsed response (content after prefix)
 * @param out_len Size of output buffer
 * @return true if command successful and response matches prefix, false otherwise
 * @note Handles echo by trying to read a second line if first doesn't match prefix
 */
static bool at_query_prefix(const char *cmd, const char *prefix, char *out, size_t out_len)
{
    char line[256];
    char cmdline[64];
    snprintf(cmdline, sizeof(cmdline), "%s\r", cmd);

    // Best effort flush to reduce leftover responses interfering with parsing
    uart_flush_input(s_cfg.uart_port);

    if (at_write(cmdline) != ESP_OK)
    {
        return false;
    }

    // Read multiple lines until we find the prefixed response or hit a deadline.
    // (Some firmwares echo, insert blank lines, or print extra URCs.)
    const int64_t deadline = now_ms() + 2000;
    bool found = false;
    while (now_ms() < deadline)
    {
        int n = at_read_line(line, sizeof(line), 500);
        if (n <= 0)
        {
            continue;
        }
        if (strcmp(line, "OK") == 0)
        {
            break;
        }
        if (strcmp(line, "ERROR") == 0)
        {
            return false;
        }
        // Skip echo of the command
        if (strcmp(line, cmd) == 0)
        {
            continue;
        }
        if (strncmp(line, prefix, strlen(prefix)) == 0)
        {
            found = true;
            break;
        }
    }

    if (!found)
    {
        return false;
    }

    // Copy tail after prefix and optional spaces/colon
    const char *p = line + strlen(prefix);
    while (*p == ' ' || *p == ':' )
    {
        ++p;
    }
    strlcpy(out, p, out_len);


    // Consume remaining lines until OK/ERROR
    return at_expect_ok(1000);
}

/* parse_ifc / parse_ipr moved to modem_manager_parse.c (host-tested, §7). */

/**
 * @brief Execute AT command and log all response lines
 * @param cmd AT command with CR terminator (e.g., "AT+GMR\r")
 * @return true if command succeeded and logged at least one line, false otherwise
 * @note Skips command echo and stops at OK/ERROR
 *       Used for multi-line responses like firmware version
 */
static bool modem_log_cmd_lines(const char *cmd)
{
    char line[256];
    bool got_any = false;

    // Best effort flush to reduce leftover echoes
    uart_flush_input(s_cfg.uart_port);

    if (at_write(cmd) != ESP_OK)
    {
        return false;
    }

    int lines = 0;
    int64_t deadline = now_ms() + 2000; // up to 2s
    while (now_ms() < deadline && lines < 10)
    {
        int n = at_read_line(line, sizeof(line), 500);
        if (n < 0)
        {
            continue;
        }
        // Skip exact echo of the command (without CR)
        if ((strcmp(cmd, "AT+GMR\r") == 0 && strcmp(line, "AT+GMR") == 0) ||
            (strcmp(cmd, "ATI\r") == 0 && strcmp(line, "ATI") == 0))
        {
            continue;
        }
        if (strcmp(line, "OK") == 0)
        {
            return got_any; // success if we logged something
        }
        if (strcmp(line, "ERROR") == 0)
        {
            return false;
        }
        // Log just the modem-reported content
        ESP_LOGI(TAG, "%s", line);
        got_any = true;
        lines++;
    }
    return got_any;
}

/**
 * @brief Execute an AT command and wait for OK/ERROR while logging all lines
 *
 * Useful for commands that may take longer (e.g., AT&W).
 *
 * @param cmd AT command with CR terminator
 * @param total_timeout_ms Maximum time to wait in milliseconds
 * @return true if OK received, false otherwise
 */
static bool at_exec_wait_ok_log_lines(const char *cmd, uint32_t total_timeout_ms)
{
    char line[256];

    // Best effort flush to reduce leftover echoes
    uart_flush_input(s_cfg.uart_port);

    if (at_write(cmd) != ESP_OK)
    {
        return false;
    }

    const int64_t deadline = now_ms() + total_timeout_ms;
    // Prepare a printable command name (strip trailing CR)
    char cmd_print[64];
    size_t cmd_len = strlen(cmd);
    size_t plen = cmd_len;
    if (plen > 0 && cmd[plen - 1] == '\r')
    {
        plen--;
    }
    if (plen >= sizeof(cmd_print))
    {
        plen = sizeof(cmd_print) - 1;
    }
    memcpy(cmd_print, cmd, plen);
    cmd_print[plen] = '\0';

    while (now_ms() < deadline)
    {
        int n = at_read_line(line, sizeof(line), 500);
        if (n < 0)
        {
            continue;
        }

        // Skip echo of the command
        if (cmd_print[0] != '\0' && strcmp(line, cmd_print) == 0)
        {
            continue;
        }

        if (strcmp(line, "OK") == 0)
        {
            ESP_LOGI(TAG, "%s -> OK", cmd_print);
            return true;
        }
        if (strcmp(line, "ERROR") == 0)
        {
            ESP_LOGW(TAG, "%s -> ERROR", cmd_print);
            return false;
        }

        ESP_LOGI(TAG, "%s", line);
    }

    return false;
}

/**
 * @brief Query and log modem firmware version information
 * @note Tries AT+GMR (firmware revision) first, falls back to ATI if that fails
 *       Logs version information directly to console via ESP_LOGI
 */
void modem_log_version(void)
{
    ESP_LOGI(TAG, "Querying modem version (AT+GMR/ATI)");
    // Try AT+GMR first (firmware revision), fallback to ATI
    if (!modem_log_cmd_lines("AT+GMR\r"))
    {
        (void)modem_log_cmd_lines("ATI\r");
    }
}

/**
 * @brief Configure modem for optimal baud rate and hardware flow control
 *
 * Configuration steps:
 * 1. Query current flow control settings (AT+IFC?)
 * 2. If not RTS/CTS (2,2), configure hardware flow control (AT+IFC=2,2)
 * 3. Query current baud rate (AT+IPR?)
 * 4. If not 3 Mbaud, configure target baud rate (AT+IPR=3000000)
 * 5. Dynamically switch ESP32 UART to new baud rate
 * 6. Verify communication at new baud rate
 * 7. Save configuration to modem NV memory (AT&W)
 *
 * @return ESP_OK if configuration successful, ESP_FAIL on error
 * @note Modem will immediately switch baud rate after AT+IPR command
 *       ESP32 UART is adjusted on-the-fly to match
 * @note Configuration is persisted to modem's non-volatile memory
 */
esp_err_t configure_flow_and_baud(void)
{
    bool changed = false;

    bool ifc_known = false;
    bool ipr_known = false;

    // Query current IFC
    char resp[64];
    int rx = -1, tx = -1;
    if (at_query_prefix("AT+IFC?", "+IFC", resp, sizeof(resp)))
    {
        if (mm_parse_ifc(resp, &rx, &tx))
        {
            ESP_LOGI(TAG, "Current IFC: %d,%d", rx, tx);
            ifc_known = true;
        }
    }
    else
    {
        ESP_LOGW(TAG, "AT+IFC? query failed; will not change flow control");
    }

    if (ifc_known && !(rx == 2 && tx == 2))
    {
        ESP_LOGI(TAG, "Enabling HW flow control (AT+IFC=2,2)");

        // Important: Many modems apply IFC immediately, and if the host UART isn't
        // already configured for RTS/CTS, the modem may stop transmitting (including the OK).
        // So enable UART HW flow control BEFORE sending AT+IFC.
        ESP_RETURN_ON_ERROR(uart_set_hw_flow_ctrl(s_cfg.uart_port,
                                                  UART_HW_FLOWCTRL_CTS_RTS, 64),
                            TAG, "uart_set_hw_flow_ctrl");
        sleep_ms(20);

        if (at_write("AT+IFC=2,2\r") != ESP_OK || !at_expect_ok(1000))
        {
            ESP_LOGE(TAG, "Failed to set IFC");
            // Revert UART flow control so caller can still communicate
            ESP_ERROR_CHECK_WITHOUT_ABORT(
                uart_set_hw_flow_ctrl(s_cfg.uart_port,
                                      UART_HW_FLOWCTRL_DISABLE, 0));
            return ESP_FAIL;
        }
        changed = true;
    }

    // Query current IPR
    int cur_baud = -1;
    if (at_query_prefix("AT+IPR?", "+IPR", resp, sizeof(resp)))
    {
        if (mm_parse_ipr(resp, &cur_baud))
        {
            ESP_LOGI(TAG, "Current IPR: %d", cur_baud);
            ipr_known = true;
        }
    }
    else
    {
        ESP_LOGW(TAG, "AT+IPR? query failed; will not change baud");
    }

    if (ipr_known && cur_baud != BAUD_REQ)
    {
        ESP_LOGI(TAG, "Setting baud to %d", BAUD_REQ);
        char cmd[32];
        snprintf(cmd, sizeof(cmd), "AT+IPR=%d\r", BAUD_REQ);
        if (at_write(cmd) != ESP_OK)
        {
            ESP_LOGE(TAG, "Write AT+IPR failed");
            return ESP_FAIL;
        }
        // After this command, modem switches speed immediately
        sleep_ms(50);
        modem_uart_set_baud(BAUD_REQ);
        // Re-sync
        if (!at_probe())
        {
            ESP_LOGE(TAG, "Failed to communicate at new baud");
            return ESP_FAIL;
        }
        changed = true;
    }

    if (changed)
    {
        // The first store command a factory-fresh BG95 sees after power-on
        // is swallowed (two units, 2026-10-20: one ignored AT&W and took
        // AT&W0, the other ignored AT&W0 and took AT&W; APP RDY arrived
        // during the ignored one); the next is answered at once. Short
        // windows and three attempts instead of two 10 s waits.
        static const char *const STORE_CMDS[] = { "AT&W0\r", "AT&W0\r", "AT&W\r" };
        bool stored = false;

        for (size_t i = 0; i < sizeof(STORE_CMDS) / sizeof(STORE_CMDS[0]) && !stored; i++)
        {
            ESP_LOGI(TAG, "Storing configuration (%.*s, attempt %u)",
                     (int)strlen(STORE_CMDS[i]) - 1, STORE_CMDS[i], (unsigned)(i + 1));
            stored = at_exec_wait_ok_log_lines(STORE_CMDS[i], 3000);
        }

        if (!stored)
        {
            ESP_LOGW(TAG, "profile store not confirmed (AT&W0/AT&W): the baud "
                          "and flow control apply until the modem's next power cycle");
        }
    }

    return ESP_OK;
}
