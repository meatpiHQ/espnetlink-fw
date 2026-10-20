# lte_upstream_pppos

**Summary** — Brings up the BG95 LTE uplink as a PPPoS `esp_netif` using `esp_modem`. The DTE is either the 3 Mbaud UART (CMUX: PPP + AT in parallel, or direct DATA mode) or the modem's native USB CDC-ACM port (`lte_upstream_pppos_usb.h`). Runs a reconnect supervisor, an AT status monitor (CSQ / registration / operator / QNWINFO — CMUX only), syncs the system clock from network time (AT+QLTS=2, consumed by gps/AGNSS), and on PPP GOT_IP optionally calls `usb_dev_ethernet_enable_sharing()` so the USB RNDIS host gets internet. Started from `main`'s `lte_pppos` task in the shipped USB_DEV_ETHERNET mode; assumes `modem_mgr_init()` already powered and configured the modem.

## API

Lifecycle:

- `lte_upstream_pppos_start(const lte_upstream_pppos_config_t *cfg)` — dial + start the supervisor.
- `lte_upstream_pppos_stop(void)` — tear down PPP/DCE.
- `lte_upstream_pppos_register_settings(void)` — register the `"lte_upstream_pppos"` descriptor.
- `lte_upstream_pppos_console_register(void)` — register the `lte` CLI command (settings boot apply).

Types:

- `lte_upstream_pppos_config_t` — APN/user/pass/PIN, UART vs USB DTE, CMUX vs DATA mode, timeouts, reboot-on-registration-timeout, USB mux GPIO, USB-sharing glue flag.
- `lte_status_t` — RSSI/BER, attach state, PPP IP, operator name/ACT, network type.

Operation:

- `lte_upstream_pppos_wait_for_ip(timeout_ms)` — block until PPP GOT_IP.
- `lte_upstream_pppos_get_status(out)`: thread-safe status snapshot (spinlock-protected).
- `lte_upstream_pppos_sim_state(void)` / `lte_upstream_pppos_sim_str(s)` (2026-10-07): the SIM as the last bring-up found it (`LTE_SIM_UNKNOWN` / `READY` / `MISSING` / `PIN` / `PIN_WRONG`; the AT+CIMI wait says ready, the PIN read tells pin from missing, a refused PIN entry says pin_wrong and is not retried until a new PIN is set: 2026-10-13, three wrong tries lock the SIM) and its wire spelling ("unknown" / "ready" / "missing" / "pin" / "pin_wrong").
- `lte_upstream_pppos_qpinc_remaining(resp, *pin_left, *puk_left)` (2026-10-13): the tries the SIM still allows, parsed from the modem's `AT+QPINC="SC"` answer (pure, host-tested); logged with every rejection. Kept outside the status struct, so it survives the failed attach a missing SIM causes: `GET /api/lte`, the `/api/wifi_modem` health and `lte -j` show it before any attach (the WiCAN's Quick Setup reads it over the cable while pairing).
- `lte_upstream_pppos_cbc_mv(resp, *mv)` / `lte_upstream_pppos_qtemp_c(resp, *temp_c)` (2026-10-14): the modem's AT+CBC supply voltage (the VBAT rail; `vbat_mv` in `lte -j`) and its hottest AT+QTEMP sensor (`modem_temp_c`), pure and host-tested; the production test reads both.
- `lte_upstream_pppos_stage_from(started, connected, disconnected, detached)` / `lte_upstream_pppos_stage_str(void)`: the bring-up stage in the `lte -j` spelling ("not_started" / "connecting" / "connected" / "ppp_disconnected" / "network_detached"), pure from the bits and live from the event group; one source for the console and both HTTP documents (`lte_upstream_pppos_status.c`, host-tested).
- `lte_upstream_pppos_at_health_t` / `lte_upstream_pppos_at_health_reset(h)` / `lte_upstream_pppos_at_health_note(h, timed_out)` / `LTE_UPSTREAM_PPPOS_AT_DEAD_AFTER` (2026-10-20): the dead-AT-channel rule, pure and host-tested (`lte_upstream_pppos_status.c`): an answer of any kind resets the count, the fifth timeout in a row latches dead; the engine feeds it from its own commands and the supervisor power-cycles the modem (see the section below).
- `lte_upstream_pppos_send_at(cmd, resp, resp_len, timeout_ms)`: raw AT command (requires CMUX). Runs under the DCE lifetime lock (2026-10-16), as do the console's `lte -j` and `lte -q`: the supervisor's session restart holds the same lock across `esp_modem_destroy`, so a live query can no longer run into a destroyed DCE (that was a use-after-free in esp_modem's lock, coredump-verified when a station polled `lte -j` through a restart). `lte -j` answers `{"modem_available":false,"busy":true}` while the engine restarts. Since 2026-10-20 the live block stops at the first query that times out and the document carries `modem_responsive:false` (a modem whose AT channel died used to cost one timeout per query, minutes of console silence).
- `lte_upstream_pppos_is_time_synced(void)` / `lte_upstream_pppos_mark_time_synced(void)` — modem time-sync state.
- `lte_pppos_usb_create_dce(dte_cfg, dce_cfg, netif, sel_gpio, sel_level, vid, pid, iface, timeout)` (`lte_upstream_pppos_usb.h`) — esp_modem DCE on the BG95 USB CDC-ACM port; defaults `LTE_USB_VID_QUECTEL` 0x2C7C / `LTE_USB_PID_BG95` 0x0095 / `LTE_USB_IFACE_MODEM` 2.

Settings accessors:

- `lte_upstream_pppos_settings_t` / `lte_upstream_pppos_settings(void)` / `lte_upstream_pppos_settings_is_configured(void)`.

## Dependencies

- `modem_manager` — must run first (modem power-up, 3 Mbaud + RTS/CTS)
- `espressif__esp_modem` (managed; plus its `private_include` for the custom USB DTE), `esp_netif`, `esp_event`
- `usb_dev_ethernet` — sharing glue on GOT_IP
- `usb`, `espressif__usb_host_cdc_acm` — USB DTE path
- `settings_manager`, `cmdline_manager`, `console`, `json`; PRIV: `driver`, `hw_config` (LED + pins)

## Settings

Descriptor `"lte_upstream_pppos"`, version 1 (`lte_upstream_pppos_settings.c`):

| field | type | default | meaning |
|---|---|---|---|
| `enabled` | bool | `true` | start the LTE uplink at boot |
| `apn` | str ≤63 | `"internet"` | APN |
| `apn_user` | str ≤32 | `""` | APN username |
| `apn_password` | str ≤32 | `""` | APN password |
| `apn_pin` | str ≤8 | `""` | SIM PIN (empty = none). Entered once per boot when the SIM asks; a PIN the SIM refuses is reported as `sim: "pin_wrong"` and never entered again until a new one is set (2026-10-13). The WiCAN relays its own `espnetlink.sim_pin` here over the cable. |
| `ncm_share` | bool | `false` | share the uplink over the USB Ethernet link (NAT + DNS + default-router offer). Off by default since 2026-10-15: a PC on the cable must never have its default route moved onto the Cat-M1 link (the production test station is such a PC). The WiCAN turns it on itself in its ensure-share pass at the first contact (one dongle restart). It was on from 2026-10-12 to 2026-10-15, and off from 2026-08-23 before that |
| `cli` | bool | `true` | register the `lte` console command (§6b) |

## Memory footprint (estimated)

**All numbers estimated.**

- Static: deep-copied config strings ~150 B; status struct + event group (internal, small).
- Task stacks: `lte_sup` 8192, prio 4, static PSRAM (`EXT_RAM_BSS_ATTR`); `lte_monitor` 4096, prio 4, static PSRAM (CMUX mode only); `lte_tsync` 3072, prio 5, dynamic internal (transient); USB DTE only: `usb_dce_rx` 4096 prio 5 and `usb_host_dmn` 4096 prio 10, both dynamic internal.
- Heap: esp_modem DTE/CMUX buffers + PPP netif (config-sized). Peak heap: not yet measured.

## The dead-AT-channel rule (2026-10-20)

A BG95 whose AT channel stops answering (seen once after a warm reboot
issued mid-attach: a UART break 0.3 s after the PDP context, then every
command timing out, CFUN=1,1 included) used to keep the engine busy for
about 8 minutes: the 120 s attach wait, the 3 min operator scan, the 90 s
CFUN wait, then the supervisor's retries until its third failure forced a
power cycle. Now every engine command (the SIM wait, the configuration
commands, the attach loop, the 15 s monitor) feeds `lte_upstream_pppos_at_health_note()`
(pure, host-tested): an answer of any kind resets the count, the fifth
timeout in a row latches the channel dead. The attach path returns at once,
the monitor stops, and the supervisor wakes without backoff, calls
`modem_mgr_power_cycle()` (PWRKEY/STATUS only, no UART) and runs the full
bring-up again. Console queries (`lte -j`) have their own bound and do not
feed the rule.
