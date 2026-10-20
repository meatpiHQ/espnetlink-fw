# modem_manager

**Summary** — One-shot BG95 modem bring-up. Handles GPIO control (PWR_KEY pulse, STATUS sensing, optional DTR), power-cycle recovery, AT-mode verification with automatic baud detection (3 M / 115200, with and without flow control), configuration of the target 3,000,000 baud + RTS/CTS hardware flow control (persisted to modem NVM), and firmware-version logging. It then deletes its own UART driver so the next owner (`lte_upstream_pppos`, or the USB CDC bridge in host mode) can install it cleanly. Called once by `main` before any LTE start; pins are injected via the config struct (no `hw_config` dependency).

**First boot of a factory-fresh BG95** (measured 2026-10-20 on the first
production units): the modem answers only at 115200 without flow control.
The old probe order spent 27 s in two slow 3 Mbaud attempts and 10 s in a
bare `AT&W` before `AT&W0` worked: 38 s before the LTE engine could start.
The bring-up now begins with a quick scan (one bounded AT per UART setting,
cycled for up to 15 s while the modem finishes booting) and stores the
profile with short windows and three attempts (`AT&W0`, `AT&W0`, `AT&W`:
a fresh modem swallows the first store command it sees, whichever it is,
and answers the next at once), so a fresh modem is ready about 10 s after
power-on and a configured one on its first AT. Measured with the quick
scan alone: modem ready at 16.8 s instead of 42.0 s.

`modem_mgr_power_cycle()` (GPIO only: PWRKEY and STATUS, no UART) is the
LTE engine's remedy for an AT channel that stopped answering: five command
timeouts in a row and the modem is cycled at once instead of after the
eight-minute attach, scan and CFUN sequence (2026-10-20).

## API

- `modem_mgr_config_t` — UART port + TX/RX/RTS/CTS pins, PWR_KEY/STATUS/DTR control pins, STATUS polarity (`status_on_is_low`, true for BG95).
- `esp_err_t modem_mgr_init(const modem_mgr_config_t *cfg)` — full power-up + AT sync + 3 Mbaud/flow-control configuration. Blocking (may take seconds; STATUS waits up to 30 s each way). Call once at boot; config is copied internally.

- `esp_err_t modem_mgr_power_cycle(void)`: graceful power-off then power-on over PWRKEY/STATUS, GPIO only (no UART traffic, so it works with a dead AT channel); needs the pins of a previous `modem_mgr_init()`, else `ESP_ERR_INVALID_STATE`. The LTE engine's remedy for five command timeouts in a row (2026-10-20).

No `_start`/`_stop`: one-shot initialiser (pre-standard surface).

## Dependencies

- `driver` (UART, GPIO), `esp_timer`
- CMake quirk: `INCLUDE_DIRS` also exports `${PROJECT_DIR}/main`.
- Init order: must complete before `lte_upstream_pppos_start()` or the USB CDC-host bridge — both expect the modem powered, in AT mode, at 3 Mbaud with hardware flow control.

## Settings

None (no persisted settings).

## Memory footprint (estimated)

**All numbers estimated.**

- Static (`.bss`/`.data`): `s_cfg` copy (~40 B); no large static buffers.
- Task stacks: none (runs entirely in the caller's context).
- Heap: UART driver 4 KB RX + 2 KB TX rings during init only — the driver is deleted before return. Peak heap: not yet measured.
