# cmdline_manager

The WiCAN command line: ONE esp_console-backed command **registry** and
dispatcher, reachable over every transport **without any transport code
in this component** — and owning **no commands except `help`**
(rewrite of the legacy `cmdline`; registry shape follows IDF's
`examples/system/console` per-domain `register_*()` convention).

## Who owns which command

Every component registers its own commands with
`cmdline_manager_register()` from a `<comp>_cli.c` /
`<comp>_register_cli()` that the component itself calls on its settings
boot apply, gated by its own **`cli` setting** (bool, default true,
reboot-to-apply) — main wires nothing (meatpi 2026-07-05; the
`*_register_http()` ownership rule taken one step further). Components
without other settings (dev_status_manager, filesystem,
external_storage, restart_tracker) carry a minimal `{cli}` descriptor
registered via `<comp>_register_settings()` right after
settings_manager_init (they init before it — the
log_manager_register_settings pattern). Turning `cli` off removes that
component's commands from every surface (UART, WS, BLE) at the next
boot:

Interface rule: **legacy argtable3 options behave legacy-exact**
(outputs byte-alike, `OK` trailers); bare invocation gives a v6 status
summary (legacy bare was an error — nothing depended on it); v6
additions are options too.

**ESPNetLink ownership table** (every command keeps its legacy interface
byte-alike — outputs + `OK`/`ERROR` trailers on the `esp> ` console):

| Command | Owner |
|---|---|
| `help [cmd]` | cmdline_manager (the registry's own) |
| `wifi` | wifi_manager (`wifi_manager_cli.c`, self-registered on settings apply) |
| `version`, `status` | dev_status_manager (`dev_status_manager_cli.c`) |
| `gps -p/-s/-t/-U/-c/-P/-V` | gps (registered on the `gps` settings apply, `cli` gate) |
| `agnss -s/-v/-e/-d/-i/-x` | gps (agnss_console.c, same `cli` gate) |
| `lte -s/-r/-n/-p/-o/-i/-q/-j` | lte_upstream_pppos (registered on its settings apply, `cli` gate) |
| `imu` | imu (registered on the `imu` {cli} settings apply) |
| `led [-i] [-c <r> <g> <b> [-b]] [-x] [-d]` | led_manager (`led_manager_cli.c`, registered on its settings apply, `cli` gate): bare prints the arbiter's winner (priority, mode incl. `breathe`, rgb); `-c` sets the ALERT slot above the status-LED policy, `-x` releases it; `-d` dumps the AW2023 registers incl. the red channel's pattern timing |
| `wifi_modem [-k] [-u auto\|ncm\|console] [-a 0\|1] [-d 0\|1]` | wifi_modem (`wifi_modem_cli.c`, registered on its settings apply, `cli` gate; `-k` prints the per-device AP password, console surfaces only: with `usb_mode=console` the USB CDC console is the owner's way back in; `-d 0` cuts the USB data lines until the next boot) |
| `echo 0\|1` | usb_cli_console (`usb_cli_console_cli.c` — device-side echo is this transport's own knob) |
| `ota <size> [sha256]` | usb_cli_console (`usb_cli_ota.c` — firmware update over this console) |
| `config list/get/set/reset` | **main/main_cli.c**: legacy-parity view over the settings_manager descriptors, plus the v6 keys `WIFI_MODE` (off/sta/ap/apsta, 2026-10-18: WiFi ships off, and `usb_mode=console` has no web UI to turn it on) and `USB_CLASS` (ncm/rndis, 2026-10-19: a PC without a driver for the presented class cannot reach the web UI to switch it) |
| `ver`, `debug 0\|1`, `system -v/-i/-s`, `reboot`, `factoryreset [-c\|--confirm]`, `yes`, `sleep 1..4`, `wake` | **main/main_cli_system.c**: composites spanning gps/imu/lte/usb/log. `factoryreset` (2026-10-19) prints the warning and arms a 60 s window; typing `yes` (its own command: a handler cannot read a follow-up line) wipes the settings partition through `settings_manager_factory_reset()` (/data and NVS untouched) and reboots via restart_tracker `FACTORY_RESET`; `factoryreset --confirm` is the scripted alias (WiCAN parity); `yes` at any other time answers "Nothing to confirm". The HTTP twin is `POST /api/settings/factory_reset` |
| `ping`, `speedtest` | **main/main_cli_net.c**: composites over the LTE uplink |
| `factory selftest/button/usbmux/led/mark/coredump/gpio/bootloader` | **main/main_cli_factory.c**: the production tester's device side (`tools/production/prodtest.py` drives it over the CDC console; every answer is one JSON line); `coredump` prints the stored panic summary, `gpio` dumps a pin, `bootloader` reboots into ROM download mode |

`help` output follows the legacy format (`Available commands:` +
`cmd - help` + indented `Usage:` hints + `Tip:`/`OK`; `help <cmd>` for
details).

## How each transport reaches the CLI

| Transport | Path |
|---|---|
| TCP / UDP | configure a bridge: `br_x = cli <-> obd0/udp0/...` (socket_manager server) |
| WebSocket | configure a bridge: `br_x = cli <-> ws_cli`, then `ws://<ip>/ws/cli` |
| BLE | main glues the CLI IN/OUT characteristics to `cmdline_manager_exec_line_async()` — lines QUEUE to the dispatcher task (4-deep; full = "busy" + prompt back), because they arrive on the NimBLE host task, which must never run a command inline (a long command wedged the BLE stack — fixed 2026-07-10, `ble_cli_wedge_test.py`) |
| UART0 | built-in **linenoise** console (settings `uart`, default on): line editing, arrow-key history (RAM, 32), tab completion + hints from the registry, dumb-terminal fallback via probe. Manual loop per the IDF advanced console example — NOT the REPL component, whose internal loop would bypass the dispatcher lock. |

Input bytes from the endpoint face are assembled into lines (`\r`/`\n`
terminate, ≤255 chars, oversize discarded whole), each line runs through
the one registry, and the response routes back to the invoking transport
only. One command at a time device-wide (a mutex serializes every
transport). Transport responses end with the legacy `wican> ` prompt;
on UART linenoise draws it.

Command handlers print with `cmdline_printf()` (formatted, ≤256 bytes
per call) or `cmdline_write()` (raw, any length — scan JSON, task
lists).

## Caller contract (§2 corollary — learned the hard way)

Handlers run arbitrary component code, so **every task that calls
`cmdline_manager_exec_line()` needs an INTERNAL-RAM stack** with a few
KB of headroom: `fs` walks LittleFS on internal flash, which panics from
a PSRAM-stack task (cache-off assert — hit live). The dispatcher (6 KB)
and console (8 KB) tasks are internal for exactly this reason. Tasks
that can't satisfy the contract (or must never block — the NimBLE host
task) use `cmdline_manager_exec_line_async()` instead: the line +
sink queue to the dispatcher (a FreeRTOS QueueSet lets it serve both
the endpoint face and async lines), which runs the command on its own
internal stack.

## Settings (`cmdline_manager`, reboot-to-apply)

| Field | Default | Meaning |
|---|---|---|
| `enabled` | `true` | master switch (dispatcher + all transports) |
| `uart` | `true` | the UART0 linenoise console |

## Files

- `cmdline_manager.c` — lifecycle, registry + `help`, dispatcher, sink routing, endpoint trio
- `cmdline_manager_console.c` — the UART0 linenoise console
- `cmdline_manager_line.c` — PURE byte-stream→line assembler (host-tested)
- `host_test/` — assembler tests (6; runs on the IDF `linux` target)

## Memory (§2/§12)

Registry mirror + input-queue storage in PSRAM; both task stacks
INTERNAL (see caller contract); FreeRTOS objects internal. UART driver
(256 B RX buffer) installed only when the console is enabled.

Live verification (2026-07-04): UART0 linenoise console (echo/editing/
help format) and the WebSocket console via `br_cli = cli <-raw-> ws_cli`
from rpi001 — `tools/testbench/cli_ws_test.py` → `CLI WS PASS`.
BLE async path (2026-07-10): `tools/testbench/ble_cli_wedge_test.py`
(UB500 on rpi001, main firmware, WiFi+BLE both on) — GATT reads stay at
52 ms median while 4 s of queued commands execute; 8-line flood all
answered (busy fallback exercised); link never drops.
