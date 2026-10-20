# ESPNetLink — Product Profile

Product facts required by `components/MEATPI_COMPONENT_STANDARD.md` (rev 1.0,
"Product profile" section). This file is the single place that records the
hardware/toolchain facts the standard refers to generically.

## Hardware

- **MCU:** ESP32-S3 (QFN56, rev v0.2), dual-core Xtensa @ 240 MHz
- **PSRAM:** 8 MB embedded octal (AP_3v3) — §2 applies in full
  (`CONFIG_SPIRAM_MODE_OCT`, bss/stack/noinit external allowed, memtest off)
- **Flash:** 16 MB QIO/QOUT @ 80 MHz
- **Peripherals:** Quectel BG95 LTE modem (UART, 3 Mbaud + HW flow control,
  PPPoS + CMUX), GNSS module (UART, NMEA + AGNSS/PAIR), ICM-42670 IMU (I2C),
  USB-OTG in device mode (CherryUSB composite: USB Ethernet + CDC-ACM
  console; the Ethernet class is the runtime `usb_dev_ethernet.class`
  setting with its default from Kconfig `USBNET_CLASS`: **RNDIS default
  since 2026-10-12** (the WiCAN pairs in `usb_rndis` mode), CDC-NCM the
  alternative (Windows 11 in-box UsbNcm.sys, native macOS/Linux; the NCM
  device class is WiCAN-authored, vendored components/cherryusb fork).
  CDC-ECM was dropped with the runtime selection. Switch on the console
  with `config set USB_CLASS ncm|rndis` + `reboot`. Bench 2026-07-12 on
  Win11 26200: NCM binds in-box and passes iperf; ECM has NO in-box
  driver; RNDIS still binds there but 24H2 removed the driver upstream),
  USB mux (USB_SEL GPIOs: ESP / flash-UART / modem passthrough), XR21V1414
  quad UART bridge (channel A = UART0 boot console/flash @ COM-port)
- Schematic: `espnetlink_sch_v160.pdf`

## Toolchain (pinned)

- **ESP-IDF v6.0.2** — the exact version the product builds and tests with
  (migrated from v5.5.3 on 2026-07-12; same version as the WiCAN v6
  reference). Per the standard's v6 note, cJSON comes from the
  `espressif/cjson` managed component (v6 dropped the bundled `json`),
  gpio/uart come from the split `esp_driver_*` components, and crypto is
  mbedTLS 4 / TF-PSA-Crypto.
- Canonical minimal config: repo-root `sdkconfig.defaults`
- Partition table: repo-root `espnetlink_partitions_table.csv`
  (`ota_0`/`ota_1` 5 MB app slots, `settings` 256 KB LittleFS — the Settings
  Manager's dedicated partition per §4.4, `storage` 4 MB LittleFS)

## Network identity

- USB Ethernet (CDC-NCM default; RNDIS/ECM options): device = `192.168.7.1/24`,
  per-netif DHCP server, DNS proxy on
  the device address, NAT to the LTE (PPPoS) upstream
- WiFi: **off by default** (wifi_manager `mode` = `off` since 2026-10-18; the
  USB link is the onboarding path). When enabled, the AP is SSID
  `ESPNetLink_<MAC-tail>`, `192.168.80.1/24`, with the per-device password
  provisioned on the first boot (`wifi_modem -k` prints it)
- HTTP API on `:80` (http_server_manager): `/api/settings*` (api_http),
  `/api/wifi/*` (wifi_manager)

## Firmware update

- **Primary:** `tools/cdc_ota.py` — `ota <size> [sha256]` command on the USB
  CDC console (`esp> `), streams the image into the inactive OTA slot,
  SHA-256 verified, reboot-to-swap.
- **Recovery/factory:** esptool over the UART0 bridge (see README §1).
- **Rollback (2026-10-20):** `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE`. An
  updated image boots `pending_verify`; the firmware confirms it when LTE
  attaches, at 120 s of uptime, or before a planned restart or a deep sleep
  (`main/main_rollback.c`). A panic, a watchdog or a power cut before that
  boots the previous image again. This needs a bootloader built with the
  option (`CONFIG_BOOTLOADER_PROJECT_VER` 2): only a USB flash installs
  one, OTA never rewrites the bootloader, so field units keep bootloader 1
  (no fallback; the confirm only tidies otadata). `system -i` prints the
  image state and the bootloader version.

## Core platform composition (standard §"Core platform components")

`log_manager`, `settings_manager`, `cmdline_manager`, `http_server_manager`
(+ `dev_status_manager`, `wifi_manager`, `api_http`) are shared with WiCAN —
ported from the WiCAN v6 tree, not rewritten. Product-specific deviations are
marked with "ESPNetLink port" comments at the deviation site.
