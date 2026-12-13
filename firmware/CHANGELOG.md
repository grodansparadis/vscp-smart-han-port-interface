# Changelog

## 2026-12-13

### Added

- Delay before WiFi/BLE start after a power-on or brownout reset
  (`CONFIG_SMP1_POWERUP_RADIO_DELAY_MS`, default 500 ms), so the reservoir
  capacitor C6 can charge before the RF calibration peaks.

### Changed

- P1 parser measurement events are sent evenly spread over 90 % of the event
  period instead of in one burst, to lower the WiFi transmit peaks on the
  250 mA P1 supply. Alarms are still sent at once.

## 2026-04-10

### Added

- BLE post-provision advertising implementation for ESP32-C3 using NimBLE.
- Manufacturer advertisement payload with device identity and network address.
- Runtime Wi-Fi power-save control via provisioning endpoint commands:
  - WIFIPS:none
  - WIFIPS:min
  - WIFIPS:max
- Validation helpers:
  - tools/validate-coex-flow.sh
  - tools/decode-ble-guid-ip.py
  - tools/decode-ble-guid-ip-from-btmon.py
  - tools/decode-ble-guid-ip-from-bluetoothctl.py
- Documentation:
  - docs/ble-advertising.md (moved to the top docs folder)

### Changed

- BLE manufacturer payload format updated to 22 bytes:
  - CompanyID(2, little-endian) + GUID(16) + IPv4(4)
- Advertising payload refresh now occurs after IP_EVENT_STA_GOT_IP.
- BLE advertising is kept available after provisioning (coexists with Wi-Fi STA).
- README updated to point to detailed coexistence documentation.

### Fixed

- NimBLE startup path hardened to avoid startup failure when BLE host state is already initialized.
- Header macro conflicts with NimBLE logging defines resolved by namespacing project log-level constants.
