# Changelog

## 2026-12-15

### Added

- TLS for the VSCP link client. **Use TLS** on the link client page starts
  TLS (mbedTLS, TLS 1.2) right after the TCP connect. The server's
  certificate is checked in one of three ways (`linkCliCheck`): its SHA-256
  fingerprint must match the saved one (`linkCliFp`, default), it must be
  signed by a CA in the ESP-IDF certificate bundle and match the host name,
  or it is not checked. The fingerprint of the last handshake, also a failed
  one, is shown on the page with a **Use this fingerprint** button, and is in
  `linkclistatus.json` with `tls` and `check`. Link client task stack 8 KB.
- HMAC for UDP and multicast (`bUdpHmac`, `bMcastHmac`, off by default).
  With it on, frames are sent as VSCP authenticated frames (packet version
  1: AES-CBC with the node's level and key, tag = HMAC-SHA-256 truncated to
  16 bytes, separate 32-byte key) and only authenticated frames with a good
  tag are accepted. The multicast heartbeat is authenticated too. Without
  HMAC, authenticated frames are still accepted. The HMAC key (`hmacKey`) is
  made at random on the first start; the Module page shows it and refuses
  one equal to the security key. All new settings are in the backup file,
  the HMAC key scrambled like the security key. Send and receive framing is
  shared by UDP and multicast in `nodeframe.c`.

### Fixed

- Configuration -> Outgoing event filters hung: the menu button asks for
  `/cfgtxfilters?`, and the page was matched only without the `?`. A page
  that matched nothing got no answer at all, so the browser waited for ever;
  it now gets 404 Not Found.
- Encrypted UDP and multicast frames, and encrypted ws1 binary replies, were
  never sent on the hardware: vscp-firmware's `getRandomIV()` reads
  `/dev/urandom`, which ESP-IDF doesn't have, so every encryption with a
  library-made IV failed. Fixed in vscp-firmware v26.12.6, which uses the
  hardware random number generator on ESP32; the firmware now uses that
  release. Host builds weren't affected.
- `CONFIG_MBEDTLS_DYNAMIC_BUFFER` on: TLS buffers are allocated only while
  data moves. An open link client TLS session held 20 KB, and the web pages,
  which need an 8 KB block, failed.
- Alarms on a zero value, for example a phase whose fuse has blown.
  - P1 parser alarms: `op` can also be `">="` or `"<="` (`"ge"`, `"le"`).
    `"<"` with 0 never fires for a reading that can't be negative; `"<="`
    with 0 does. `">="` and `"<="` with the same value can't be a pair.
  - Power sensing rules: `"alarm": "under"` raises the alarm when the value
    has been at or under the under limit for the under time (state `under`),
    and ends it when it has been over the over limit. `"measure": "voltage"`
    watches the phase voltage instead of the current, and `"phase": "min"`
    the lowest of L1-L3. The repeat option follows the edge that raises the
    alarm. The status JSON has `measure`, `unit` and `alarm`.

## 2026-12-13

### Added

- Settings for the power use: **Max transmit power** (2-20 dBm) and **Radio
  start delay after power-up** (0-5000 ms) on the WiFi page, stored in NVS
  (`wifiTxPower`, `radioDelay`) and in the backup file. The Kconfig options
  are now their defaults. `event-gap` (ms, default 50) in the P1 parser
  configuration sets the shortest time between two paced events.
- WiFi transmit power limit, set when the station starts
  (`CONFIG_SMP1_WIFI_MAX_TX_POWER_DBM`, default 11 dBm). The PHY start-up
  limit (`CONFIG_ESP_PHY_MAX_WIFI_TX_POWER`) is also 11 dBm.
- WiFi reconnect back-off: 1, 2, 4, 8, 16, then 30 s between attempts, reset
  after a connection that lasted 60 s.

- Delay before WiFi/BLE start after a power-on or brownout reset
  (`CONFIG_SMP1_POWERUP_RADIO_DELAY_MS`, default 500 ms), so the reservoir
  capacitor C6 can charge before the RF calibration peaks.

### Fixed

- Saving the WiFi page now applies changed networks, passwords and IP
  settings: the node reconnects about a second after the reply. Before, the
  page said it would reconnect, but the settings were only used after a
  restart, and the reconnect function did not load a new SSID or password.
- No more "conflict found for GPIO[0]/[1]" warnings at start: the LED pins
  were configured twice.

### Changed

- P1 parser measurement events are sent evenly spread over 90 % of the event
  period instead of in one burst, to lower the WiFi transmit peaks on the
  250 mA P1 supply. Alarms are still sent at once.
- Paced events are at least 50 ms apart, and a newer reading replaces an
  older one of the same item still waiting in the queue.
- Partial RF calibration at start (`CONFIG_ESP_PHY_RF_CAL_PARTIAL`) instead of
  a full calibration on every boot; the calibration data is kept in NVS.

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
