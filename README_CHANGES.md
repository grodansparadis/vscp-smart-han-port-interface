# Changes in vscp-smart-han-port-interface

Every change that goes into a release is listed here, newest release first.
Add each change under **Unreleased** when it is made. When a release is
tagged, rename **Unreleased** to the version and date, and start a new
**Unreleased** section above it.

## Unreleased

## v0.0.2 - 2026-12-17

Firmware version 0.0.2.

- VSCP registers: the node answers register read and write on every transport, as a VSCP Level II node (vscp-firmware's Level II node in its own task), and VSCP Works can read them. Standard registers (GUID, MDF location, firmware version, user id) at 0xffffff80, also reachable with Level I and proxy requests. User registers: zone, subzone and heartbeat bits (read/write, saved), enabled transports and status, and the restart/sent/received/error counters at 0x00-0x1F; the 26 meter readings at 0x100-0x167 (32-bit signed: Wh/varh, W/var, 0.1 V, 0.01 A). One flat register space, as VSCP Works' "Full Level II" mode reads it. A missing register reads as zero; a write to a read-only register is answered with the unchanged value
- MDF: `mdf/smp1_0.json` (registers, remote variables, events, firmware files), at eurosource.se/smp1_0.json; VSCP's MDF parser reads it without warnings
- Heartbeat (CLASS1.INFORMATION, Type=9) on every transport: link server, link client, MQTT, UDP and websockets, each with its own "Send heartbeat" setting (on by default). Multicast always sends its heartbeat when multicast is on. The heartbeat is always sent unencrypted on UDP and multicast, so other devices can find the node
- Fix: with the multicast heartbeat off, no multicast events were sent
- Fix: zone and subzone set on the Module page were lost at restart
- Fix: a link server client got most of a large register read dropped (queues are now 64 events for the link server, 32 for the other transports); the pause between answers was a thousand times too short (the timestamp was in nanoseconds, not microseconds)
- Firmware: the ESP-IDF common CA bundle instead of the full one (41.6 KB smaller, 81.5 KB free in the app partition). A link server signed by a CA that is only in the full list must use the fingerprint check
- Docs: the PDF manual is attached to every release (`vscp-smart-han-port-interface-<tag>.pdf`); a release without docs gets the current manual
## v0.0.1 - 2026-12-15

First release. Firmware version 0.0.1.618.

- Fix: Configuration → Outgoing event filters hung (`/cfgtxfilters?` from the menu button didn't match); unknown pages now get 404 instead of no answer
- Fix: encrypted UDP/multicast/ws1 frames failed on the ESP32 because vscp-firmware's `getRandomIV()` reads `/dev/urandom`; fixed in vscp-firmware v26.12.6 (hardware RNG), now pinned to that release. mbedTLS dynamic buffers on, so web pages still load while a TLS session is open
- Link client TLS: **Use TLS** on the link client page, with the server certificate checked by its SHA-256 fingerprint (default), by the public CA bundle and host name, or not at all; the status shows the server's fingerprint so it can be pinned
- UDP and multicast HMAC: **Authenticate (HMAC)** sends VSCP authenticated frames (packet version 1, AES-CBC plus HMAC-SHA-256 tag) and accepts only those; the heartbeat is authenticated too. A 32-byte HMAC key is made at random on the first start and can be set on the Module page (must differ from the security key). New code in `firmware/main/nodeframe.c`
- Docs: printable manual. `docs/print.js` shows all pages on one page (`#/print`) with a cover and contents; `docs/tools/make-pdf.mjs` prints it to a PDF with page numbers, bookmarks and working links. CI (`.github/workflows/docs-pdf.yml`) makes the PDF when the docs change and puts it on the `docs-latest` release
- Alarms on a low or zero value (a blown fuse): P1 parser alarms take `op` `">="` and `"<="` (`"<=", 0` catches a zero reading); power sensing rules take `"measure": "voltage"`, `"phase": "min"` (lowest of L1-L3) and `"alarm": "under"` (at or under the limit raises the alarm)
- P1 meter simulator boards in `simulator/hardware/`: KiCad schematic, PCB, BOM and Gerbers for a USB to TTL adapter board and an ESP32-C3 SuperMini board
- Schematic rev D: the repeater output (Q2, R11, R12, J6, JP1) is optional, its parts are DNP by default
- P1 meter simulator in `simulator/`, for an ESP32-C3 or a PC with a USB to TTL serial adapter (`simulator/pc`): Swedish HAN and Dutch DSMR 5.0.2 telegrams with realistic random values, host test against the reader's parser
- Fix: saving the WiFi page reconnects with changed network and IP settings; LED pins no longer configured twice
- Settings: WiFi transmit power and radio start delay on the WiFi page (Power), `event-gap` in the P1 parser configuration
- Rev D schematic: TPS2553 current limit switch U4 (R15 150 kΩ, about 180 mA) replaces the Q3 soft start; C6 1000 µF low ESR
- WiFi: transmit power limited to 11 dBm (`CONFIG_SMP1_WIFI_MAX_TX_POWER_DBM`), partial RF calibration at start, reconnect back-off 1, 2, 4, 8, 16, 30 s
- Paced events at least 50 ms apart; a newer reading replaces a stale one still waiting in the queue
- Spread the measurement events of each event interval evenly over the interval, to avoid WiFi transmit bursts (alarms are still sent at once)
- Rev D schematic: soft start of +5V (Q3, R15, R16, C9), C1 10 µF for a later ESP32 reset release, and a firmware delay before the radio starts after power-up (`CONFIG_SMP1_POWERUP_RADIO_DELAY_MS`, 500 ms), so the reservoir capacitor C6 can charge
- Pin vscp-firmware to bdee7be (75390ef)
- Port to current vscp-firmware master (ops based link protocol) (665d62c)
- ws1/binary: require login for events and commands, fix overflows (bdce183)
- Implement ws2 JSON websocket protocol with authentication (a2d6f51)
- Check ws1 credentials and harden credential comparison (38db75c)
- Stop logging decrypted and stored credentials (fadbdb5)
- Update ws test dependency to 8.22.2 and rename package (0aaf762)
- Bound client writes and stop logging passwords (b51e992)
- First firmware checkin (033a5e3)
- Added copy of interface from esp32 can gw (de4e60a)
- Changed name for example file (10d8f3d)
- Added testoutput from sagemcom T211 meter (c5de00d)
- Added obis parser (8bd1db9)
- Renamed (7ef916f)
- Added note about prototype stage (d9cdfa7)
- Added images (961a6a3)
- Rerouted USB and fixed pos for holes (9ef6e62)
- Renamed and rearranged (f6efef0)
- Added hardware project (2ec761d)
- Test for attributes and notification (e466942)
- Initial checkin (9cd5ddc)
- Initial commit (e126f31)

No release has been tagged yet.
