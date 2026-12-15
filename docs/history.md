# Document history

Changes to the firmware are listed in
[CHANGELOG.md](https://github.com/grodansparadis/vscp-smart-han-port-interface/blob/main/firmware/CHANGELOG.md).

| Date   | Author | Comment |
|--------|--------|---------|
| 261215 | akhe | TLS for the VSCP link client (fingerprint, public CA or no check). Authenticated UDP and multicast (HMAC) with a separate HMAC key on the Module page. Security page: new sections, checklist and weak spots updated. Example receiver understands authenticated frames |
| 261215 | akhe | Printable manual: the whole manual on one page (Whole manual (print) in the sidebar) and as a PDF with a cover, contents, page numbers, bookmarks and working links. Made with `docs/tools/make-pdf.mjs`; CI puts the latest on the `docs-latest` release |
| 261215 | akhe | Alarms on a zero value, for example a blown fuse: P1 alarm `op` `">="` and `"<="`; power sensing rules can watch voltage, the lowest phase, and raise the alarm at or under a limit |
| 261214 | akhe | P1 meter simulator: KiCad schematics and PCBs for a USB to TTL board and an ESP32-C3 SuperMini board |
| 261214 | akhe | The five new illustrations made smaller (1400 px wide, about 100 KB each instead of 1.2–1.7 MB) so the pages load faster |
| 261214 | akhe | Start page: live demo at demo.vscp.org with a picture; link from the Power meter page |
| 261214 | akhe | Clicking a schematic or diagram opens the full-size picture in a new tab (was a 404 page) |
| 261213 | akhe | Schematic rev D: repeater output optional, its parts DNP by default |
| 261213 | akhe | New page: P1 meter simulator (ESP32-C3 and PC with a USB to TTL adapter), with schematics |
| 261213 | akhe | Saving the WiFi page reconnects with changed network and IP settings |
| 261213 | akhe | WiFi transmit power and radio start delay can be set on the WiFi page, `event-gap` in the P1 parser configuration |
| 261213 | akhe | Schematic rev D: TPS2553 current limit (about 180 mA) replaces the Q3 soft start, C6 1000 µF. Firmware: WiFi transmit power 11 dBm, partial RF calibration, WiFi reconnect back-off, at least 50 ms between paced events |
| 261213 | akhe | Hardware page shows the revision D schematic (PNG and PDF) |
| 261213 | akhe | Schematic rev D: slow start so the reservoir capacitor C6 can charge (soft start Q3 on +5V, C1 10 µF, radio start delayed after power-up). Measurement events spread evenly over the event interval |
| 261203 | akhe | Getting started: VS Code multi-root workspace note — pick the firmware folder with "ESP-IDF: Pick a Workspace Folder" before building |
| 261203 | akhe | Open box alert: Hall sensor settings page, Alarm / Alarm reset events. ESP32-C3 builds use size optimization |
| 261203 | akhe | Schematic rev D: open box Hall sensor (SS49E) on GPIO3, two-colour LED D1 on the board |
| 261203 | akhe | New page: Security, explained for non-experts. Backup file secrets described as scrambled, not encrypted. Random WiFi setup code per node. TLS for the VSCP link server. Known weak spots |
| 261203 | akhe | Nodes from older firmware get encryption switched on for UDP and multicast once, at the first start |
| 261203 | akhe | UDP and multicast encrypted by default, AES-128, AES-192 or AES-256 set on the Module page. Websocket login uses the AES variant of the key length, and ws1 binary replies and events are encrypted like the client's frames. P1 parser alarms: an "on" and "off" alarm with the same variable and alarm byte form a pair (one Alarm reset per Alarm) |
| 261203 | akhe | New pages: What is VSCP, and Examples (alarms, load shedding with multicast), with diagrams |
| 261203 | akhe | Schematic of revision C added to the hardware page |
| 261203 | akhe | Repeater: pass the meter data on to a second P1 device |
| 261203 | akhe | Averaging of power, current and voltage over the event interval |
| 261203 | akhe | Meters reported to work (from esphome-p1reader) added to the introduction |
| 261203 | akhe | Warnings about M-Bus ports (27 V) and input capacitance (C6), binary HDLC format detection |
| 261203 | akhe | Hardware page updated for board revision C: GPIO9 pull-up and Boot jumper, RXD fix, connectors, power, strapping pins and flashing |
| 261203 | akhe | Moved to the standard VSCP docsify layout. Added node GUID, meter input inversion, power sensing, device functionality and P1/HAN by country. BLE advertising note moved here from firmware/docs |
| 261202 | akhe | First version: power page, HAN P1 parser, VSCP events, link client, HTTP API |

[filename](./bottom-copyright.md ':include')
