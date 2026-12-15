## Manual for the VSCP Smart HAN port interface

**Document version:** ${/var/document-version} - ${/var/creation-time}
[HISTORY](./history.md)

  * [Repository for the module](https://github.com/grodansparadis/vscp-smart-han-port-interface)
  * This manual is available [here](https://grodansparadis.github.io/vscp-smart-han-port-interface/)
  * For printing: the whole manual as a [PDF](https://github.com/grodansparadis/vscp-smart-han-port-interface/releases/download/docs-latest/vscp-smart-han-port-interface.pdf ':target=_blank'), or on [one page](print.md) to print from the browser
  * Latest schematic for the module is in the [kicad folder](https://github.com/grodansparadis/vscp-smart-han-port-interface/tree/main/kicad)
  * Latest firmware for the module is in the [firmware folder](https://github.com/grodansparadis/vscp-smart-han-port-interface/tree/main/firmware)

# Introduction

The VSCP Smart HAN port interface is a small ESP32-C3 based node that connects
to the HAN (Home Area Network) port, also called the P1 port, of an
electricity meter. It reads the meter's telegrams, shows the readings on a
built in web page and sends them as [VSCP](vscp.md) events to the
rest of your system. New to VSCP? Read [What is VSCP](vscp.md). For ready
setups, see the [examples](examples.md): alarms on meter readings, and
turning off loads when the site draws too much.

?> The project is at prototype stage. Hardware and firmware are still changing.

## Features

- Reads HAN/P1 telegrams as specified by
  - **DSMR 5.0.2**, the Dutch Smart Meter Requirements, used as the base for
    most P1/HAN customer interfaces
  - **Swedish Branschrekommendation v2.0**, the Swedish industry profile for
    the HAN-P1 interface, built on DSMR 5.0.2
- Verifies every telegram with the DSMR CRC16
- [Power meter page](power-meter.md) with live readings, gauges and charts
- Energy per hour (last 24 hours) and per month and year (ten years), for
  both import and export, kept on the node
- [VSCP events](vscp-events.md) for every reading, with the same
  configuration format as the
  [vscpl2drv-energy-p1](https://github.com/grodansparadis/vscpl2drv-energy-p1)
  driver
- Alarms when a reading goes above or below a limit
- Repeater: passes the meter data on to a second P1 device, so two readers
  can share one port (needs an output stage on the board, see
  [Sharing the port](p1-parser.md#sharing-the-port-with-a-second-device))
- [Power sensing](power-sensing.md): phase current limits that send VSCP
  events and write Modbus TCP registers or coils
- Events over MQTT, the VSCP link protocol (TCP, as server and as client),
  UDP, multicast and websockets
- Configuration through the [web interface](web-interface.md)
- Firmware upgrade over the air

See [Device functionality](device-functionality.md) for a complete
description of what the node does.

## How it fits together

![](./images/telegram_data_flow.jpeg)

## Live demo

See the interface at work: [demo.vscp.org/power.html](https://demo.vscp.org/power.html)
shows live data from a node on an Ellevio meter in Sweden. The node sends the
meter readings about once a second as VSCP events, and the page receives them
through the VSCP MQTT demo server. It shows all the meter readings as gauges
or charts (import and export, power, voltage and current per phase, reactive
power, energy totals) and builds the energy used per hour while the page is
open.

[![The live power meter demo at demo.vscp.org](images/demo_power.png)](https://demo.vscp.org/power.html ':target=_blank')



## Supported meters

Any meter that sends unencrypted DSMR 4 or 5 style telegrams on its HAN/P1
port should work. Telegrams without a CRC (DSMR 2.2 and 3) are also accepted.
Encrypted ports (Luxembourg, Denmark, Austria) and M-Bus/DLMS ports (Norway,
Austria, Swedish HAN-NVE) are not supported. See
[P1/HAN port by country](han-p1-standards.md).

The firmware has been checked against telegrams from:

| Meter | Country | Notes |
| ----- | ------- | ----- |
| Sagemcom T211 | Sweden (Ellevio) | One telegram per second. Example in `tests/output_example_sagemcom-t211.txt` |

### Reported to work with the same telegram format

The [esphome-p1reader](https://github.com/psvanstrom/esphome-p1reader) project
reads the same Swedish ASCII P1 telegrams and the same values as this node, and
lists these meters as verified. They are expected to work here too, but
have **not been tested with this node**:

| Meter | Grid company (Sweden) | Notes |
| ----- | --------------------- | ----- |
| Sagemcom T211 | Ellevio, Skånska Energi | Also tested with this node (above) |
| Landis+Gyr E360 | | Older meter firmware can stop sending after a while. If telegrams stop until the meter is restarted, ask the grid company about a firmware update |
| Itron A300 | Borås Elnät | |
| Sanxing SX631 (S34U18) | Vattenfall | |
| KAIFA MA304H4**E** | Nacka Energi | **Warning:** not the MA304H4**D**: that one has an M-Bus port with about 27 V on pin 1 and will damage the board |
| KAIFA CL109 | Öresundskraft | |
| Aidon | Tekniska Verken | Only when the port sends ASCII P1. Some Aidon meters (6442SE, 653X) send binary HDLC frames instead; the node detects this and the P1 page says so. See [Sweden](han-p1-standards.md#sweden) |
| Kamstrup Omnia | Göteborg Energi | |

If you run the node on another meter, please report it, with an example
telegram, in the
[repository](https://github.com/grodansparadis/vscp-smart-han-port-interface/issues).

Dutch meters that report energy per tariff only (`1-0:1.8.1` and `1-0:1.8.2`)
are handled: the power page shows the sum of the tariffs.

## License

The firmware and hardware are MIT licensed. Copyright © 2022-2026 Åke Hedman,
the VSCP project.

## VSCP

![VSCP logo](./images/logo_100.png)

VSCP is a free and open automation protocol for IoT and m2m devices. See [What is VSCP](vscp.md) for how it works, and visit [the VSCP site](https://www.vscp.org) for more information.

**VSCP is free.** Placed in the **public domain**. Free to use. Free to change. Free to do whatever you want to do with it. VSCP is not owned by anyone. VSCP will stay free and gratis forever.

The specification for the VSCP protocol is [here](https://docs.vscp.org).

VSCP documentation for various parts can be found [here](https://docs.vscp.org/).

[filename](./bottom-copyright.md ':include')
