# Introduction

The VSCP Smart HAN port interface is a small ESP32-C3 based node that connects
to the HAN (Home Area Network) port, also called the P1 port, of an
electricity meter. It reads the meter's telegrams, shows the readings on a
built in web page and sends them as [VSCP](https://www.vscp.org) events to the
rest of your system.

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
- Events over MQTT, the VSCP link protocol (TCP, as server and as client),
  UDP, multicast and websockets
- Configuration through the [web interface](web-interface.md)
- Firmware upgrade over the air

## How it fits together

```
 Electricity meter                 HAN port interface                       Your system
 ┌─────────────┐  P1 telegram  ┌──────────────────────────┐
 │  HAN / P1   │──────────────▶│ UART ─▶ P1 parser ─┬─▶ Power page, history │──▶ Browser
 │  (RJ12)     │  115200 8N1   │                    └─▶ VSCP events        │──▶ MQTT, VSCP link,
 └─────────────┘  every 1-10 s └──────────────────────────┘                     UDP, multicast, websockets
```

## Supported meters

Any meter that sends DSMR 4 or 5 style telegrams on its HAN/P1 port should
work. Telegrams without a CRC (DSMR 2.2 and 3) are also accepted.

The firmware has been checked against telegrams from:

| Meter | Country | Notes |
| ----- | ------- | ----- |
| Sagemcom T211 | Sweden (Ellevio) | One telegram per second. Example in `tests/output_example_sagemcom-t211.txt` |

Dutch meters that report energy per tariff only (`1-0:1.8.1` and `1-0:1.8.2`)
are handled: the power page shows the sum of the tariffs.

## License

MIT. Copyright © 2022-2026 Åke Hedman, the VSCP project.
