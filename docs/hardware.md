# Hardware

The board is built around an **ESP32-C3-WROOM-02** module. The schematic and
PCB are in the `kicad` folder.

## HAN / P1 connector

The meter is connected with an RJ12 (6P6C) cable. Pin use follows DSMR 5.0.2:

| RJ12 pin | DSMR signal | On the board |
| :------: | ----------- | ------------ |
| 1 | +5 V power supply | Powers the board (via the R-78B3.3 regulator) |
| 2 | Data request (REQ) | Tied to +5 V, so the meter always sends |
| 3 | Data GND | GND |
| 4 | – | Not connected |
| 5 | Data | To transistor Q1 (pulled up to +5 V with 4k7) |
| 6 | Power GND | GND |

## Data signal

The P1 data line is an open collector output with **inverted** logic. On the
board, transistor Q1 (BC847) inverts it again and shifts it to 3.3 V, so the
ESP32 receives a normal UART signal on its RXD pin (GPIO20).

The firmware reads the meter with UART1 on GPIO20 at 115200 baud, 8N1.

| Setting | Default | Where |
| ------- | ------- | ----- |
| RX pin | GPIO20 | `serial.rx-gpio` in the [parser configuration](p1-parser.md) |
| Invert RX (in the ESP32 UART) | off | **Invert the meter input** on the P1 page, `serial.rx-invert` |

?> R10 (0 Ω) can bypass the transistor. If the board is built that way, the
signal reaches the ESP32 still inverted: turn on **Invert the meter input**
(Configuration → HAN P1 Parser → Meter input), or set `"rx-invert": true`.
See [Inverting the input](p1-parser.md#inverting-the-input).

!> In the current schematic the `RXD` net label is only on the ESP32 pin and
not yet on the collector of Q1. Check this connection on your board.

UART0 (GPIO20/21) is also the log console. The parser takes GPIO20 as input,
so the console can no longer receive, but log output on GPIO21 and on the USB
serial port is not affected.

## Other connections

| Function | ESP32-C3 pin |
| -------- | ------------ |
| LED A (WiFi) | GPIO0 |
| LED B (status) | GPIO1 |
| USB (serial/JTAG) | GPIO18, GPIO19 |

?> The current firmware drives its LEDs on GPIO2 and GPIO4 (development
board), not on GPIO0/GPIO1. See [Device functionality](device-functionality.md#leds-and-button).

## Opening the design in KiCad

The schematic uses the `ESP32-C3-WROOM-02` symbol from Espressif's KiCad
library, which is not in the repository. The project's symbol library table
(`kicad/sym-lib-table`) expects it at:

```
kicad/lib/espressif-kicad-addon/symbols/Espressif.kicad_sym
```

To set it up:

1. Download the library from
   [espressif/kicad-libraries](https://github.com/espressif/kicad-libraries)
   (version 4.0.0 is used), or install *Espressif Library* with KiCad's
   Plugin and Content Manager.
2. Copy its contents (the `symbols`, `footprints` and `3dmodels` folders and
   `metadata.json`) to `kicad/lib/espressif-kicad-addon/`.

`kicad/lib/` is listed in `.gitignore`, so the library stays out of commits.
Without it, KiCad shows the ESP32-C3 module as a missing symbol. The rest of
the schematic and the PCB open normally.

[filename](./bottom-copyright.md ':include')
