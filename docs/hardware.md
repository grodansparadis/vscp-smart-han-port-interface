# Hardware

This page describes board **revision C** (2026-12-02). The board is built
around an **ESP32-C3-WROOM-02** module. The design files are in the `kicad`
folder:

| File | Contents |
| ---- | -------- |
| `kicad/ble-han-port-if.kicad_sch`, `.kicad_pcb`, `.kicad_pro` | KiCad schematic, PCB and project |
| `kicad/schema_rev_c.pdf` | Schematic as PDF |
| `gerbers/ble-han-port-if_rev_c.zip` | Gerbers and drill files, ready to upload to a board maker |
| `kicad/DRC.rpt` | Design rule check of rev C: no violations |

The board has two copper layers. The smallest hole is 0.3 mm (the vias under
the ESP32 module), so it can be made with standard two-layer settings, for
example at JLCPCB.

## Changes in revision C

- **GPIO9 pull-up and Boot jumper.** R10 (10 kΩ) pulls GPIO9 up, so the
  module always starts the firmware from flash. The new 2-pin header J5
  (**Boot**) connects GPIO9 to GND for download mode. Before revision C,
  GPIO9 was not connected.
- **Meter data reaches the ESP32.** The `RXD` net now joins the collector of
  Q1 to GPIO20. In revision B, the label was only on the ESP32 pin.
- **No transistor bypass.** The 0 Ω bypass across Q1 (the old R10) is gone.
  Q1 is always fitted.
- **Strapping pull-ups.** GPIO2 (R8) and GPIO8 (R9) have 10 kΩ pull-ups.
- **Manufacturing.** The vias in the module's ground pad are 0.3 mm instead
  of 0.2 mm, ground pads have solid connections to the copper fill, and
  stitching vias join the top and bottom ground fills.

## HAN / P1 connector

!> Connect the board only to a **P1** port (5 V on pin 1). M-Bus HAN ports
carry about **27 V** on pin 1 and will damage the board: pin 1 feeds the +5 V
rail directly. Watch out for look-alike meters, for example the KAIFA
MA304H4**D** (M-Bus) against the MA304H4**E** (P1). See
[P1/HAN port by country](han-p1-standards.md#sweden).

The meter cable (RJ12, 6P6C) connects to the 6-pin header **J1**. Pin use
follows DSMR 5.0.2:

| J1 / RJ12 pin | DSMR signal | On the board |
| :-----------: | ----------- | ------------ |
| 1 | +5 V power supply | Powers the board through U2 |
| 2 | Data request (REQ) | Tied to +5 V, so the meter always sends |
| 3 | Data GND | GND |
| 4 | – | Not connected |
| 5 | Data | Base of transistor Q1, pulled up to +5 V with R1 (4.7 kΩ) |
| 6 | Power GND | GND |

## Power

| Part | Function |
| ---- | -------- |
| U2, Recom R-78B3.3-1.0 | Switching regulator, +5 V from the meter to +3.3 V |
| C2 (10 µF, 50 V) | +5 V input |
| C3, C4, C5 (0.1 µF, 10 µF, 1 µF) | +3.3 V decoupling |
| C6 | Optional reservoir capacitor, not fitted by default. See below |

The P1 port supplies at most **250 mA** at 5 V, and some meters switch the port
off above that (Aidon meters at about 280 mA). Charging a large capacitor at
power-up draws a current surge that can trip this limit, so the board may then
fail to start from cold. Build the board **without C6** first. Fit C6 only if
the node restarts when WiFi transmits, start at the low end (about 47–100 µF)
and check that it still starts reliably when the cable is plugged in.

## Data signal

The P1 data line is an open collector output with **inverted** logic. Q1
(BC847) inverts it again and shifts it to 3.3 V: the meter's data drives
Q1's base through R1, and the collector, pulled up to +3.3 V by R3
(10 kΩ), goes to the ESP32's RXD pin (GPIO20). The ESP32 receives a normal
UART signal.

The firmware reads the meter with UART1 on GPIO20 at 115200 baud, 8N1.

| Setting | Default | Where |
| ------- | ------- | ----- |
| RX pin | GPIO20 | `serial.rx-gpio` in the [parser configuration](p1-parser.md) |
| Invert RX (in the ESP32 UART) | off | **Invert the meter input** on the P1 page, `serial.rx-invert` |

?> On this board, leave **Invert the meter input** off: Q1 already inverts
the signal. Turn it on only when the data line goes to the ESP32 without an
inverter, for example on a development board wired directly to the meter.
See [Inverting the input](p1-parser.md#inverting-the-input).

UART0 (GPIO20/21) is also the log console. The parser takes GPIO20 as input,
so the console can no longer receive. GPIO21 is not connected on the board,
so use the USB serial port (J4) for log output.

## Other connections

| Connector / function | Pins | ESP32-C3 |
| -------------------- | ---- | -------- |
| **J2** Reset | 1 GND, 2 EN | Short to reset. EN has R2 (10 kΩ) to +3.3 V and C1 (1 µF) to GND |
| **J5** Boot | 1 GND, 2 GPIO9 | Short while resetting to enter download mode |
| **J3** Two-colour LED, common cathode | 1 LED A (via R4, 470 Ω), 2 GND, 3 LED B (via R5, 470 Ω) | LED A on GPIO0, LED B on GPIO1 |
| **J4** Debug (USB serial and JTAG) | 1 +3.3 V, 2 D−, 3 D+, 4 GND | GPIO18/GPIO19 through R6/R7 (27 Ω). Do not connect USB VBUS (5 V) to pin 1 |

The firmware drives LED A as the WiFi LED and LED B as the status LED, and
reads J5 as its button. See [Device functionality](device-functionality.md#leds-and-button).

### Strapping pins

The ESP32-C3 reads three pins at reset to decide how to start:

| Pin | On the board | Normal start | Download mode |
| --- | ------------ | ------------ | ------------- |
| GPIO2 | R8, 10 kΩ to +3.3 V | High | High |
| GPIO8 | R9, 10 kΩ to +3.3 V | Any | High |
| GPIO9 | R10, 10 kΩ to +3.3 V, J5 to GND | High (J5 open) | Low (J5 shorted) |

To flash over USB, short **J5**, then short **J2** briefly (or power the
board up), and remove the J5 short. The module now waits in download mode
and `idf.py flash` works through J4. After flashing, reset with J2 to start
the new firmware. When the firmware is already running, `idf.py flash` over
USB usually resets into download mode by itself, without J5.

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
