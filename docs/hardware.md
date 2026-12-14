# Hardware

This page describes board **revision C** (2026-12-02). The board is built
around an **ESP32-C3-WROOM-02** module. The design files are in the `kicad`
folder:

| File | Contents |
| ---- | -------- |
| `kicad/ble-han-port-if.kicad_sch`, `.kicad_pcb`, `.kicad_pro` | KiCad schematic, PCB and project |
| `kicad/schema_rev_d.pdf` | Schematic of revision D as PDF (schematic only, the PCB is still rev C) |
| `kicad/schema_rev_c.pdf` | Schematic of revision C as PDF |
| `gerbers/ble-han-port-if_rev_c.zip` | Gerbers and drill files, ready to upload to a board maker |
| `kicad/DRC.rpt` | Design rule check of rev C: no violations |

The board has two copper layers. The smallest hole is 0.3 mm (the vias under
the ESP32 module), so it can be made with standard two-layer settings, for
example at JLCPCB.

## Schematic

[![Schematic, revision D](images/schema_rev_d.png)](images/schema_rev_d.png ':ignore :target=_blank')

*Schematic of revision D. Click to enlarge, or open the
[PDF](https://github.com/grodansparadis/vscp-smart-han-port-interface/blob/main/kicad/schema_rev_d.pdf)
for full detail. Revision D is so far only in the schematic: the PCB, the
Gerbers and the parts list on this page are revision C, apart from the parts
marked rev D. The
[revision C schematic](https://github.com/grodansparadis/vscp-smart-han-port-interface/blob/main/kicad/schema_rev_c.pdf)
is still available.*

| Area in the schematic | Contents |
| --------------------- | -------- |
| Bottom left | Meter connector J1, input transistor Q1 with R1 and R3 |
| Bottom middle | Power: regulator U2 (R-78B3.3), C2 and C5 |
| Top middle | ESP32-C3-WROOM-02 module U1 with decoupling C3, C4 and optional C6 |
| Left | Reset (J2, R2, C1) and the two-colour LED (J3, R4, R5) |
| Right | USB debug connector J4 (R6, R7), strapping pull-ups R8–R10 and the Boot jumper J5 |
| Top right (rev D) | Open box Hall sensor U3 (R13, R14, C7, C8) and the two-colour LED D1 |
| Middle right (rev D) | Repeater output Q2, R11, R12, J6, JP1 |
| Bottom left, below J1 (rev D) | Current limit of +5V: U4 (TPS2553), R15, C9 |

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
| U4 TPS2553DBV, R15 (150 kΩ 1 %), C9 (100 nF) | Current limit (rev D): passes the meter's 5 V (VIN, J1 pin 1) to the +5 V rail, at most about 180 mA |
| U2, Recom R-78B3.3-1.0 | Switching regulator, +5 V from the meter to +3.3 V |
| C2 (10 µF, 50 V) | +5 V input |
| C3, C4, C5 (0.1 µF, 10 µF, 1 µF) | +3.3 V decoupling |
| C6 (1000 µF, low ESR) | Reservoir capacitor on +3.3 V. Fit it on rev D, see below |

The P1 port supplies at most **250 mA** at 5 V, and some meters switch the port
off above that (Aidon meters at about 280 mA). Charging a large capacitor at
power-up draws a current surge that can trip this limit, so the board may then
fail to start from cold. For an explanation without electronics background, see
[The power dilemma, in plain words](simulator.md#the-power-dilemma-in-plain-words).

### Current limit and slow start (rev D)

Revision D keeps the board within the port's limit in hardware, and starts up
slowly so that C6 can charge before the ESP32 draws its high current peaks:

1. **Current limit on +5 V.** The power switch U4 (TI TPS2553, the standard
   auto-retry version, not the latch-off TPS2553-1) sits between J1 pin 1
   (net VIN) and the +5 V rail. EN is tied to IN, so it is always on. R15
   (150 kΩ, 1 %) from ILIM to GND sets the limit to about **180 mA** (154–209 mA
   with tolerances), below the port's 250 mA. C9 (100 nF) decouples IN.
   FAULT is not used. The limit also charges C2, U2 and C6 slowly at
   power-up, and U4 has its own soft start.
2. **Reservoir C6.** At 5 V and about 90 % efficiency, 180 mA gives about
   245 mA at 3.3 V. WiFi transmission can briefly draw more (up to about
   335 mA at full power). C6 on +3.3 V covers the difference: 1000 µF drops
   about 0.2 V for 100 mA during 2 ms. Use a low-ESR part, 6.3 V or more
   (8 mm diameter, 3.5 mm pitch).
3. **Later ESP32 reset release.** C1 on EN is 10 µF (was 1 µF). With R2
   (10 kΩ) the module comes out of reset about 0.1 s after +3.3 V is up.
4. **Firmware.** After a power-on or brownout reset the firmware waits
   500 ms before it starts WiFi and BLE. It also limits the WiFi transmit
   power to 11 dBm. Both are set under **Configuration → WiFi → Power**
   (the defaults come from `CONFIG_SMP1_POWERUP_RADIO_DELAY_MS` and
   `CONFIG_SMP1_WIFI_MAX_TX_POWER_DBM`). It does only a partial RF calibration
   at start, waits longer and longer (1, 2, 4, 8, 16, then 30 s) between WiFi
   reconnect attempts, and spreads the measurement events over the event
   interval, at least `event-gap` (50 ms) apart (see
   [Spreading the events](p1-parser.md#spreading-the-events)).

A larger reservoir on the 5 V side (after U4), as some P1 designs use, helps
only if the 3.3 V converter works down to about 4 V input. Check the
R-78B3.3 input range before trying it.

On a revision C board (no current limit), fit C6 only if the node restarts
when WiFi transmits, and stay at 47–100 µF: a larger capacitor can trip the
port at power-up.

?> The values are calculated, not yet measured on a board. With an
oscilloscope, check the P1 current (a shunt in the VIN line), +5 V and +3.3 V
at cold start, with weak WiFi, during an access point outage and during full
telegram bursts. +3.3 V should stay between 3.0 and 3.6 V without resets.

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
| **J2** Reset | 1 GND, 2 EN | Short to reset. EN has R2 (10 kΩ) to +3.3 V and C1 (10 µF, 1 µF before rev D) to GND |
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

## Repeater output

The firmware can pass the meter data on to a second P1 device (see
[Sharing the port](p1-parser.md#sharing-the-port-with-a-second-device)).
Board revision C has **no output stage** for this. Below is the proposed
stage for **revision D**: a mirror of the input stage, with a second
connector. It is drawn in the KiCad schematic (net `REPEAT` from GPIO10), but
the PCB has not been updated yet, so the rev C Gerbers don't include it.

The repeater is **optional**. Its parts (Q2, R11, R12, J6 and JP1) are marked
**DNP** (do not populate) in the schematic, so they are left out of the BOM
and a standard board is built without them. To use the repeater, fit Q2, R11,
R12 and J6 (and close JP1 only if the second device needs power), then set
`repeat-gpio` to 10. Without these parts, GPIO10 is unconnected and the
firmware's repeater stays off (`repeat-gpio` -1, the default).

### Proposed circuit (rev D)

```
                    +3V3
                     |
                    [R12]  10 kΩ  keeps Q2 on while the ESP32 resets
                     |
 U1 GPIO10 ----------+----[R11]----+         J6  RJ12 6P6C (to the second device)
 (pad 10)                  4.7 kΩ  |            1  +5V  ---- JP1 (solder jumper, open) ---- +5V
                                   |  |C        2  REQ       not connected
                                   +--|  Q2     3  Data GND --------------------------------- GND
                                  B   |  BC847  4  NC
                                      |E        5  Data  ------------------------------------ Q2 collector
                                      |         6  GND  ------------------------------------- GND
                                     GND
```

| Ref | Part | Function |
| --- | ---- | -------- |
| Q2 | BC847, SOT-23 (same as Q1) | Open collector output, inverts the 3.3 V UART signal to P1 logic |
| R11 | 4.7 kΩ, 0805 | Base resistor, about 0.55 mA base current |
| R12 | 10 kΩ, 0805 | Pull-up on GPIO10. Holds Q2 on (line low, the P1 idle level) while the ESP32 resets or boots, so the second device doesn't see a long "break" |
| J6 | 6-pin header like J1 in the schematic, or an RJ12 6P6C socket | Connector for the second device |
| JP1 | Solder jumper, open by default (DNP: not part of the standard build) | Passes the meter's +5 V on to the second device. Close it only if both devices together stay within the meter's 250 mA |

**How it works.** The second device has its own pull-up on the data line, as
it would on a meter. The ESP32's UART idles high, which turns Q2 on and pulls
the line low: that is the idle level of a P1 line, the same as the meter's.
Each start bit turns Q2 off and the line goes high. So the firmware setting
**Invert the repeater output** stays **off** with this stage, and
`repeat-gpio` is **10**.

**Why GPIO10 and not GPIO21.** GPIO21 is free on rev C but it is the
ESP32-C3's UART0 TX: the boot ROM prints its boot log there after every
reset, and the second device would receive that as meter data. GPIO10 has no
boot, strapping or JTAG function. (GPIO3, the other candidate, is now used
by the [open box sensor](#open-box-alert-rev-d).)

**Data request (pin 2).** Left unconnected: this board's meter port always
sends (REQ is tied high on J1), so the second device's request makes no
difference. Route it to a test pad if you want the option of reading it later.

**Layout.** Place Q2, R11 and R12 close to J6. The output carries the same
115200 baud signal as the input, so no special routing is needed. Keep the
data line away from the module's antenna end like the other connectors.

## Open box alert (rev D)

A magnet in the lid and a Hall sensor on the board tell when the box is
opened. Like the repeater stage, it is drawn in the KiCad schematic but not
yet on the PCB.

```
          +5V
           |
     +-----+
     |     |1 Vcc
   [C8]  +-+--------+ 3 Vout       R13 10 kΩ           HALL
  100 nF | U3 SS49E |-------------[R13]------+----+---------- U1 GPIO3 (ADC1_CH3)
     |   +-+--------+                        |    |
    GND    |2 GND                          [R14] [C7]
          GND                         10 kΩ  |    | 100 nF
                                            GND  GND
```

| Ref | Part | Function |
| --- | ---- | -------- |
| U3 | SS49E (SS49EUA), TO-92, linear Hall sensor | Gives a voltage that follows the magnetic field: half the supply with no magnet, higher or lower near a magnet depending on which pole faces it |
| R13, R14 | 10 kΩ, 0805 | Halve the sensor output so it stays inside the ESP32-C3 ADC range (about 0–2.5 V) |
| C7 | 100 nF, 0805 | Filters noise at the ADC input |
| C8 | 100 nF, 0805 | Decouples the sensor supply, close to U3 |

**Why +5 V.** Datasheet copies of the SS49E differ: older ones give a 4.5–6 V
supply, others 2.7–6.5 V. Running it from the meter's +5 V works in both
cases. The output then swings about 0.9–4.2 V around 2.5 V; after R13/R14 the
ADC sees about **1.25 V with no magnet**, and roughly 0.45–2.1 V at full
field. The sensor is ratiometric, so if the meter's 5 V moves by 5 %, the
no-magnet level moves by about 60 mV. A detection threshold should be well
above that.

**How the alert works.** With the lid closed, the magnet sits close to U3
and pushes the voltage well away from 1.25 V: at the sensor's typical
1.4 mV/gauss, 300 gauss gives about 0.2 V at the ADC. When the lid opens, the
voltage falls back towards 1.25 V. Firmware compares how far the reading is
from the no-magnet level, so it doesn't matter which pole of the magnet faces
the sensor.

**Mounting.** Put U3 near the board edge under the lid, with its flat face
towards the magnet. A small neodymium magnet (for example 10 × 3 mm) glued in
the lid 5–10 mm above the sensor is plenty. Test with the lid closed and open
before fixing the magnet.

The firmware reads the sensor and sends the alarms: see
[Open box alert](device-functionality.md#open-box-alert) for the settings.

## Two-colour LED on the board (rev D)

D1 is a 5 mm red/green LED with a common cathode, fitted on the board in
parallel with J3. Fit **either D1 or an external LED on J3**, not both: two
LEDs on the same 470 Ω resistors share the current and both get dim.

| D1 pin | Connects to | Drives |
| ------ | ----------- | ------ |
| 1 A1 (red) | R4, net `LEDA_R` | GPIO0, the WiFi LED |
| 2 K (common cathode) | GND | |
| 3 A2 (green) | R5, net `LEDB_G` | GPIO1, the status LED |

With R4/R5 at 470 Ω and a standard red/green LED (about 2 V forward voltage),
each colour gets about 2.5–3 mA. That is enough indoors. If both colours are
lit, the LED looks yellow. Check the LED's datasheet for the pin order:
common-cathode two-colour LEDs usually have the cathode in the middle, but
which side is red varies.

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
