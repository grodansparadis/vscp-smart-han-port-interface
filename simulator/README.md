# P1 meter simulator (ESP32-C3)

An ESP32-C3, or a PC with a USB to TTL serial adapter (see
[PC program](#pc-program-with-a-usb-to-ttl-serial-adapter)), that behaves
like the P1 port of an electricity meter. It sends a
telegram every 1 or 10 seconds with the same layout, signal levels and CRC as a
real meter, so a P1 reader (such as the VSCP smart HAN port interface in this
repository) can be tested on the bench without a meter.

The values are random, but behave like a real household:

- a background load per phase that drifts slowly, higher in winter
- appliances that switch on and off at random, more often in the morning and
  evening: fridge, kettle, microwave, dishwasher, washing machine, oven
  (three phase), heat pump (three phase) and an 11 kW EV charger
- optional solar panels: production from morning to evening, with clouds,
  shorter days and less sun in winter. When production is higher than the
  load, the meter exports
- voltages around 230 V that drop a little under load and rise with export,
  currents from the active and reactive power
- energy totals (import, export, reactive) that follow the power, so they
  never go backwards
- the meter clock in local time with W (winter) or S (summer)

## Profiles

| Profile | Like | Telegram |
| ------- | ---- | -------- |
| **SE** (default) | Swedish HAN port, Branschrekommendation v2.0, for example a Sagemcom T211 | `1-0:1.8.0`–`4.8.0` totals, `1.7.0`–`4.7.0`, active and reactive power per phase (`21.7.0` … `64.7.0`), voltages, currents with one decimal. About 710 bytes |
| **NL** | Dutch DSMR 5.0.2 | `1-3:0.2.8(50)`, equipment id, energy per tariff (`1.8.1`, `1.8.2`, `2.8.1`, `2.8.2`), tariff indicator, power failure counters and log, voltage sags and swells, whole ampere currents, gas meter on M-Bus channel 1 (`0-1:24.2.1`, every 5 minutes). About 880 bytes |

Example (SE):

```
/ELL5\253833635_A

0-0:1.0.0(261215120010W)
1-0:1.8.0(00011453.848*kWh)
1-0:2.8.0(00001380.836*kWh)
1-0:3.8.0(00000193.673*kvarh)
1-0:4.8.0(00001140.291*kvarh)
1-0:1.7.0(0000.000*kW)
1-0:2.7.0(0000.718*kW)
...
1-0:32.7.0(228.0*V)
1-0:52.7.0(231.4*V)
1-0:72.7.0(235.2*V)
1-0:31.7.0(001.9*A)
1-0:51.7.0(000.6*A)
1-0:71.7.0(000.7*A)
!8EE7
```

Lines end with CR LF. The CRC is CRC16/ARC over everything from `/` up to and
including `!`, as DSMR specifies.

## Wiring

Schematics: [ESP32-C3](../docs/images/simulator-esp32c3.svg),
[USB to TTL adapter](../docs/images/simulator-usb-ttl.svg). They are also on
the [P1 meter simulator](../docs/simulator.md) page of the documentation, and
are drawn by `tools/schematics.py`.

Ready-made boards (KiCad schematic, PCB, parts list and Gerbers) for both
versions are in [hardware/](hardware/README.md).

A meter's P1 port is an RJ12 (6P6C) socket. The reader's cable plugs into it.

| RJ12 pin | Signal | Simulator |
| :------: | ------ | --------- |
| 1 | +5 V supply for the reader | 5 V from the ESP32-C3 board's USB, through a current limit (see below) |
| 2 | Data request (REQ), from the reader | Optional: to the REQ GPIO through a voltage divider |
| 3 | Data GND | GND |
| 4 | – | Not connected |
| 5 | Data, open collector | Collector of the output transistor |
| 6 | Power GND | GND |

### Data output (pin 5)

A real meter's data output is an open collector (an optocoupler) with inverted
logic: the line is pulled low when idle, and the reader provides the pull-up
(on the VSCP board R1, 4.7 kΩ to +5 V). The ESP32-C3 is not 5 V tolerant, so
use a transistor:

```
GPIO7 ──[ 1 kΩ ]──┬── B  BC847 (or 2N3904)
                  │     C ──────────── RJ12 pin 5 (Data)
               [ 10 kΩ ]
                  │     E ──┐
GND ──────────────┴─────────┴──────── RJ12 pins 3 and 6
```

With this stage, leave **Invert the data output** off: the UART's idle level
(high) turns the transistor on and pulls the line low, as a meter does.

To look at the signal with a logic analyser or a 3.3 V USB serial adapter
instead, connect GPIO7 directly (no transistor, no 5 V pull-up) and turn
**Invert the data output** on.

### Supply (pin 1)

The reader is powered from pin 1. A real P1 port gives 5 V and at most
250 mA, and some meters switch the port off above that. To test the reader
under the same limit, feed pin 1 from the board's 5 V pin through a current
limit:

- simple: a 250 mA resettable fuse (PTC), or
- like a meter: a TPS2553 current limited switch with RILIM chosen for about
  250 mA (see the TPS2553 datasheet), EN tied to IN.

A shunt (for example 1 Ω) in the pin 1 line lets you watch the reader's
current with an oscilloscope.

### Data request (pin 2, optional)

A real meter sends only while the reader holds REQ high (4–5.5 V). To
simulate that, connect pin 2 to the REQ GPIO through a divider, and set
**Data request input GPIO** in menuconfig:

```
RJ12 pin 2 ──[ 10 kΩ ]──┬── GPIO6
                        [ 20 kΩ ]
GND ────────────────────┘
```

5 V gives 3.3 V at the GPIO. The GPIO has a pull-down, so nothing is sent while
no reader is connected. The VSCP board ties REQ to its 5 V input, so it always
requests data.

## Settings (menuconfig)

`idf.py menuconfig` → **P1 meter simulator**:

| Setting | Default | |
| ------- | ------- | - |
| Meter profile | SE | SE or NL, see above |
| Meter identification | profile default | Header text after `/` |
| Seconds between telegrams | 10 (SE), 1 (NL) | 1–60 |
| Baud rate | 115200 | 9600 for DSMR 2.2, with 7E1 |
| 7E1 instead of 8N1 | off | DSMR 2.2 |
| Data output GPIO | 7 | UART1 TX |
| Invert the data output | off | On for a direct 3.3 V connection, see above |
| Data request input GPIO | -1 | -1 = always send |
| LED GPIO | -1 | On while a telegram is sent |
| Solar panels, peak power | on, 6000 W | |
| Energy import total at start | 11350 kWh | |
| Meter time at start | build time | `YYYY-MM-DD hh:mm:ss`, the clock then runs on |
| Random seed | 0 | 0 = different values at every start; set a number to repeat a run |
| Telegrams with a wrong CRC | 0 % | To test that the reader drops them |
| Print every telegram on the console | off | |

The simulator has no network and no real time clock: the meter time starts at
the configured time at every power-up, and the totals start from the
configured value.

## Build and flash

Any ESP32-C3 board works (ESP32-C3-DevKitM-1, SuperMini, …). From an ESP-IDF
terminal:

```sh
cd simulator
idf.py set-target esp32c3     # once
idf.py build
idf.py -p /dev/ttyACM0 flash monitor
```

The console (USB serial/JTAG) logs one line per telegram:

```
I (10234) p1sim: #1 712 bytes  export 0.718 kW  L1 1.9 A 228.0 V  import 11453.848 kWh  export 1380.836 kWh
```

## PC program with a USB to TTL serial adapter

Without an ESP32-C3, a PC can be the meter: `pc/p1sim-pc` sends the same
telegrams (same generator, `main/p1sim.c`) on a serial port. It runs on Linux,
macOS and WSL. The meter time follows the PC clock.

```sh
cd simulator/pc
make
./p1sim-pc /dev/ttyUSB0                  # SE profile, every 10 s
./p1sim-pc -p nl /dev/ttyUSB0            # DSMR 5.0.2, every second
./p1sim-pc -s 60 /dev/ttyUSB0            # one simulated minute per telegram second: a day in 24 minutes
./p1sim-pc -e 5 /dev/ttyUSB0             # 5 % of the telegrams with a wrong CRC
./p1sim-pc --stdout -n 3                 # just print three telegrams
./p1sim-pc -h                            # all options
```

| Option | |
| ------ | - |
| `-p se\|nl` | Profile (default `se`) |
| `-i S` | Seconds between telegrams (default 10 for `se`, 1 for `nl`) |
| `-b N`, `-7` | Baud rate (default 115200), 7E1 for DSMR 2.2 |
| `-s N` | Speed: N simulated seconds per real second |
| `-n N` | Stop after N telegrams |
| `-H TEXT`, `-k N`, `-S W`, `-t T`, `-r N` | Header, import total at start, solar peak power (0 = none), start time, random seed |
| `-e PCT` | Share of telegrams with a wrong CRC |
| `-c` | Send only while CTS is active (data request, see below) |
| `-o`, `-v`, `-q` | Print to stdout instead of a port, also print what is sent, no status lines |

### Adapter

Any USB to TTL serial adapter works (FT232R, CH340, CP2102, 3.3 V or 5 V
logic). Its TXD idles high like the ESP32's, so it uses the same transistor
stage as above:

```
USB to TTL adapter                                   RJ12 to the reader

  5V  ──────────[ PTC 250 mA ]─────────────────────── pin 1  +5 V

                                    ┌──────────────── pin 5  Data
                                    │ C
  TXD ──[ 1 kΩ ]──┬──────────── B  BC847
                  │                 │ E
               [ 10 kΩ ]            │
                  │                 │
  GND ────────────┴─────────────────┴──────────────── pins 3 and 6  GND
```

- **Data:** TXD → 1 kΩ → base of a BC847 (or 2N3904), 10 kΩ from base to
  GND, emitter to GND, collector to RJ12 pin 5. The reader provides the
  pull-up.
- **Supply:** the adapter's 5 V pin (USB VBUS) to RJ12 pin 1, through a
  250 mA PTC fuse to stay within the P1 limit. Many adapters can give only
  about 500 mA in total, so don't use a larger fuse.
- **GND:** to RJ12 pins 3 and 6.
- **Data request (optional, with `-c`):** RJ12 pin 2 → 10 kΩ → base of a
  second BC847, 10 kΩ from base to GND, emitter to GND, collector to the
  adapter's CTS, and 10 kΩ from CTS to the adapter's logic supply (VCCIO,
  3.3 V or 5 V). When the reader raises REQ, the transistor pulls CTS low,
  which the PC sees as CTS active.

An FT232R can also invert TXD in its EEPROM (FT_PROG, "Invert TXD"). Then
TXD gives the P1 levels itself and can go straight to a 3.3 V reader, without
the transistor (never to a 5 V pull-up).

On Windows, use WSL and pass the adapter through with `usbipd`.

## Testing on a PC

The telegram generator (`main/p1sim.c`) has no ESP-IDF dependencies. The test
in `test/` runs three simulated days for each profile and feeds every
telegram, byte by byte, to the reader's own parser (`firmware/main/p1parser.c`):
every telegram must be accepted with a valid CRC, a telegram with a wrong CRC
must be rejected, and the totals must never go backwards.

```sh
cd simulator/pc
make test                # checks, prints one telegram of each profile
./test_p1sim day         # also the power over a summer day, every 30 minutes
```

## Reader settings

On the VSCP board, use the default P1 parser settings (GPIO20, 115200 8N1,
**Invert the meter input** off). For the NL profile, the board sums
`1.8.1` + `1.8.2` into the import total on the power page by itself; add
items for the tariff registers if you want them as events.
