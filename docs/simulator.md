# P1 meter simulator

To test the interface on the bench without an electricity meter, use the P1
meter simulator in the
[simulator](https://github.com/grodansparadis/vscp-smart-han-port-interface/tree/main/simulator)
folder. It behaves like a meter's P1 port: it supplies 5 V, sends a telegram
every 1 or 10 seconds with the same layout, signal levels and CRC as a real
meter, and can wait for the data request.

There are two ways to run it:

| | You need | Program |
| - | -------- | ------- |
| **ESP32-C3** | Any ESP32-C3 board, one transistor, three resistors, a PTC fuse | ESP-IDF project in `simulator/` |
| **PC** | A USB to TTL serial adapter (FT232R, CH340, CP2102, …), one transistor, two resistors, a PTC fuse | `simulator/pc/p1sim-pc` (Linux, macOS, WSL) |

Both send the same telegrams. They are made by the same code, which is tested
against this interface's own P1 parser.

## What it sends

The values are random, but behave like a real household:

- a background load on each phase that drifts slowly, higher in winter
- appliances that switch on and off at random, more often in the morning and
  evening: fridge, kettle, microwave, dishwasher, washing machine, oven, heat
  pump and an 11 kW EV charger
- solar panels (can be turned off): production from morning to evening, with
  clouds, and shorter days and less sun in winter. When the panels give more
  than the house uses, the meter exports
- voltages around 230 V that drop a little under load, and currents that follow
  the power
- energy totals that follow the power and never go backwards
- the meter clock, with `W` (winter) or `S` (summer) time

Two meter profiles:

| Profile | Like | Contents |
| ------- | ---- | -------- |
| **SE** (default) | Swedish HAN port, for example a Sagemcom T211 | Totals `1-0:1.8.0` to `4.8.0`, power `1.7.0` to `4.7.0`, active and reactive power per phase, voltages, currents. Every 10 s |
| **NL** | Dutch DSMR 5.0.2 | Energy per tariff (`1.8.1`, `1.8.2`, `2.8.1`, `2.8.2`), tariff indicator, power failure counters and log, voltage sags and swells, currents, a gas meter (`0-1:24.2.1`). Every second |

The SE profile matches this interface's default P1 parser configuration, so
all events and the power page work without changes.

## Wiring

A meter's P1 data output is an open collector with inverted logic: the meter
pulls the line low when idle, and the reader provides the pull-up (R1 on this
board). The simulator uses an NPN transistor (Q1) for this. A UART's output is
high when idle, so the transistor is on and the line low, as on a real meter.
The transistor also keeps the reader's 5 V pull-up away from the 3.3 V logic.

The supply for the reader comes through a 250 mA PTC fuse (F1), so the reader
gets about the same limit as from a real P1 port.

### With a USB to TTL serial adapter

[![P1 meter simulator with a USB to TTL serial adapter](images/simulator-usb-ttl.svg)](images/simulator-usb-ttl.svg ':ignore :target=_blank')

The part in the dashed box is only needed to simulate the data request: the
reader's REQ line switches Q2, which pulls the adapter's CTS low. Run the
program with `-c` to send only while CTS is active. This board ties REQ to its
5 V input, so it always requests data.

### With an ESP32-C3

[![P1 meter simulator with an ESP32-C3](images/simulator-esp32c3.svg)](images/simulator-esp32c3.svg ':ignore :target=_blank')

For the data request, R3 and R4 divide the reader's 5 V REQ down to 3.3 V for
GPIO6. Set **Data request input GPIO** to 6 in menuconfig.

### Parts

| Part | Value | Notes |
| ---- | ----- | ----- |
| Q1 (Q2) | BC847, BC547 or 2N3904 | Any small NPN transistor |
| R1 | 1 kΩ | Base resistor |
| R2 | 10 kΩ | Keeps Q1 off while the adapter or ESP32 starts |
| F1 | PTC fuse, 250 mA hold | Or a TPS2553 current limited switch set to about 250 mA |
| RJ12 socket | 6P6C | Pin 1 +5 V, 2 REQ, 3 GND, 4 not connected, 5 Data, 6 GND |
| R3, R4, R5 | see the schematics | Only for the data request |

### Ready-made boards

Instead of building the circuit on a breadboard, you can order a small board
for it. There is one for each way of running the simulator, both with
through-hole parts only, so they are easy to solder by hand. The KiCad
projects, schematics, parts lists and Gerbers are in
[simulator/hardware](https://github.com/grodansparadis/vscp-smart-han-port-interface/tree/main/simulator/hardware).

| Board | Plug in | Schematic | Gerbers |
| ----- | ------- | --------- | ------- |
| USB to TTL, 58 × 40 mm | A USB-TTL adapter with the FTDI 6-pin header (GND, CTS, VCC, TXD, RXD, DTR), set to 5 V | [PDF](https://github.com/grodansparadis/vscp-smart-han-port-interface/blob/main/simulator/hardware/p1sim-usb-ttl/p1sim-usb-ttl.pdf) | [zip](https://github.com/grodansparadis/vscp-smart-han-port-interface/blob/main/simulator/hardware/p1sim-usb-ttl/gerbers/p1sim-usb-ttl.zip) |
| ESP32-C3, 64 × 43 mm | An ESP32-C3 SuperMini in two 1x8 sockets, or any ESP32-C3 board wired to the EXT header | [PDF](https://github.com/grodansparadis/vscp-smart-han-port-interface/blob/main/simulator/hardware/p1sim-esp32c3/p1sim-esp32c3.pdf) | [zip](https://github.com/grodansparadis/vscp-smart-han-port-interface/blob/main/simulator/hardware/p1sim-esp32c3/gerbers/p1sim-esp32c3.zip) |

[![The USB to TTL simulator board](images/simulator-pcb-usb-ttl.png)](images/simulator-pcb-usb-ttl.png ':ignore :target=_blank')

[![The ESP32-C3 simulator board](images/simulator-pcb-esp32c3.png)](images/simulator-pcb-esp32c3.png ':ignore :target=_blank')

Both boards have the circuits from the schematics above, and also:

- **JP1**, a jumper in the 5 V line to the reader. Take it off and connect an
  ammeter (or a 1 Ω shunt for an oscilloscope) in its place to measure the
  reader's current.
- **J3**, test pins for DATA, REQ and GND, for an oscilloscope or a logic
  analyser.
- Q1 (and Q2) are **BC547** in TO-92: pins C-B-E. A 2N3904 has the pins the
  other way round (E-B-C): fit it turned around, with the flat side opposite
  to the silkscreen outline.

On the ESP32-C3 board, check that the pin printed 5V on your SuperMini lands
on the 5V mark of the board: clones differ. See the
[assembly notes](https://github.com/grodansparadis/vscp-smart-han-port-interface/blob/main/simulator/hardware/README.md#assembly-and-first-test).

?> The boards pass KiCad's design rule check and match their schematics, but
they have not been made and tested yet.

### Connecting to this board

Plug the board's meter cable into the simulator's RJ12 socket, or connect
straight to the board's 6-pin header J1 (same pin numbers, see
[Hardware](hardware.md#han-p1-connector)). Keep the default P1 parser
settings: GPIO20, 115200 8N1, **Invert the meter input** off.

!> Never connect an ESP32 GPIO or a 3.3 V adapter's TXD directly to the P1
data line of a reader: the reader pulls the line up to 5 V.

## Using the ESP32-C3 simulator

Build and flash from an ESP-IDF terminal:

```sh
cd simulator
idf.py set-target esp32c3     # once
idf.py menuconfig             # optional: P1 meter simulator
idf.py build
idf.py -p /dev/ttyACM0 flash monitor
```

The settings are under **P1 meter simulator** in menuconfig:

| Setting | Default | |
| ------- | ------- | - |
| Meter profile | SE | SE or NL |
| Meter identification | depends on the profile | Header text after `/` |
| Seconds between telegrams | 10 (SE), 1 (NL) | 1–60 |
| Baud rate, 7E1 | 115200, 8N1 | 9600 7E1 for old DSMR 2.2 meters |
| Data output GPIO | 7 | UART1 TX |
| Invert the data output | off | Only without the transistor, for a logic analyser |
| Data request input GPIO | -1 (always send) | 6 with the divider in the schematic |
| LED GPIO | -1 (none) | Lights while a telegram is sent |
| Solar panels | on, 6000 W | |
| Energy import total at start | 11350 kWh | |
| Meter time at start | build time | `YYYY-MM-DD hh:mm:ss` |
| Random seed | 0 (new values every start) | Set a number to repeat a run |
| Telegrams with a wrong CRC | 0 % | To test that the reader drops them |
| Print every telegram on the console | off | |

The console logs one line per telegram:

```
I (10234) p1sim: #1 712 bytes  export 0.718 kW  L1 1.9 A 228.0 V  import 11453.848 kWh  export 1380.836 kWh
```

## Using the PC program

Build it once, then give it the adapter's serial port:

```sh
cd simulator/pc
make
./p1sim-pc /dev/ttyUSB0
```

Examples:

| Command | |
| ------- | - |
| `./p1sim-pc /dev/ttyUSB0` | Swedish meter, a telegram every 10 s |
| `./p1sim-pc -p nl /dev/ttyUSB0` | Dutch DSMR 5.0.2 meter, every second |
| `./p1sim-pc -s 60 /dev/ttyUSB0` | 60 times faster: a whole day, with the sun going up and down, in 24 minutes |
| `./p1sim-pc -e 5 /dev/ttyUSB0` | 5 % of the telegrams with a wrong CRC |
| `./p1sim-pc -c /dev/ttyUSB0` | Send only while the reader requests data (CTS) |
| `./p1sim-pc -S 0 -k 25000 /dev/ttyUSB0` | No solar panels, start at 25000 kWh |
| `./p1sim-pc --stdout -n 3` | Only print three telegrams, no adapter needed |
| `./p1sim-pc -h` | All options |

All options:

| Option | Default | |
| ------ | ------- | - |
| `-p se\|nl` | `se` | Meter profile |
| `-i S` | 10 (se), 1 (nl) | Seconds between telegrams |
| `-b N` | 115200 | Baud rate |
| `-7` | off | 7 data bits, even parity (DSMR 2.2) |
| `-s N` | 1 | Simulated seconds per real second |
| `-n N` | run until Ctrl+C | Stop after N telegrams |
| `-H TEXT` | depends on the profile | Meter identification after `/` |
| `-k N` | 11350 | Energy import total at start, kWh |
| `-S W` | 6000 | Solar peak power in W, 0 = no solar |
| `-t T` | now | Meter time at start, `"YYYY-MM-DD hh:mm:ss"` |
| `-r N` | new values every run | Random seed |
| `-e PCT` | 0 | Share of telegrams with a wrong CRC |
| `-c` | off | Send only while CTS is active |
| `-o` | off | Print on stdout instead of a serial port |
| `-v` | off | Also print every telegram that is sent |
| `-q` | off | No status line per telegram |

The program prints a status line per telegram on stderr:

```
#12 2026-12-13 14:02:10 712 bytes  export 1.764 kW  L1 3.1 A 231.2 V  import 11349.664 kWh  export 1363.527 kWh
```

On Linux, the user must be allowed to use the serial port (usually the
`dialout` group). On Windows, use WSL and pass the adapter through with
`usbipd`.

## The power dilemma, in plain words

The most important thing to test with the simulator is often not the data but
the **power**. This is why.

**The meter gives very little power.** The P1 port is meant for a small
reader. It supplies 5 V and at most 250 mA, which is about 1.25 W. Some meters
switch the port off when the reader takes more, and switch it on again only
after a while. Others let the voltage drop. Either way the reader restarts.

**A WiFi chip wants more, but only in short bursts.** Most of the time the
ESP32-C3 in the reader needs only 20–100 mA. But every time it transmits on
WiFi it needs up to about 335 mA, for a few milliseconds. On average that is
well inside the limit; at the peaks it is not.

**The capacitor is the answer, and also the problem.** Think of the meter as
a thin hose and the reader as someone who sometimes needs a big gulp of water.
A bucket (the reservoir capacitor, 1000 µF on the board) fills slowly from
the hose and gives the big gulps. That solves the peaks. But an empty bucket
at power-up wants to fill *at once*: a large capacitor charging from 0 V draws
a big surge, and that surge can trip the meter's limit before the reader has
even started. So a bigger capacitor helps during operation and hurts at
start.

**How this board solves it** (revision D, see
[Current limit and slow start](hardware.md#current-limit-and-slow-start-rev-d)):

| Problem | Solution |
| ------- | -------- |
| Start-up surge into the capacitor | A current limiter (U4, about 180 mA) fills the bucket slowly, below what the meter allows |
| Radio starting before the bucket is full | The ESP32 comes out of reset later, and the firmware waits 500 ms before it starts WiFi and BLE (**Radio start delay after power-up**) |
| Peaks while transmitting | The capacitor gives the peaks, and the WiFi transmit power is limited to 11 dBm (**Max transmit power**) |
| Many transmissions in a row | The events are spread over the event interval instead of sent all at once ([Spreading the events](p1-parser.md#spreading-the-events)), and WiFi reconnects wait longer and longer when the access point is gone |

**The trade-off for you.** Lower transmit power uses less current but reaches
less far. If the reader is close to the access point, keep it low. If it has
weak WiFi, raising the transmit power may help the connection but may make
the board restart on some meters. The settings are under
**Configuration → WiFi → Power**.

**Why test it with the simulator.** A USB charger or a lab supply gives far
more than 250 mA, so a reader that works on the bench can still fail on a
real meter. Feed the reader through the simulator's current limit to see what
a meter would do:

- The 250 mA PTC fuse in the schematics protects the circuit, but it is slow
  and trips only well above 250 mA. It does **not** behave like a meter.
- To act like a strict meter, use a lab supply with its current limit set to
  250 mA (or 200 mA for a margin), or a TPS2553 set to that value, in the
  pin 1 line instead.
- Then power-cycle the reader many times, move it far from the access point,
  and switch the access point off and on. The reader should never restart. If
  it does, lower the transmit power or raise the radio start delay.
- With an oscilloscope and a 1 Ω shunt in the pin 1 line (1 mV = 1 mA), you
  can see the start-up surge and every WiFi burst.

## Things to test with it

| Test | How |
| ---- | --- |
| Power page and events | Run the SE profile. The power page shows import, export, voltages and currents; the events follow the [event interval](p1-parser.md#event-interval) |
| Event spreading | With `event-interval` 10, the events of each interval arrive spread over the interval, at least [`event-gap`](p1-parser.md#event-gap) apart |
| Solar export and alarms | `-s 60` runs a day in 24 minutes, so export and import change over the day. Good for testing [alarms](p1-parser.md#alarms) and [power sensing](power-sensing.md) |
| CRC errors | `-e 10`: the P1 parser page counts the CRC errors, and no events are sent for those telegrams |
| Dutch meters | `-p nl`: the power page sums the tariffs into the import and export totals |
| Old meters | `-b 9600 -7` together with the same serial settings on the P1 parser page |
| Power use | Feed the reader through a 250 mA current limit and power-cycle it, with weak WiFi and during an access point outage. See [The power dilemma](#the-power-dilemma-in-plain-words) |

## Testing the simulator itself

The telegram generator has no ESP-IDF dependencies. A test runs three
simulated days of each profile and feeds every telegram, byte by byte, to
this interface's P1 parser (`firmware/main/p1parser.c`). Every telegram must
be accepted with a valid CRC, a telegram with a wrong CRC must be rejected,
and the totals must never go backwards.

```sh
cd simulator/pc
make test                # prints one telegram of each profile and the result
./test_p1sim day         # also the power over a summer day, every 30 minutes
```
