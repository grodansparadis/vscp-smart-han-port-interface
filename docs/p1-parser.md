# HAN P1 parser

The parser reads telegrams from the meter, checks them and turns the
readings into [VSCP events](vscp-events.md) and data for the
[power meter page](power-meter.md).

Open **Configuration → HAN P1 Parser** (`/cfgp1`) to see its status and edit
its configuration.

## Telegrams

A telegram is sent by the meter every 1 to 10 seconds. It looks like this
(Sagemcom T211, shortened):

```
/ELL5\253833635_A

0-0:1.0.0(260812210903W)
1-0:1.8.0(00113495.929*kWh)
1-0:2.8.0(00000000.001*kWh)
1-0:1.7.0(0001.780*kW)
1-0:32.7.0(232.4*V)
1-0:31.7.0(002.7*A)
!7B87
```

- The first line, starting with `/`, identifies the meter.
- Each data line is an OBIS code followed by the value and unit in
  parentheses. If a line has several groups, the last one is used.
- `!` ends the telegram and is followed by a CRC16 (CRC16/ARC, polynomial
  0xA001) over every character from `/` up to and including `!`.

Telegrams with a wrong CRC are dropped and counted as **CRC errors**.

## Status

| Field | Meaning |
| ----- | ------- |
| Telegrams | Telegrams received with a correct CRC since start |
| Last telegram | Time since the last good telegram |
| CRC errors | Telegrams dropped because the CRC did not match, and telegrams longer than 2048 bytes |
| Events sent | Measurement and alarm events sent |
| Meter | The meter identification (header line, or `0-0:96.1.0` if the meter sends it) |
| Input | RX pin, speed, format and whether the input is inverted |
| Last problem | The latest CRC error or UART problem |
| Last telegram | The full text of the latest good telegram |

If no telegram arrives for 60 seconds, the readings on the power page are
marked as not available.

## Meter input

The **Meter input** section sets how the meter's data line is read: RX GPIO,
speed, data bits, parity, stop bits and **Invert the meter input**. **Save
input settings** stores only these values (the `serial` section of the
configuration) and sets the UART up again at once. Unsaved changes in the
JSON editor are not saved along with them.

### Inverting the input

The P1 data line uses **inverted** logic: idle is low and a start bit is
high, the opposite of a normal UART. Something has to invert it once:

| Board | Invert the meter input |
| ----- | ---------------------- |
| HAN board (transistor Q1 inverts the signal) | **Off** |
| Data line straight to the ESP32, for example a development board wired to the meter | **On**: the ESP32's UART inverts the signal |

The inversion is done in the ESP32's UART hardware, so it costs no CPU time.

When the input is set up, the node starts counting received bytes and
telegrams from zero. If data arrives (more than 2 KB) but no telegram is
recognised, the page shows a hint to toggle the inversion. If the data
contains binary HDLC frames (the DLMS/COSEM format some meters send instead of
ASCII), the page says so instead: changing inversion or speed won't help then. Wrong polarity
usually shows up as bytes without telegrams, or as CRC errors. If toggling
doesn't help, check the speed and format: DSMR 4 and 5 use 115200 8N1, DSMR 2.2
and 3 use 9600 7E1.

## Sharing the port with a second device

A meter has one P1 port. With the **repeater**, the node passes every byte it
receives from the meter on, unchanged and at the same speed, on an output
GPIO. A second P1 device (for example a Tibber Pulse or another reader) can
then read the meter through the node, without a P1 splitter.

Turn it on in **Meter input** with **Repeat the meter data to a second
device**, choose the output GPIO (GPIO10 on the proposed rev D stage) and save. In the
configuration it is `"repeat-gpio"` and `"repeat-invert"` in
[serial](#serial).

- **Hardware is needed.** The second device expects the meter's signal: an
  inverted 5 V open collector line. A transistor stage on the output does
  that, the same way Q1 does on the input. With such a stage, leave **Invert
  the repeater output** off. Board revision C has no output stage: see
  [Hardware](hardware.md#repeater-output).
- **Speed and format** are the same as the meter input.
- The data is passed on before it is parsed, so the second device also gets
  telegrams this node can't read (binary frames, CRC errors).
- The output never holds up reading the meter. If it can't keep up, bytes are
  dropped and counted. The input status line shows the bytes repeated and
  dropped.
- Avoid GPIO21 on the ESP32-C3: it is the UART0 console output, and the boot
  ROM prints its boot log there after every reset, which the second device
  would receive as meter data.
- The P1 port supplies at most 250 mA. If the second device also takes its
  power from the meter, the two together may exceed that: power it separately
  if you can.

## Event GUID

The **Event GUID** section shows the node GUID and the GUID each item's
events are sent from: the node GUID with the **least significant byte**
replaced by the item's `guid-lsb`. With node GUID
`FF:FF:FF:FF:FF:FF:FF:FE:A1:B2:C3:D4:E5:F6:00:00`, an item with
`"guid-lsb": 4` sends from `…:E5:F6:00:04`. Alarms use the `guid-lsb` of the
item they watch.

This is why the node GUID must end in `00:00`. Set it under
**Configuration → Module** (see [Node GUID](device-functionality.md#node-guid)).
The page warns if the stored GUID doesn't follow the rule. The table is
updated as you edit the configuration.

## Configuration

The configuration is JSON and uses the same format as the
[vscpl2drv-energy-p1](https://github.com/grodansparadis/vscpl2drv-energy-p1)
driver, so `items` and `alarms` can be copied between the two. Keys the node
does not use (`logging`, `write`, `debug`, `key-file` and the serial `port`,
`hwflowctrl`, `swflowctrl`, `dtr-on-start`) are accepted and ignored.

| Button | What it does |
| ------ | ------------ |
| Save | Checks the configuration, stores it in the node and uses it at once |
| Reload saved | Loads the configuration in use into the editor |
| Load defaults | Loads the built in defaults into the editor (press Save to use them) |
| Use defaults | Removes the saved configuration; the built in defaults are used |

A configuration with errors is not saved. The message says what is wrong,
for example `items[3]: "vscp-type" is missing`.

```json
{
  "serial": {"baudrate": 115200, "bits": 8, "parity": "N", "stopbits": 1, "rx-gpio": 20, "rx-invert": false},
  "event-interval": 10,
  "event-gap": 50,
  "items": [
    {"token": "1-0:1.8.0", "description": "Active energy import (from grid)", "vscp-class": 1040, "vscp-type": 13, "sensorindex": 0, "guid-lsb": 0, "zone": 0, "subzone": 0, "factor": 1, "units": {"kWh": 1}, "store": "energy_out"}
  ],
  "alarms": []
}
```

### serial

| Key | Default | Description |
| --- | ------- | ----------- |
| `baudrate` | 115200 | HAN/P1 is always 115200 |
| `bits` | 8 | Data bits, 5-8 |
| `parity` | `"N"` | `"N"`, `"E"` or `"O"` |
| `stopbits` | 1 | 1 or 2 |
| `rx-gpio` | 20 | GPIO the meter data is connected to |
| `rx-invert` | false | Invert the data in the ESP32. Use `true` if the board has no inverting transistor (see [Hardware](hardware.md#data-signal)) |
| `repeat-gpio` | -1 | [Repeater](#sharing-the-port-with-a-second-device) output GPIO, `-1` = off. Must differ from `rx-gpio` |
| `repeat-invert` | false | Invert the repeater output in the ESP32. Use `true` if there is no inverting transistor on the output |

Changes to `serial` take effect at once.

### event-interval

Seconds between measurement events, 0-3600. With `0` events are sent for
every telegram, as the driver does. A meter that sends every second with 26
items would then produce 26 events a second, so the default is `10`.
[Alarms](#alarms) are checked on every telegram regardless.

#### Spreading the events

WiFi transmission draws the most current, and the P1 port gives at most
250 mA. So the measurement events of one interval are not sent all at once:
they are sent evenly spread over 90 % of the interval, at least
[`event-gap`](#event-gap) apart.
With 26 items and `event-interval` 10, one event goes out about every 0.35 s.
With `0` the events are spread over the time between two telegrams. If the
meter sends less often than `event-interval`, the telegram interval is used.

When the events can't all be sent in time (many items and a short interval),
a newer reading replaces an older one of the same item that is still
waiting, so the queue stays short and no stale values are sent.

Each event keeps the time stamp of its reading, so the spreading does not
change the measured time. Alarms are sent at once.

### event-gap

Shortest time in milliseconds between two measurement events, 0-5000. The
default is `50`. The events of an interval are spread evenly over it (see
[Spreading the events](#spreading-the-events)), but never closer than this.
`0` means no minimum.

#### Averaging

With an interval longer than the meter's telegram interval, several readings
arrive between two events. For instantaneous values (power, current and
voltage, OBIS codes `x.7.x`) the event carries the **average** of all
readings since the previous event, so short peaks and dips are part of the
value instead of being lost. Cumulative values (energy totals, `x.8.x`) are
sent as the **latest** reading, since an average of a running total makes no
sense. Set `average` on an item to change this.

Example: the meter sends every second and `event-interval` is 10. The
power event then carries the mean of the last 10 readings, while the energy
event carries the meter reading at that moment. With `event-interval` 0 every
reading is sent as it is.

The average is taken after `factor`. It starts again when the configuration is
saved. If an averaged item's `token` is a short prefix that matches several lines in
one telegram, those lines are averaged together: use a full OBIS code such as
`1-0:21.7.0`, or set `"average": false`. [Alarms](#alarms) and the power
page always use each telegram's own values.

### items

One entry per reading to send as a VSCP event.

| Key | Required | Description |
| --- | :------: | ----------- |
| `token` | yes | OBIS code, matched against the start of the line, e.g. `"1-0:1.8.0"` |
| `description` | | Free text |
| `vscp-class` | yes | `10`, `60`, `65`, `1040` or `1060`. See [VSCP events](vscp-events.md) |
| `vscp-type` | yes | VSCP measurement type, e.g. 13 energy, 14 power, 5 current, 16 voltage, 64 reactive power, 65 reactive energy |
| `sensorindex` | | 0-255 (0-7 for class 10) |
| `guid-lsb` | | Least significant byte of the event GUID, 0-255. The event is sent from the node GUID with its last byte replaced by this value |
| `zone`, `subzone` | | 0-255 |
| `factor` | | The meter value is multiplied by this. Use 1000 to send kW as W |
| `units` | | Map from the meter's unit to a VSCP unit code, e.g. `{"kW": 0}`. Case is ignored |
| `store` | | Name used by alarms |
| `average` | `true` for `x.7.x`, else `false` | Send the average of the readings since the last event instead of the latest one. See [Averaging](#averaging) |

If the meter's unit is not in `units`, unit code 0 is used and a warning is
logged once.

### alarms

| Key | Description |
| --- | ----------- |
| `type` | `"on"` sends CLASS1.ALARM, Alarm (type 2); `"off"` sends Alarm reset (type 13) |
| `variable` | The `store` name of an item |
| `op` | `">"`, `">="`, `"<"` or `"<="` (also `"gt"`, `"ge"`, `"lt"`, `"le"`) |
| `value` | Limit, compared with the value after `factor` |
| `one-shot` | `true`: send only the first time |
| `alarm-byte`, `zone`, `subzone` | Event data, 0-255 each |

An `on` alarm and an `off` alarm with the same `variable` and `alarm-byte`
and opposite `op` form a **pair**. A pair sends one Alarm, then one Alarm
reset, then the next Alarm:

- The Alarm is sent when the `on` condition becomes true, and not again
  until the Alarm reset has been sent.
- The Alarm reset is sent when the `off` condition becomes true after an
  Alarm. Nothing is sent at startup.
- The `off` limit must be on the normal side of the `on` limit (for `">"` and
  `">="`, not above it; for `"<"` and `"<="`, not below it). `">="` and `"<="`
  with the same value overlap at that value. A configuration with overlapping
  limits is not saved, and the error names the two alarms.

To catch a reading of **zero**, use `"<="` with `0`: `"<"` with `0` is never
true for a reading that can't be negative. For example a phase voltage that
drops to zero when a main fuse blows (the current is also zero when nothing
is on, so the voltage is the better sign):

```json
{"type": "on",  "variable": "voltage_l1", "op": "<=", "value": 0,   "alarm-byte": 5, "zone": 0, "subzone": 0},
{"type": "off", "variable": "voltage_l1", "op": ">",  "value": 200, "alarm-byte": 5, "zone": 0, "subzone": 0}
```

An open phase can show a few volts, so a limit such as `"<", 100` is often
safer than exactly zero. For an alarm that waits before it is sent, or that
watches the lowest of the three phases, use [power sensing](power-sensing.md#alarm-on-a-low-or-zero-value).

Set the `off` limit a bit away from the `on` limit, so a reading that moves
around the limit doesn't send events. An alarm without a partner is sent
each time its condition becomes true. `one-shot` sends the alarm only once
until the next restart or saved configuration. For a delay before the
alarm, use [power sensing](power-sensing.md). See the
[alarm examples](examples.md#alarms-on-meter-readings).

```json
"alarms": [
  {"type": "on",  "variable": "current_l1", "op": ">", "value": 20, "alarm-byte": 1, "zone": 0, "subzone": 0},
  {"type": "off", "variable": "current_l1", "op": "<", "value": 18, "alarm-byte": 1, "zone": 0, "subzone": 0}
]
```

## Default configuration

The built in defaults send all 26 readings of a Swedish meter as class 1040
(measurement as string) events. Sensor index and GUID LSB follow the order in
the table.

| Index | Token | Type | Factor | Unit sent | Store |
| :---: | ----- | ---- | :----: | --------- | ----- |
| 0 | 1-0:1.8.0 | 13 energy | 1 | 1 kWh | energy_out |
| 1 | 1-0:2.8.0 | 13 energy | 1 | 1 kWh | energy_in |
| 2 | 1-0:3.8.0 | 65 reactive energy | 1 | 0 kvarh | reactive_energy_out |
| 3 | 1-0:4.8.0 | 65 reactive energy | 1 | 0 kvarh | reactive_energy_in |
| 4 | 1-0:1.7.0 | 14 power | 1000 | 0 W | active_effect_out |
| 5 | 1-0:2.7.0 | 14 power | 1000 | 0 W | active_effect_in |
| 6 | 1-0:3.7.0 | 64 reactive power | 1 | 1 kvar | reactive_effect_out |
| 7 | 1-0:4.7.0 | 64 reactive power | 1 | 1 kvar | reactive_effect_in |
| 8-10 | 1-0:21/41/61.7.0 | 14 power | 1000 | 0 W | active_effect_out_l1..l3 |
| 11-13 | 1-0:22/42/62.7.0 | 14 power | 1000 | 0 W | active_effect_in_l1..l3 |
| 14-16 | 1-0:23/43/63.7.0 | 64 reactive power | 1 | 1 kvar | reactive_effect_out_l1..l3 |
| 17-19 | 1-0:24/44/64.7.0 | 64 reactive power | 1 | 1 kvar | reactive_effect_in_l1..l3 |
| 20-22 | 1-0:32/52/72.7.0 | 16 voltage | 1 | 0 V | voltage_l1..l3 |
| 23-25 | 1-0:31/51/71.7.0 | 5 current | 1 | 0 A | current_l1..l3 |

Store names are the driver's, so alarms written for the driver work.

## Differences from the driver

The configuration format is the same, but the node's defaults and behaviour
differ where the driver's are wrong:

- **Units.** The driver's sample configuration tags kW values multiplied by
  1000 as unit 1 (horsepower), uses `"W"` where the meter writes `"kW"`, and
  tags kvar values as var. The node's defaults send W (unit 0) and kvar
  (unit 1). Unit names are matched without regard to case, so `"kVArh"`
  matches the meter's `"kvarh"`.
- **Types.** Export power (`2.7.0`, `22.7.0`, …) is sent as type 14 (power),
  not 13 (energy).
- **Alarms.** `">"` means *reading greater than value*. Alarms are sent when
  the condition starts, not on every telegram, and `off` alarms send Alarm
  reset. An `on` and `off` alarm with the same variable and alarm byte form
  a pair: one Alarm reset per Alarm.
- **factor** can be any number (the driver ignores non-whole numbers).
- **Class 10** events are sent (the driver builds but does not send them).
- **alarm-byte**, **zone** and **subzone** must be 0-255. The driver's sample
  file uses 1234 as a placeholder and is rejected until these are changed.

## Troubleshooting

| Symptom | Check |
| ------- | ----- |
| Telegrams stay at 0, the page says no data | Is the HAN port activated by the grid company? Is the cable plugged in? Is the RX GPIO right? |
| Telegrams stay at 0, the page says the meter sends binary HDLC frames | The meter sends DLMS/COSEM (for example some Aidon meters in Sweden), which the node does not read. Ask the grid company to switch the port to ASCII P1 |
| Telegrams stay at 0, the page says data is arriving | The signal is probably inverted. Toggle **Invert the meter input** and save. Then check speed and format |
| Many CRC errors, no telegrams | The signal is probably inverted. Toggle **Invert the meter input** and save |
| Occasional CRC errors | Cable length or noise. A few per day are harmless; bad telegrams are dropped |
| Readings on the page but no events | Is a transport (MQTT, VSCP link, …) enabled? Is `event-interval` very large? |
| "unit … not in units" in the log | Add the meter's unit to the item's `units` |

[filename](./bottom-copyright.md ':include')
