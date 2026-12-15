# Power sensing

The **Power Sensing** page (`/cfgpsense`, under Configuration) watches the phase
currents or voltages that the meter reports and acts when a value stays over or
under a limit. Use it for load monitoring, for example to pause an EV charger or
a heat pump before the main fuse trips, or to raise an alarm when a value drops
to zero, for example when a fuse has blown (see
[Alarm on a low or zero value](#alarm-on-a-low-or-zero-value)).

## How a rule works

Each rule watches the current or the voltage (**Measure**) of one phase (L1, L2
or L3), or the highest or lowest of the three. A rule is always in one of two
states, **normal** or **over**:

![](./images/current_sense_states.jpeg)


- When the current has stayed **above** the over limit for the over time, the
  rule changes to **over** and runs its *over* actions.
- When the current then stays **at or below** the under limit for the under
  time, the rule changes back to **normal** and runs its *under* actions.

If the current crosses back before the time runs out, the timer starts again
from zero. You can set the under limit lower than the over limit, which gives
hysteresis. It can't be higher than the over limit.

This is a rule with **Alarm when** set to *over the limit*, the default. The
next section turns it round.

## Alarm on a low or zero value

Set **Alarm when** to *at or under the limit* and the rule works the other way
round. Its alarm state is then called **under**:

- When the value has stayed **at or below** the under limit for the under
  time, the rule changes to **under** and runs its *under* actions. This is
  the alarm.
- When the value then stays **above** the over limit for the over time, the
  rule changes back to **normal** and runs its *over* actions.

"At or below" includes the limit itself, so an under limit of `0` raises the
alarm on a reading of exactly zero. Set the over limit a bit higher for
hysteresis. The page labels the two boxes *raises the alarm* and *back to
normal*, and the default event types follow: *Alarm occurred* (2) on the
under transition, *Alarm reset* (13) on the over transition.

**A blown fuse.** If a main fuse blows, the meter sees no voltage and no
current on that phase. Watch the **voltage**, not the current: the current is
also zero whenever nothing is switched on on that phase, which is normal at
night. An open phase can show a few volts picked up from the other phases, so a
limit well below normal works better than exactly zero:

- Measure *Voltage*, Phase *Lowest of L1-L3*, Alarm when *at or under the limit*
- Under: 100 V for 10 s, event Alarm occurred (2)
- Over: 200 V for 10 s, event Alarm reset (13)

*Lowest of L1-L3* catches any one phase with one rule. Use one rule per phase
(with different alarm bytes) if the receiver must know which phase it is. A
group fuse after the meter does not change the voltage the meter measures, so
this rule only catches the fuses before the meter.

A current rule with an under limit of `0` still makes sense for a load that
should always draw current, for example a pump on its own phase.

Every rule starts in the normal state after a restart, so the device never sends
an *under* action at startup.

Readings come in with each meter telegram. That is every 10 s on most Swedish
meters and every second on DSMR 5 meters, so the times are only as exact as
that. If there is no valid reading (no telegram for 60 s), the timers stop and
the rule keeps its state.

When you save new settings, the timers start again from zero. A rule keeps its
state and counters if it still watches the same phase in the same position in
the list.

## Actions

Each transition (over and under) has two actions. You can turn each one on or
off separately.

**VSCP event.** Sends an event with any class and type and up to 8 data bytes,
from the node's GUID, to all enabled transports (link server and client, MQTT,
multicast, UDP, websockets). Enter the data as bytes separated by commas,
decimal or `0x` hex. The defaults are:

| Transition | Class | Type | Data |
| ---------- | ----- | ---- | ---- |
| Over | 1 `CLASS1.ALARM` | 2 Alarm occurred | alarm byte, zone, subzone |
| Under | 1 `CLASS1.ALARM` | 13 Alarm reset | alarm byte, zone, subzone |

**Repeat while in alarm.** If you tick *Repeat the event while in alarm*, the
node sends the alarm event again every set number of seconds (default 1, which
is every second) for as long as the alarm lasts. This is useful for receivers
that expect a steady alarm signal. The repeats stop when the rule goes back to
normal. They also go on while there is no valid reading, because the alarm is
still active. The status box shows how many times the event has been repeated.
The option is shown on the box that raises the alarm: *Over* for a normal rule,
*Under* for a rule with Alarm when *at or under the limit*. The other event is
always sent once.

**Modbus TCP register write.** Writes one holding register or coil on the
Modbus TCP server. You set the server once, in the **Modbus TCP server**
section at the top of the page, and every rule uses it:

- **IP address**, **port** (default 502) and **unit id** (default 1).
- **Write function**: *Single* uses function 6 for a holding register and 5 for
  a coil. *Multiple* uses 16 and 15, each with a quantity of 1. Choose
  *Multiple* for devices that don't support the single-write functions.

Each transition sets its own register type, register and value:

- **Register type**: *Holding register* (value -32768 to 65535, negative
  values sent as two's complement) or *Coil* (value 0 or 1).
- The register is the 0-based protocol address, so holding register 40001 and
  coil 00001 are both `0`.
- Each write tries once and gives up after 3 s. The result of the last write
  appears in the rule's status box, and failures are also logged.

The **Test write** button sends the register and value from the form right
away, without saving. Use it to check the connection and addressing.

## Status

The status boxes at the top refresh every 2 s. Each box shows:

- the rule's current or voltage
- its state (normal, over or under)
- the time left until a pending transition
- how many times it has gone over and under
- the result of the last Modbus write

## Configuration

The page saves the settings as JSON in NVS (namespace `psense`). You can have up
to 8 rules. By default there are three disabled rules, one for each phase, with
a 25 A limit. No Modbus server is set.

```json
{
  "modbus": { "host": "192.168.1.20", "port": 502, "unit": 1, "multiple": false },
  "rules": [
    {
      "enable": true,
      "name": "Charger L1",
      "phase": "L1",
      "measure": "current",
      "alarm": "over",
      "over":  { "limit": 25, "time": 10,
                 "event": { "enable": true, "class": 1, "type": 2,  "data": [1, 0, 0], "repeat": 1 },
                 "write": { "enable": true, "type": "holding", "register": 100, "value": 1 } },
      "under": { "limit": 23, "time": 30,
                 "event": { "enable": true, "class": 1, "type": 13, "data": [1, 0, 0] },
                 "write": { "enable": true, "type": "coil", "register": 4, "value": 0 } }
    }
  ]
}
```

A rule for a blown main fuse (see
[Alarm on a low or zero value](#alarm-on-a-low-or-zero-value)):

```json
{
  "enable": true, "name": "Phase lost", "phase": "min", "measure": "voltage", "alarm": "under",
  "under": { "limit": 100, "time": 10,
             "event": { "enable": true, "class": 1, "type": 2,  "data": [5, 0, 0], "repeat": 60 } },
  "over":  { "limit": 200, "time": 10,
             "event": { "enable": true, "class": 1, "type": 13, "data": [5, 0, 0] } }
}
```

| Key | Meaning |
| --- | ------- |
| `modbus.host` | IPv4 address of the Modbus TCP server, common for all rules. Required if any write is enabled |
| `modbus.port` | TCP port, default 502 |
| `modbus.unit` | Unit identifier, 0–255, default 1 |
| `modbus.multiple` | `false`: functions 5/6 (default). `true`: functions 15/16 |
| `rules[].enable` | Rule is active |
| `rules[].name` | Shown on the page and in the log |
| `rules[].phase` | `L1`, `L2`, `L3`, `max` (the highest of the three) or `min` (the lowest) |
| `rules[].measure` | `current` (A, default) or `voltage` (V) |
| `rules[].alarm` | `over` (default): over the over limit raises the alarm. `under`: at or under the under limit raises it |
| `over.limit`, `over.time` | Over limit in A or V (passed when the value is above it), and the time in seconds (0–86400) it must be passed |
| `under.limit`, `under.time` | Under limit in A or V (passed when the value is at or below it, not above `over.limit`), and the time in seconds |
| `*.event` | `enable`, `class`, `type`, `data` (array of up to 8 bytes) |
| `*.event.repeat` | On the edge that raises the alarm (`over`, or `under` with `"alarm": "under"`): resend the event every this many seconds (1–3600) while in alarm. 0 or missing = send once. Ignored on the other edge |
| `*.write` | `enable`, `type` (`holding` or `coil`), `register` (0–65535), `value` (-32768–65535 for a holding register, 0 or 1 for a coil) |

The Backup/Restore page doesn't include this configuration, just as it doesn't
include the HAN P1 parser configuration. To save the rules, use
`/psenseconfig.json` (see [HTTP API](http-api.md#power-sensing)).

[filename](./bottom-copyright.md ':include')
