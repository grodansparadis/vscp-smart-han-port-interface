# Power sensing

The **Power Sensing** page (`/cfgpsense`, under Configuration) watches the phase
currents that the meter reports and acts when a current stays over or under a
limit. Use it for load monitoring, for example to pause an EV charger or a heat
pump before the main fuse trips.

## How a rule works

Each rule watches one phase (L1, L2 or L3) or the highest current of the three.
A rule is always in one of two states, **normal** or **over**:

```
            current > over limit for over time
  normal  ─────────────────────────────────────▶  over
          ◀─────────────────────────────────────
            current ≤ under limit for under time
```

- When the current has stayed **above** the over limit for the over time, the
  rule changes to **over** and runs its *over* actions.
- When the current then stays **at or below** the under limit for the under
  time, the rule changes back to **normal** and runs its *under* actions.

If the current crosses back before the time runs out, the timer starts again
from zero. You can set the under limit lower than the over limit, which gives
hysteresis. It can't be higher than the over limit.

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

**Repeat while over.** If you tick *Repeat the event while over*, the node
sends the over event again every set number of seconds (default 1, which is
every second) for as long as the rule is over. This is useful for receivers
that expect a steady alarm signal. The repeats stop when the rule goes back to
normal: that is, when the current has been at or below the under limit for the
under time. They also go on while there is no valid reading, because the alarm
is still active. The status box shows how many times the event has been
repeated. The under event is always sent once.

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

- the rule's current
- its state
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

| Key | Meaning |
| --- | ------- |
| `modbus.host` | IPv4 address of the Modbus TCP server, common for all rules. Required if any write is enabled |
| `modbus.port` | TCP port, default 502 |
| `modbus.unit` | Unit identifier, 0–255, default 1 |
| `modbus.multiple` | `false`: functions 5/6 (default). `true`: functions 15/16 |
| `rules[].enable` | Rule is active |
| `rules[].name` | Shown on the page and in the log |
| `rules[].phase` | `L1`, `L2`, `L3` or `max` (the highest of the three) |
| `over.limit`, `over.time` | Over limit in A, and the time in seconds (0–86400) it must be passed |
| `under.limit`, `under.time` | Under limit in A (not above `over.limit`), and the time in seconds |
| `*.event` | `enable`, `class`, `type`, `data` (array of up to 8 bytes) |
| `over.event.repeat` | Resend the over event every this many seconds (1–3600) while the rule is over. 0 or missing = send once |
| `*.write` | `enable`, `type` (`holding` or `coil`), `register` (0–65535), `value` (-32768–65535 for a holding register, 0 or 1 for a coil) |

The Backup/Restore page doesn't include this configuration, just as it doesn't
include the HAN P1 parser configuration. To save the rules, use
`/psenseconfig.json` (see [HTTP API](http-api.md#power-sensing)).

[filename](./bottom-copyright.md ':include')
