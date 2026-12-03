# VSCP events

The node sends one event per configured [item](p1-parser.md#items) every
`event-interval` seconds (power, current and voltage as the
[average](p1-parser.md#averaging) over the interval), and alarm events when an
[alarm](p1-parser.md#alarms) condition starts. Events go to every enabled
transport: clients connected to the VSCP link server, the
[VSCP link client](link-client.md), MQTT, multicast, UDP and websockets.

## Common fields

| Field | Value |
| ----- | ----- |
| GUID | The node's GUID (which ends in `00:00`) with the last byte replaced by the item's `guid-lsb`. See [Node GUID](device-functionality.md#node-guid) |
| Priority | Normal (3) |
| Date / time | UTC, when the node's clock is set |
| Time stamp | Microseconds since start (32 bits) |

## Measurement events

The data layout depends on `vscp-class`. Multi-byte numbers are big endian
(most significant byte first).

### CLASS2.MEASUREMENT_STR (1040)

The default. The value is sent as text.

| Byte | Content |
| ---- | ------- |
| 0 | Sensor index |
| 1 | Zone |
| 2 | Subzone |
| 3 | Unit |
| 4- | Value as text, e.g. `113495.929`, trailing zeros removed |

### CLASS2.MEASUREMENT_FLOAT (1060)

| Byte | Content |
| ---- | ------- |
| 0 | Sensor index |
| 1 | Zone |
| 2 | Subzone |
| 3 | Unit |
| 4-11 | Value, 64-bit floating point |

### CLASS1.MEASUREMENT (10)

| Byte | Content |
| ---- | ------- |
| 0 | Data coding: `0xA0` (single precision float) + unit (bits 3-4) + sensor index (bits 0-2) |
| 1-4 | Value, 32-bit floating point |

Sensor index must be 0-7 and unit 0-3.

### CLASS1.MEASUREMENT64 (60)

| Byte | Content |
| ---- | ------- |
| 0-7 | Value, 64-bit floating point |

### CLASS1.MEASUREZONE (65)

| Byte | Content |
| ---- | ------- |
| 0 | Sensor index |
| 1 | Zone |
| 2 | Subzone |
| 3 | Data coding: `0xA0` + unit (bits 3-4) |
| 4-7 | Value, 32-bit floating point |

## Alarm events

| Field | Value |
| ----- | ----- |
| Class | CLASS1.ALARM (1) |
| Type | 2 Alarm (`"type": "on"`) or 13 Alarm reset (`"type": "off"`) |
| GUID | Node GUID, last byte from the `guid-lsb` of the item the alarm watches |
| Data | `alarm-byte`, `zone`, `subzone` |

## Example

With the default configuration, the reading `1-0:1.7.0(0001.780*kW)` is sent
as:

```
class 1040, type 14 (power), GUID …:04
data: 04 00 00 00 '1780'      sensor 4, zone 0, subzone 0, unit 0 (W), "1780"
```

[filename](./bottom-copyright.md ':include')
