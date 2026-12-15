# What is VSCP

**VSCP**, the *Very Simple Control Protocol*, is a free and open protocol for
automation, IoT and machine-to-machine communication, used for home and
building automation, sensors and control. VSCP is
placed in the public domain: anyone can use it, change it and build products
with it.

The idea is simple: **devices tell each other what happens, as events.** A
meter says "the power is 1780 W". A button says "I was pressed". A
controller says "turn off zone 1". Every device on the network can see
these events, and each device decides on its own what to do with them.

## Events

Everything in VSCP is an event. An event has a few fixed parts:

[![Anatomy of a VSCP event](images/vscp-event.svg)](images/vscp-event.svg ':ignore :target=_blank')

| Part | Meaning |
| ---- | ------- |
| **Class** | The kind of event: measurement, alarm, control, information, … |
| **Type** | What happened within the class. In CLASS1.ALARM, type 2 is *Alarm occurred* and type 13 is *Alarm reset* |
| **GUID** | A 16-byte globally unique id of the sender |
| **Data** | Details: the measured value, the alarm number, the zone the event is for, … |
| **Priority**, **time** | How urgent the event is, and when it happened |

Classes and types are defined in the
[VSCP specification](https://docs.vscp.org/spec/latest/#/), so a device from
one maker understands events from another. Some classes used by this node:

| Class | Types used | Sent by this node when |
| ----- | ---------- | ---------------------- |
| CLASS2.MEASUREMENT_STR (1040) and other measurement classes | 13 energy, 14 power, 5 current, 16 voltage, … | Every `event-interval`, one event per reading. See [Events](vscp-events.md) |
| CLASS1.ALARM (1) | 2 Alarm occurred, 13 Alarm reset | A [P1 parser alarm](p1-parser.md#alarms) or a [power sensing](power-sensing.md) rule triggers |
| CLASS1.CONTROL (30) | 5 TurnOn, 6 TurnOff | A [power sensing](power-sensing.md) rule is set up to send them, for example for [load shedding](examples.md#turning-off-loads-when-the-site-draws-too-much) |
| CLASS1.INFORMATION (20) | 9 Node heartbeat | Every 60 s. To the VSCP link server's clients, the link client, MQTT, UDP and websockets, each with its own **Send heartbeat** setting (on by default). Always on multicast (port 9598) when multicast is enabled. Data: 0, zone, subzone |

### Level I and Level II

VSCP has two levels:

- **Level I** events carry at most 8 data bytes and use classes 0–511. They
  fit in one CAN frame, so the same events work on small CAN and RS-485
  nodes.
- **Level II** events carry up to 512 data bytes and use classes up to
  65535. They are for TCP/IP networks. Class 1040, which this node sends by
  default, is a Level II class: it sends the value as text, for example
  `"1780"`.

Level I events can travel over Level II networks unchanged. That is why this
node, which is on WiFi, still sends alarms and control events as Level I
classes: small CAN nodes understand them too.

## GUID, zone and subzone

The **GUID** says *who* sent the event. Each VSCP device has its own GUID.
This node's GUID ends in `00:00`, and measurement and alarm events replace
the last byte with the item's `guid-lsb`, so every reading has its own
sender id. See [Node GUID](device-functionality.md#node-guid).

**Zone** and **subzone** say *what* an event is about, as numbers you choose:
zone 1 can be "the house" and subzone 2 "the EV charger". Many events carry
them in their data. A receiver is set up to act on certain zones and
subzones. The value **255 means "all"**.

## How devices act on events

VSCP devices don't call each other. A sender doesn't know who is listening,
and a receiver doesn't need to know who sends. Instead, a receiving device
has a **decision matrix**: a short list of rules, each saying *"when an event
with this class, type, zone and subzone arrives, do this"*.

| When this event arrives | Do this |
| ----------------------- | ------- |
| CLASS1.CONTROL, TurnOff, zone 1, subzone 1 | Open relay 1 (water heater off) |
| CLASS1.CONTROL, TurnOn, zone 1, subzone 1 | Close relay 1 (water heater on) |
| CLASS1.ALARM, Alarm occurred, from GUID …:00:17 | Turn on the warning lamp |

So adding a new device needs no change on the senders. A relay node, a
dashboard and a logger can all react to the same event, each in its own way.
See the [examples](examples.md).

## Registers and the MDF

Like every VSCP node, this one has **registers** that tools such as
[VSCP Works](https://github.com/grodansparadis/vscp-works-qt) read and write
over any transport: VSCP Works asks with a CLASS2.PROTOCOL read or write
register event and the node answers. The **MDF** (module description file)
says what each register means. The node gives its location in the standard
registers: `eurosource.se/smp1_0.json`. The file is
[mdf/smp1_0.json](https://github.com/grodansparadis/vscp-smart-han-port-interface/blob/main/mdf/smp1_0.json)
in the repository.

The standard registers (GUID, MDF location, firmware version, user id, ...)
are as in the [VSCP specification](https://grodansparadis.github.io/vscp-doc-spec/#/./vscp_register_abstraction_model),
at 0xFFFFFF80-0xFFFFFFFF as for every Level II node.

The node is a **Level II** node: one flat register space, no pages (all
registers are on page 0). In VSCP Works, tick **Full Level II** for the
connection and give the node's GUID (the one on the Module page). The node
has no interfaces of its own, so the link server's interface list
(`interface list`) holds only the node's GUID: select that interface for the
connection and VSCP Works fills in the GUID itself.

**Settings and status**

| Register | Name | Access | Content |
| -------- | ---- | ------ | ------- |
| 0x00 | Zone | read/write | Zone of the node (the zone on the Module page) |
| 0x01 | Subzone | read/write | Subzone of the node |
| 0x02 | Heartbeat | read/write | Send heartbeat, one bit per transport: 0 link server, 1 link client, 2 MQTT, 3 UDP, 4 websockets. The same settings as the web pages |
| 0x03 | Transports | read | Enabled transports: 0 link server, 1 link client, 2 MQTT, 3 multicast, 4 UDP receive, 5 UDP send, 6 websockets |
| 0x04 | Status | read | 0 meter data in the last minute, 1 clock set, 2 open box alert on, 3 box open |
| 0x10-0x13 | Restarts | read | 32 bits, MSB first |
| 0x14-0x17 | Events sent | read | 32 bits, MSB first |
| 0x18-0x1B | Events received | read | 32 bits, MSB first |
| 0x1C-0x1F | Errors | read | 32 bits, MSB first |

Zone, subzone and the heartbeat bits are saved, like a change on the web
page.

**Meter readings** (read only)

Four registers per reading, a 32-bit signed value, MSB first, from 0x100.
`0x80000000` means no value. Reading the first of the four takes a
snapshot, so the four bytes belong together.

| Registers | Reading | Unit |
| --------- | ------- | ---- |
| 0x100, 0x104 | Active energy import, export | Wh |
| 0x108, 0x10C | Reactive energy import, export | varh |
| 0x110, 0x114 | Active power import, export | W |
| 0x118, 0x11C | Reactive power import, export | var |
| 0x120-0x128, 0x12C-0x134 | Active power import, export L1-L3 | W |
| 0x138-0x140, 0x144-0x14C | Reactive power import, export L1-L3 | var |
| 0x150-0x158 | Voltage L1-L3 | 0.1 V |
| 0x15C-0x164 | Current L1-L3 | 0.01 A |

The node has no decision matrix: it sends events, it doesn't act on them.

## Transports

The event is the same on every network. VSCP defines how events travel over
CAN, RS-485, TCP/IP, UDP, multicast, MQTT, websockets and more. This node
sends every event on every transport you enable:

[![The HAN port interface in a VSCP system](images/vscp-system.svg)](images/vscp-system.svg ':ignore :target=_blank')

| Transport | Typical use |
| --------- | ----------- |
| VSCP link protocol (TCP 9598) | The [VSCP daemon](https://github.com/grodansparadis/vscp) or VSCP Works connects to the node, or the node connects to the daemon with the [link client](link-client.md) |
| MQTT | Home Assistant, Node-RED and other MQTT systems, through a broker |
| Multicast | Every VSCP device on the local network gets the event at once, with no server. Used in the [load shedding example](examples.md#turning-off-loads-when-the-site-draws-too-much) |
| UDP, websockets | Your own programs and web pages |

The transports are described under
[Device functionality](device-functionality.md#transports).

## Tools and more information

- [VSCP site](https://www.vscp.org)
- [VSCP documentation](https://docs.vscp.org/), including the
  [specification](https://docs.vscp.org/spec/latest/#/) with all classes
  and types
- [VSCP daemon](https://github.com/grodansparadis/vscp): a server that
  collects events from many devices and transports, and acts on them
- VSCP Works: a desktop tool to watch events, send events and configure
  devices

[filename](./bottom-copyright.md ':include')
