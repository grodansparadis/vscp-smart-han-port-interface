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
| CLASS1.INFORMATION (20) | 9 Node heartbeat | Every 60 s: to the VSCP link server's clients, the link client, MQTT, UDP and websockets (**Module → Send a node heartbeat**, on by default), and on multicast port 9598 (**Multicast → heartbeat**, its own setting). Data: 0, zone, subzone |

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
