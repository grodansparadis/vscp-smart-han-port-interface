# Examples

These examples show how to use the node's events in a VSCP system. If VSCP is
new to you, read [What is VSCP](vscp.md) first.

## Alarms on meter readings

The [P1 parser](p1-parser.md#alarms) can send an alarm event when a reading
goes above or below a limit. It sends two VSCP event types from
CLASS1.ALARM (1):

| Configuration | VSCP event | Class, type | Meaning |
| ------------- | ---------- | ----------- | ------- |
| `"type": "on"` | `VSCP_TYPE_ALARM_ALARM` | 1, 2 | *Alarm occurred* |
| `"type": "off"` | `VSCP_TYPE_ALARM_RESET` | 1, 13 | *Alarm reset* |

The data of both is three bytes: **alarm byte**, **zone** and **subzone**.
The alarm byte is a number you choose to tell your alarms apart. The event
comes from the node GUID with the last byte set to the `guid-lsb` of the
reading the alarm watches, so the receiver also knows which reading it is.

### Example: high current on L1

The main fuse is 25 A. Raise an alarm when L1 goes above 20 A, and reset it
when L1 is back below 18 A:

```json
"alarms": [
  {"type": "on",  "variable": "current_l1", "op": ">", "value": 20, "alarm-byte": 1, "zone": 0, "subzone": 0},
  {"type": "off", "variable": "current_l1", "op": "<", "value": 18, "alarm-byte": 1, "zone": 0, "subzone": 0}
]
```

`current_l1` is the `store` name of the L1 current item in the
[default configuration](p1-parser.md#default-configuration). Its `guid-lsb`
is 23, so both events are sent from `…:00:17`.

The two alarms watch the same reading and use the same alarm byte (1), so
they form a **pair**: the node sends one *Alarm occurred*, then one *Alarm
reset*, then the next *Alarm occurred*, and so on. The receiver also sees
from the alarm byte that the reset belongs to this alarm.

This is what happens during ten minutes with an EV charger starting at 2:00:

[![Alarm and Alarm reset events on the L1 current](images/alarm-timeline.svg)](images/alarm-timeline.svg ':ignore :target=_blank')

| Time | L1 current | Event sent | Class, type | GUID | Data |
| ---- | ---------- | ---------- | ----------- | ---- | ---- |
| 0:00 | 12.0 A | – (no alarm to reset) | | | |
| 2:00 | 21.2 A | Alarm occurred | 1, 2 | `…:00:17` | 1, 0, 0 |
| 4:00 | 19.4 A | – (still between the limits) | | | |
| 4:30 | 21.0 A | – (the alarm is already raised) | | | |
| 6:40 | 19.0 A | – (between the limits) | | | |
| 7:00 | 12.9 A | Alarm reset | 1, 13 | `…:00:17` | 1, 0, 0 |

How the P1 parser decides when to send:

- Alarms are checked on every telegram. *Alarm occurred* is sent on the
  first telegram above 20 A.
- It is not sent again until *Alarm reset* has been sent. A dip to 19.4 A
  and back above 20 A sends nothing.
- *Alarm reset* is sent on the first telegram below 18 A after an alarm.
  The gap between the limits (18–20 A) keeps a current that moves around
  one limit from sending events.
- After a restart, or after saving the configuration, no alarm is raised,
  so nothing is sent until the current goes above 20 A.
- With `"one-shot": true` on the "on" alarm, *Alarm occurred* is sent only
  once, until the next restart or saved configuration.

An "on" alarm and an "off" alarm form a pair when they have the same
`variable` and `alarm-byte` and opposite `op`. The "off" limit must be on
the normal side of the "on" limit (here 18 A is below 20 A), otherwise both
could be true at once and the configuration is not saved. An alarm without a
partner is sent each time its condition becomes true.

If short peaks should not raise an alarm, use a
[power sensing rule](#alarms-with-a-delay-and-repeat) instead: it waits until
the current has stayed over the limit for a set time.

### More alarm examples

Use a different alarm byte for each alarm, so receivers can tell them apart.
The `value` is compared with the reading after `factor`, so power is in W
with the default configuration.

```json
"alarms": [
  {"type": "on",  "variable": "active_effect_out", "op": ">", "value": 11000, "alarm-byte": 2, "zone": 0, "subzone": 0},
  {"type": "off", "variable": "active_effect_out", "op": "<", "value": 9000,  "alarm-byte": 2, "zone": 0, "subzone": 0},

  {"type": "on",  "variable": "active_effect_in",  "op": ">", "value": 100,   "alarm-byte": 3, "zone": 0, "subzone": 0},
  {"type": "off", "variable": "active_effect_in",  "op": "<", "value": 1,     "alarm-byte": 3, "zone": 0, "subzone": 0},

  {"type": "on",  "variable": "voltage_l1",        "op": "<", "value": 207,   "alarm-byte": 4, "zone": 0, "subzone": 0},
  {"type": "off", "variable": "voltage_l1",        "op": ">", "value": 215,   "alarm-byte": 4, "zone": 0, "subzone": 0},

  {"type": "on",  "variable": "voltage_l2",        "op": "<=", "value": 0,    "alarm-byte": 5, "zone": 0, "subzone": 0},
  {"type": "off", "variable": "voltage_l2",        "op": ">", "value": 200,   "alarm-byte": 5, "zone": 0, "subzone": 0}
]
```

| Alarm byte | Alarm occurred when | Alarm reset when | Sent from |
| :--------: | ------------------- | ---------------- | --------- |
| 2 | Import power is above 11 kW | Import power is below 9 kW | `…:00:04` (`active_effect_out`) |
| 3 | The site exports power, for example from solar panels | Export has stopped | `…:00:05` (`active_effect_in`) |
| 4 | L1 voltage is below 207 V (230 V − 10 %) | L1 voltage is back above 215 V | `…:00:14` (`voltage_l1`, guid-lsb 20) |
| 5 | L2 voltage is zero, for example a blown main fuse | L2 voltage is back above 200 V | `…:00:15` (`voltage_l2`, guid-lsb 21) |

Use `"<="` to catch exactly zero: `"<"` with `0` never fires. The phase
current is zero whenever nothing is on, so the voltage is the better sign of a
blown fuse. See [Alarm on a low or zero value](power-sensing.md#alarm-on-a-low-or-zero-value)
for a rule that waits a while and watches all three phases at once.

### Receiving the alarms

- **VSCP devices** act on the alarm with a decision matrix row such as
  *"CLASS1.ALARM, Alarm occurred, alarm byte 1 → turn on the warning lamp"*.
  See [How devices act on events](vscp.md#how-devices-act-on-events).
- **MQTT**: with the default publish topic `vscp/{{guid}}/{{class}}/{{type}}/{{sindex}}`,
  alarms are published under `vscp/<node GUID>/1/2/…` and
  `vscp/<node GUID>/1/13/…`. Subscribe to `vscp/+/1/#` to get all alarms
  from all nodes, for example in Home Assistant or Node-RED.
- **VSCP daemon**: connect it with the [link client](link-client.md) and let
  it log the alarms or send an e-mail.

## Alarms with a delay and repeat

The [power sensing](power-sensing.md) page sends CLASS1.ALARM events too,
but works differently from the P1 parser alarms:

| | P1 parser alarms | Power sensing |
| --- | --- | --- |
| Watches | Any reading with a `store` name | Phase current or voltage: L1, L2, L3, or the highest or lowest of them |
| Sends | On the first telegram past the limit | When the current has stayed past the limit for a set time |
| Hysteresis | A pair of "on" and "off" alarms with different limits | One rule with an over limit and a lower under limit |
| At start | Nothing. No alarm is raised | Nothing. Every rule starts as normal |
| Alarm on | Any limit, `>`, `>=`, `<` or `<=` | Over a limit, or at or under a limit (zero included) |
| Repeat | No | Optional: repeat *Alarm occurred* every few seconds while in alarm |
| Event | CLASS1.ALARM only | Any class and type, by default CLASS1.ALARM 2 and 13 |

A rule that sends *Alarm occurred* when the highest phase has been above
20 A for 30 s, repeats it every 10 s, and sends *Alarm reset* when the
current has been at or below 18 A for 60 s:

```json
{
  "enable": true, "name": "Fuse warning", "phase": "max",
  "over":  { "limit": 20, "time": 30,
             "event": { "enable": true, "class": 1, "type": 2,  "data": [1, 0, 0], "repeat": 10 } },
  "under": { "limit": 18, "time": 60,
             "event": { "enable": true, "class": 1, "type": 13, "data": [1, 0, 0] } }
}
```

Power sensing events come from the node GUID itself (ending in `00:00`).

## Turning off loads when the site draws too much

A site has a main fuse, for example 25 A per phase. When the water heater,
the EV charger and the stove are all on, the current can come close to the
fuse limit. Here the node turns off the less important loads before that
happens, and turns them back on when there is room again. It sends
**CLASS1.CONTROL TurnOff / TurnOn** events by **multicast**, so every device
on the local network gets them at once.

[![Load shedding with multicast](images/load-shedding.svg)](images/load-shedding.svg ':ignore :target=_blank')

Why multicast:

- **One event, many receivers.** The node doesn't need a list of devices to
  switch. Each receiver listens for its own zone and subzone.
- **No server.** The node, the relays and the charger talk directly over the
  LAN. It keeps working when the home server is down.
- **Easy to extend.** Adding a load is a new rule on the node and a new
  receiver. The other devices are not touched.

### 1. Turn on multicast on the node

Open **Configuration → Multicast**:

| Setting | Value |
| ------- | ----- |
| Enable | on |
| Multicast IP address | `224.0.23.158` (the VSCP multicast group) |
| Port | `9598` |
| TTL | Keep the default. Multicast normally stays in the local network |
| Enable Encryption | on (the default) |

The encryption level (AES-128, AES-192 or AES-256) and the security key
are set under **Configuration → Module**. The default is AES-128. Every
receiver needs the same key. Change it from the default: the default key is
the same on every VSCP device, so it doesn't keep anyone out.

?> Some WiFi access points and switches limit multicast. If a receiver gets
nothing, check for settings such as *multicast to unicast*, *IGMP snooping*
or *multicast rate*, and test with the receiver below.

### 2. Set up the rules

Open **Configuration → Power Sensing** and set up one rule per load. Both
rules watch the highest of the three phases (`max`):

| Rule | Load | Turn off when | Turn on again when | Event data |
| ---- | ---- | ------------- | ------------------ | ---------- |
| Shed water heater | Water heater, 2 kW (about 9 A) | over 21 A for 10 s | at or below 12 A for 5 min | 0, zone 1, subzone 1 |
| Shed EV charger | EV charger, 3.7 kW (about 16 A) | over 23 A for 5 s | at or below 7 A for 10 min | 0, zone 1, subzone 2 |

The water heater goes first, at a lower limit. If that isn't enough, the EV
charger follows.

!> **Choose the under limit as the over limit minus the load's current.**
When the load is turned on again, the current rises by that much. With an
under limit of 12 A, turning on the 9 A water heater gives at most 21 A,
which doesn't turn it off again. A higher under limit makes the load switch
on and off over and over.

The over event is CLASS1.CONTROL (30) type 6, **TurnOff**. The under event is
CLASS1.CONTROL type 5, **TurnOn**. The data is *user byte, zone, subzone*.
Tick **Repeat the event while over** with 10 s, so a receiver that missed the
first event, or was restarted, still turns off:

```json
{
  "rules": [
    {
      "enable": true, "name": "Shed water heater", "phase": "max",
      "over":  { "limit": 21, "time": 10,
                 "event": { "enable": true, "class": 30, "type": 6, "data": [0, 1, 1], "repeat": 10 } },
      "under": { "limit": 12, "time": 300,
                 "event": { "enable": true, "class": 30, "type": 5, "data": [0, 1, 1] } }
    },
    {
      "enable": true, "name": "Shed EV charger", "phase": "max",
      "over":  { "limit": 23, "time": 5,
                 "event": { "enable": true, "class": 30, "type": 6, "data": [0, 1, 2], "repeat": 10 } },
      "under": { "limit": 7, "time": 600,
                 "event": { "enable": true, "class": 30, "type": 5, "data": [0, 1, 2] } }
    }
  ]
}
```

This is what happens on the network:

[![Load shedding sequence](images/load-shedding-flow.svg)](images/load-shedding-flow.svg ':ignore :target=_blank')

1. The meter sends a telegram every 1–10 s. The node takes the highest phase
   current.
2. When it has been over 21 A for 10 s, the *Shed water heater* rule goes
   **over** and sends TurnOff for zone 1, subzone 1 by multicast. Every
   receiver gets it. The water heater's receiver turns off; the EV charger's
   receiver ignores it, as its subzone is 2.
3. While the rule is over, the node repeats the TurnOff every 10 s.
4. When the current has been at or below 12 A for 5 minutes, the rule goes
   back to **normal** and sends TurnOn once. The water heater turns on.
5. If the repeated TurnOff events stop without a TurnOn (the node restarted,
   or the network is down), the receiver turns its load on again after a
   minute. A lost event never leaves the water heater off for good.

If the EV charger has a Modbus TCP interface, the rule can also lower its
charging current directly, with a
[Modbus register write](power-sensing.md#actions) instead of switching it
off.

### 3. Receivers

**VSCP relay nodes.** A VSCP relay or I/O node on the network, set up with
the same security key, can switch the load with two decision matrix rows:

| Event | Zone | Subzone | Action |
| ----- | :--: | :-----: | ------ |
| CLASS1.CONTROL TurnOff (30, 6) | 1 | 1 | Relay off |
| CLASS1.CONTROL TurnOn (30, 5) | 1 | 1 | Relay on |

**A small script.** Any computer on the network, for example a Raspberry Pi,
can do the same with this Python program. It needs Python 3 and the
`cryptography` package (`sudo apt install python3-cryptography`, or
`pip install cryptography`). Set `KEY` to the node's security key (its
length selects AES-128, AES-192 or AES-256), `HMAC_KEY` to the node's HMAC
key if **Authenticate (HMAC)** is on for multicast (see
[Security](security.md#authenticated-udp-and-multicast-hmac)), and
`ZONE` and `SUBZONE` for the load. Put your own switching code in
`set_load()`, for example a call to your smart plug's HTTP API:

```python
#!/usr/bin/env python3
"""Switch one load from CLASS1.CONTROL TurnOff/TurnOn events sent by multicast."""
import hashlib
import hmac
import socket
import struct
import time

from cryptography.hazmat.primitives import padding
from cryptography.hazmat.primitives.ciphers import Cipher, algorithms, modes

GROUP, PORT = "224.0.23.158", 9598
ZONE, SUBZONE = 1, 1     # The load this script switches
RESTORE_AFTER = 60       # Seconds without TurnOff before the load goes on again
# The node's security key (Configuration -> Module): 16 bytes for AES-128,
# 24 for AES-192, 32 for AES-256. None: accept only unencrypted frames.
# With a key, unencrypted frames are ignored.
KEY = bytes.fromhex("A4A86F7D7E119BA3F0CD06881E371B98")
# The node's HMAC key (Configuration -> Module, 64 hex digits) when
# "Authenticate (HMAC)" is on for multicast. Then only authenticated frames
# are accepted. None: HMAC is off.
HMAC_KEY = None

CLASS1_CONTROL, TURN_ON, TURN_OFF = 30, 5, 6


def crc_ccitt(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else crc << 1
            crc &= 0xFFFF
    return crc


def decrypt(frame):
    """AES frame: type byte, encrypted frame, 16-byte IV at the end."""
    body, iv = frame[1:-16], frame[-16:]
    if len(frame) < 33 or len(body) % 16:
        return None
    dec = Cipher(algorithms.AES(KEY), modes.CBC(iv)).decryptor()
    return frame[:1] + dec.update(body) + dec.finalize()


def authenticated(record):
    """Authenticated frame: [0x55][version 1 | length][type][AES][IV][tag].
    Returns the plain frame, or None if the tag doesn't match."""
    if KEY is None or HMAC_KEY is None or len(record) < 3 + 1 + 16 + 32:
        return None
    word = int.from_bytes(record[1:3], "big")
    if word >> 13 != 1 or (word & 0x1FFF) != len(record) - 3:
        return None
    typ, body, iv, tag = record[3:4], record[4:-32], record[-32:-16], record[-16:]
    good = hmac.new(HMAC_KEY, record[:3] + typ + body + iv, hashlib.sha256).digest()[:16]
    if not hmac.compare_digest(tag, good) or len(body) % 16:
        return None
    dec = Cipher(algorithms.AES(KEY), modes.CBC(iv)).decryptor()
    unpad = padding.PKCS7(128).unpadder()
    try:
        plain = unpad.update(dec.update(body) + dec.finalize()) + unpad.finalize()
    except ValueError:
        return None
    return typ + plain


def decode(frame):
    """Return (class, type, guid, data) of a VSCP event frame, or None."""
    if len(frame) < 1:
        return None
    if frame[0] == 0x55:  # Authenticated frame
        frame = authenticated(frame)
        if frame is None:
            return None
    elif HMAC_KEY is not None:  # HMAC on: nothing else is accepted
        return None
    elif KEY is not None:
        frame = decrypt(frame)
        if frame is None:
            return None
    if frame[0] >> 4 != 0:  # Not an event frame
        return None
    encryption = frame[0] & 0x0F
    # 0 = none, 1 = AES-128, 2 = AES-192, 3 = AES-256 (key length / 8 - 1)
    if encryption != (0 if KEY is None else len(KEY) // 8 - 1):
        return None
    if len(frame) < 38:
        return None
    size = (frame[34] << 8) | frame[35]
    end = 36 + size
    if len(frame) < end + 2:
        return None
    if crc_ccitt(frame[1:end]) != (frame[end] << 8) | frame[end + 1]:
        return None
    vscp_class = (frame[14] << 8) | frame[15]
    vscp_type = (frame[16] << 8) | frame[17]
    return vscp_class, vscp_type, frame[18:34], frame[36:end]


def set_load(on):
    print(time.strftime("%H:%M:%S"), "load", "ON" if on else "OFF", flush=True)
    # Switch your relay or smart plug here, for example with its HTTP API.


def mine(data):
    # Zone and subzone 255 mean "all"
    return len(data) >= 3 and data[1] in (ZONE, 255) and data[2] in (SUBZONE, 255)


sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
sock.bind(("", PORT))
mreq = struct.pack("4s4s", socket.inet_aton(GROUP), socket.inet_aton("0.0.0.0"))
sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
sock.settimeout(5)

shed_at = None  # Time of the last TurnOff; None while the load is on
while True:
    try:
        ev = decode(sock.recv(1024))
    except socket.timeout:
        ev = None
    now = time.monotonic()
    if ev and ev[0] == CLASS1_CONTROL and mine(ev[3]):
        if ev[1] == TURN_OFF:
            if shed_at is None:
                set_load(False)
            shed_at = now
        elif ev[1] == TURN_ON and shed_at is not None:
            set_load(True)
            shed_at = None
    if shed_at is not None and now - shed_at > RESTORE_AFTER:
        set_load(True)  # The TurnOff events stopped: the node or network may be down
        shed_at = None
```

Save it as `vscp-shed.py` and run `python3 vscp-shed.py`. Run one copy per
load, each with its own zone and subzone. The program checks each frame's
CRC and ignores everything that isn't a TurnOff or TurnOn for its load,
including the node's measurement events and heartbeat. With a key set, it
also ignores unencrypted frames, and frames encrypted with another key fail
the CRC check. If the node has encryption turned off, set `KEY = None`. With
`HMAC_KEY` set it accepts only authenticated frames whose tag matches, so a
changed or forged frame is ignored before it is decrypted.

`RESTORE_AFTER` must be longer than the node's repeat interval (10 s here).

**To test** without waiting for a real overload, lower the over limit of a
rule to just below the present current for a moment, save, and watch the
script print `load OFF`. Put the limit back afterwards.

### Things to keep in mind

- **Load shedding is a convenience, not a protection.** The main fuse still
  protects the installation. The node reads the meter every 1–10 s, and
  each rule waits its over time before acting.
- **Encryption keeps strangers out, within limits** (see
  [How the encryption works](security.md#how-the-encryption-works)). Only a device with the
  key can make events that the receivers accept, and the readings can't be
  read by others on the network. But a recorded frame can be sent again
  later, and the key is shared by all your devices. Use it on a network you
  trust.
- **The node must be running.** If it is off, nothing is shed. The receivers
  then keep, or go back to, their normal state.

[filename](./bottom-copyright.md ':include')
