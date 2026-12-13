# Device functionality

This page describes everything the node does, from power-up to the events it
sends. Each section links to the detailed page where there is one.

```
 Meter ──P1──▶ UART ──▶ P1 parser ──┬──▶ Power data ──┬──▶ Power meter page (/power)
                                    │                 ├──▶ Hourly / monthly / yearly history
                                    │                 └──▶ Power sensing rules ──▶ Modbus TCP writes
                                    │                                │
                                    └──▶ Measurement + alarm events ─┴──▶ Event dispatcher
                                                                              │
          ┌──────────────┬──────────────┬──────────┬───────────┬──────────────┼──────────────┐
          ▼              ▼              ▼          ▼           ▼              ▼              ▼
     VSCP link      VSCP link        MQTT     Multicast       UDP        Websockets     (statistics)
     server         client                                              ws1 / ws2
```

## At a glance

| Area | What the node does |
| ---- | ------------------ |
| Meter input | Reads DSMR/P1 ASCII telegrams (DSMR 2.2–5.0.2, Swedish HAN, Belgian e-MUCS and similar) on a UART, checks the CRC16, keeps the latest values. See [HAN P1 parser](p1-parser.md) and [P1/HAN by country](han-p1-standards.md) |
| Readings | 26 standard values (energy, power, voltage and current per phase) shown live on the [power meter page](power-meter.md) |
| History | Energy per hour (24 h, RAM) and per month and year (10 years, flash), import and export |
| Events | VSCP measurement events per configured OBIS item, alarm events on limits. See [VSCP events](vscp-events.md) |
| Power sensing | Phase current rules that send VSCP events and write Modbus TCP registers or coils. See [Power sensing](power-sensing.md) |
| Open box alert | A Hall sensor and a magnet in the lid: an alarm event when the box is opened. See [Open box alert](#open-box-alert) |
| Transports | VSCP link protocol server and client, MQTT (with TLS), VSCP multicast, VSCP UDP, VSCP websockets ws1/ws2 |
| Setup | WiFi provisioning over Bluetooth LE (or SoftAP), web interface with basic authentication |
| Maintenance | Over-the-air firmware upgrade, backup/restore of settings, factory reset, live logs, node information |

## Start-up

1. Settings are loaded from flash (NVS). Missing settings get their default
   values, which are then saved.
2. If the node has no GUID, one is created from the WiFi MAC address:
   `FF:FF:FF:FF:FF:FF:FF:FE:<MAC, 6 bytes>:00:00`. See [Node GUID](#node-guid).
3. WiFi starts. A node without WiFi credentials starts
   [provisioning](#wifi-and-provisioning) first.
4. The web server starts, then the HAN reader, power sensing, the VSCP link
   client and the transports that are enabled.
5. The clock is set by SNTP (`pool.ntp.org`). Until then the meter's own time
   stamp is used, if it sends one.

## Node GUID

Every VSCP node is identified by a 16-byte GUID. Set it under
**Configuration → Module**, written as 16 hex bytes separated by colons
(32 hex digits without colons are also accepted).

- **The two least significant bytes (the last two) must be `00:00`.** The node
  uses them for its own sources: P1 measurement and alarm events replace the
  last byte with the item's `guid-lsb`, so one node can appear as up to 256
  sources (`…:00:00` to `…:00:FF`).
- Leave the field empty to use the default, built from the WiFi MAC address:
  `FF:FF:FF:FF:FF:FF:FF:FE:<MAC, 6 bytes>:00:00`.
- A GUID that is not 16 hex bytes, doesn't end in `00:00`, or is all zero is
  refused, and none of the module settings are saved. The browser checks the
  format too.
- If a stored GUID breaks the rule (for example from an old backup), the
  Module and HAN P1 Parser pages show a warning and the boot log says so.
  Restoring a backup with such a GUID keeps the current GUID.
- Power sensing events and the multicast heartbeat use the GUID unchanged.
  MQTT topics with `{{guid}}` use the new GUID after a restart.

## WiFi and provisioning

A new node has no WiFi credentials and starts Espressif's network
provisioning service:

| Setting | Value |
| ------- | ----- |
| Transport | Bluetooth LE (default build). SoftAP can be chosen in `menuconfig` |
| Device name | `PROV_` followed by the last three bytes of the MAC address in hex, for example `PROV_A1B2C3` |
| Security | Protocomm security version 1 (version 2 can be chosen in `menuconfig`) |
| Proof of possession (setup code) | Eight random characters per node, made on the first start and kept in NVS (namespace `prov`). Printed in the serial log while waiting for setup, and shown on the **Node Information** page. Factory defaults keep it; erasing the flash makes a new one. See [Security](security.md#wifi-setup) |
| App | *ESP BLE Prov* (Android, iOS). A QR code for the app, including the setup code, is printed on the serial log |

After provisioning the node joins the network and keeps the credentials.
Under **Configuration → WiFi** you can then set:

- a primary and a secondary (fallback) network
- a static IPv4 address, netmask, gateway and DNS server instead of DHCP
- under **Power**, the maximum transmit power, 2–20 dBm (default 11). The
  P1 port gives at most 250 mA, and transmitting draws the most current.
  Raise it if the connection is poor. It is applied at once.
- under **Power**, the radio start delay after power-up, 0–5000 ms
  (default 500), so the reservoir capacitor can charge before WiFi starts.
  It is used at the next power-up

When you save a changed network, password or IP setting, the node reconnects
with it about a second after the page has replied. With a new static IP
address, open the web page at that address. Changing only the power settings
does not reconnect.

Only 2.4 GHz networks are supported (ESP32-C3).

## Meter input and readings

The HAN reader runs in its own task:

- UART1, default **GPIO20, 115200 baud, 8N1**. Pin, speed, data bits, parity,
  stop bits and inversion of the RX line are configurable on the HAN P1
  Parser page (**Meter input**), so boards without an inverting transistor and
  older DSMR meters (9600 baud, 7E1) can also be read. The page warns when
  data arrives but no telegram is recognised, which usually means the
  inversion is wrong. See [Inverting the input](p1-parser.md#inverting-the-input).
- A telegram runs from `/` to `!` and is followed by a CRC16. Telegrams with a
  bad CRC, or longer than 2048 bytes, are dropped and counted. Telegrams
  without a CRC (DSMR before 4.0) are accepted.
- If no good telegram arrives for 60 s, all readings are marked as not
  available.
- The node's clock is set from the meter's time stamp (`0-0:1.0.0`) when SNTP
  has not set it.

The 26 standard readings feed the power page, the energy history and the
power sensing rules. They don't depend on the parser configuration. The
configuration (`items` and `alarms`, the same JSON format as the
`vscpl2drv-energy-p1` driver) only decides which VSCP events are sent. See
[HAN P1 parser](p1-parser.md).

## Energy history

| History | Resolution | Depth | Stored |
| ------- | ---------- | ----- | ------ |
| Hourly | 1 hour | 24 hours | RAM (lost at restart) |
| Monthly / yearly | 1 month | 10 years | Flash, written at most every 6 hours and at each new month |

History is built from the cumulative import (`1.8.0`) and export (`2.8.0`)
registers. It needs the correct time; see [Power meter page](power-meter.md#time).
Months start at local midnight in the time zone set by `DEFAULT_TIMEZONE`
(default Swedish time).

## Events from the node

Events come from four sources:

| Source | Events | Details |
| ------ | ------ | ------- |
| P1 parser items | One measurement event per item every `event-interval` seconds (0 = every telegram). Power, current and voltage are averaged over the interval | [VSCP events](vscp-events.md) |
| P1 parser alarms | CLASS1.ALARM Alarm / Alarm reset when a stored value passes a limit | [HAN P1 parser](p1-parser.md) |
| Power sensing | Any class and type, on over and under transitions, and optionally repeated while over | [Power sensing](power-sensing.md) |
| Open box alert | CLASS1.ALARM Alarm when the box opens, Alarm reset when it closes | [Open box alert](#open-box-alert) |

All events carry the node's GUID (measurement and alarm events replace the
last byte with the item's `guid-lsb`), normal priority, and the UTC date and
time when the clock is set. Every event goes to every enabled transport. Each
transport has its own queue, so a slow transport doesn't hold up the others.
A full queue drops the event for that transport and counts an overrun.

Events received from clients (link server, MQTT subscribe topic, UDP,
multicast, websockets) are counted. The node does not act on them yet.

## Transports

| Transport | Default | Port | Notes |
| --------- | ------- | ---- | ----- |
| VSCP link server | **On** | TCP 9598 | VSCP link protocol for clients such as VSCP Works. Login `vscp` / `secret`. Up to 2 connections at a time. Clients can send and read events, use a receive loop, set filters and masks, and read statistics and node information. Optional TLS with a self-signed certificate the node makes itself (EC P-256, kept in NVS namespace `linktls`); see [Security](security.md#encrypting-the-link-server-tls) |
| VSCP link client | Off | 9598 | The node connects to a remote VSCP server, logs in and sends its events there. Can also fetch events. See [VSCP link client](link-client.md) |
| MQTT | Off | 1883 | See [MQTT](#mqtt) |
| Multicast | Off | UDP 9598, group `224.0.23.158` | VSCP multicast frames, TTL 10, AES encryption (on by default), heartbeat every 60 s |
| UDP | Off | UDP 33333 | VSCP UDP frames, send and receive switched on separately, default broadcast `255.255.255.255`, AES encryption (on by default) |
| Websockets | Off | TCP 8884 | VSCP websocket protocols `/ws1` (text) and `/ws2` (JSON), login `vscp` / `secret`, credentials encrypted with the security key (AES-128, -192 or -256 by key length). If the port is set to the web port, the endpoints are served by the web server |

### MQTT

| Setting | Default |
| ------- | ------- |
| Broker | `mqtt://`, port 1883, optional user name and password |
| TLS | Off. CA certificate, client certificate and client key (PEM) can be set |
| Client id | `vscp-smp1` |
| Publish topic | `vscp/{{guid}}/{{class}}/{{type}}/{{sindex}}` |
| Subscribe topic | `vscp-smp1/{{guid}}` |
| Payload format | JSON (also XML, VSCP string or binary frame) |
| QoS / retain | 0 / off |
| Log topic | `vscp-smp1/{{guid}}/log` (used when MQTT logging is selected) |

Topics can contain these tags:

| Tag | Replaced with |
| --- | ------------- |
| `{{node}}` | Node name |
| `{{guid}}` | Node GUID |
| `{{evguid}}` | Event GUID |
| `{{class}}`, `{{type}}` | Event class and type |
| `{{nickname}}`, `{{evnickname}}` | Node / event nickname (last two GUID bytes) |
| `{{sindex}}` | Sensor index of a measurement event |

### Encryption

UDP and multicast frames are encrypted by default, using the node's security
key and the **Encryption level** set under **Configuration → Module**:

| Encryption level | Security key | Default |
| ---------------- | ------------ | ------- |
| None | Not used: UDP and multicast are sent unencrypted | |
| AES-128 | 16 bytes, written as 32 hex digits | Yes, with the VSCP default key |
| AES-192 | 24 bytes, 48 hex digits | |
| AES-256 | 32 bytes, 64 hex digits | |

Each transport's page also has an **Enable Encryption** box (on by default)
to turn encryption off for that transport. Receivers must use the same key.

?> **Nodes set up with older firmware** had encryption off. The first time
the new firmware starts, it switches encryption on for UDP and multicast
once, with the AES variant that fits the stored key (AES-128 for the
default key), and logs it. If you turn encryption off afterwards, that
choice is kept. Set the same key on your receivers, or turn encryption off
again.

- The key must have the length the level needs. The Module page doesn't
  save a key and level that don't match, and says what is wrong. If they
  don't match after restoring a backup, the node doesn't send UDP and
  multicast events at all, rather than sending them unencrypted, and logs
  why.
- An encrypted frame is the frame type byte (not encrypted; its low four
  bits give the level: 1, 2 or 3), then the rest of the frame encrypted with
  AES-CBC and PKCS#7 padding, then the 16-byte IV. Each frame gets a new
  random IV.
- The multicast heartbeat is always sent unencrypted, so other devices can
  find the node.
- Received UDP and multicast frames are decrypted according to their type
  byte, with the same key.
- **Websockets** use the same key. The login (`AUTH`) is always encrypted,
  with the AES variant of the key's length: AES-128 for a 16-byte key,
  AES-192 for 24 bytes, AES-256 for 32 bytes, whatever the encryption level.
  The client must encrypt the credentials the same way.
- **ws1 binary frames** follow the client: once a client sends an encrypted
  binary frame, the node encrypts its replies and the events it sends to
  that client the same way, until the client sends an unencrypted frame.
  The AES variant (in the low four bits of the type byte) must be the one
  of the key's length; other frames are rejected.

!> The default key is the same on every VSCP device. Set your own key under
**Configuration → Module**, and the same key on the receivers. See
[Making a key](security.md#making-a-key).

An example receiver in Python, with decryption, is in the
[load shedding example](examples.md#_3-receivers).

## Power sensing

Up to 8 rules watch L1, L2, L3 or the highest phase current. A rule goes
**over** when the current has been above a limit for a set time and back to
**normal** when it has been at or below a (lower or equal) limit for a set
time. Each change can send a VSCP event (optionally repeated every few
seconds while over) and write a holding register or coil on one Modbus TCP
server. See [Power sensing](power-sensing.md).

## Open box alert

On board revision D, a linear Hall sensor (U3, SS49E) on GPIO3 senses a
magnet in the lid (see [Hardware](hardware.md#open-box-alert-rev-d)). Turn
the alert on under **Configuration → Open box alert**.

The node reads the sensor five times a second and compares the reading with
the sensor's **no-magnet level**. With the magnet close, the reading is far
from that level and the box is **closed**. When the reading comes closer to
the level than the **threshold**, the box is **open**. Which pole of the
magnet faces the sensor doesn't matter. A change must last for 5 readings
(1 second), and 20 mV of hysteresis around the threshold stops a borderline
magnet from flickering.

| Event | When | Data |
| ----- | ---- | ---- |
| CLASS1.ALARM (1), Alarm occurred (2) | The box opens, or is open when the node starts | Alarm byte, zone, subzone |
| CLASS1.ALARM (1), Alarm reset (13) | The box closes after an Alarm | Alarm byte, zone, subzone |

One Alarm reset follows each Alarm. A box that is closed when the node starts
sends nothing.

| Setting | Default | Meaning |
| ------- | ------- | ------- |
| Enable | Off | Read the sensor and send alarms |
| Sensor GPIO | 3 (ESP32-C3), 34 (ESP32) | Must be an ADC1 pin: ADC2 doesn't work while WiFi is on |
| No-magnet level | 1250 mV | The reading without a magnet. 1250 mV fits the SS49E at 5 V with the rev D divider |
| Threshold | 100 mV | Open when the reading is closer than this to the no-magnet level (40–2000 mV) |
| Alarm byte, zone, subzone | 100, 0, 0 | Data of the alarm events |

**Setting it up**

1. Turn on **Enable** and save. The page shows the reading and the state;
   reload it to update.
2. Open the box, or hold the magnet away, and press **Use the present
   reading as no-magnet level**. This takes out the sensor's and the 5 V
   supply's tolerances.
3. Close the box. The page should show **closed**, and the reading should be
   well over the threshold away from the no-magnet level (for example
   300 mV away with a 100 mV threshold). If not, move the magnet closer or
   lower the threshold.
4. Open and close the box once and check that the Alarm and Alarm reset
   arrive at your receiver.

The **Node Information** page shows the box state while the alert is on.

## Web interface

The web server runs on port 80 with basic authentication (default `vscp` /
`secret`). The main menu has the power meter, configuration, node
information, live logs, firmware upgrade and restart. The configuration menu
has one page per area. See [Web interface](web-interface.md) and, for the
JSON endpoints used by the pages, [HTTP API](http-api.md).

## Logging

| Output | Notes |
| ------ | ----- |
| Serial | Always on (USB serial/JTAG and UART0 TX) |
| Live logs page | `/logs` shows the log as it is written |
| UDP | Log lines sent to a log server (default port 514) |
| MQTT | Log lines published to the MQTT log topic |

The log level (none, error, warning, info, debug, verbose) and output are set
under **Configuration → Logging**.

## Maintenance

| Function | Where | Notes |
| -------- | ----- | ----- |
| Firmware upgrade | **Firmware Upgrade** | From a URL (default `http://vscp.org/firmware/vscp-smart-p1/firmware.bin`) or by uploading a `.bin` file. Two 1856 KB OTA slots; the node restarts into the new image and settings are kept |
| Backup | **Configuration → Backup** | Downloads all module, WiFi and transport settings as JSON. Passwords, the security key and MQTT certificates are scrambled in the file, not strongly encrypted: keep the file private. See [Security](security.md#backup-file) |
| Restore | **Configuration → Restore** | Loads a backup file |
| Factory defaults | **Configuration → Set factory defaults** | Erases the module, web, transport and logging settings (NVS namespace `config`) and restarts. The GUID goes back to the default built from the MAC address. The WiFi credentials, P1 parser configuration, power sensing rules and energy history are kept |
| Node information | **Node Information** | Chip and flash, ESP-IDF and application version, heap, reset reason, restart count, uptime, GUID, event counters, WiFi and IP details, encryption level |
| Restart | **Restart** | |

!> Backup/restore does not yet include the HAN P1 parser configuration or the
power sensing rules. Copy them from their pages (or `/p1config.json` and
`/psenseconfig.json`) to keep them.

## Settings storage

All settings are kept in the ESP32 NVS flash partition. They survive restarts
and firmware upgrades.

| Namespace / key | Contents |
| --------------- | -------- |
| `config` | Module, WiFi networks, web, transports, logging, statistics |
| `p1` / `config` | HAN P1 parser configuration (JSON) |
| `psense` / `config` | Power sensing configuration (JSON) |
| `energy` | Monthly and yearly energy history |
| (ESP-IDF WiFi) | Credentials from provisioning |

## LEDs and button

The pins depend on the chip the firmware is built for:

| Item | HAN board (ESP32-C3) | ESP32 development board | Current firmware |
| ---- | -------------------- | ----------------------- | ---------------- |
| WiFi LED | GPIO0 (LED A on J3) | GPIO2 | Blinks the *connecting* pattern from start |
| Status LED | GPIO1 (LED B on J3) | GPIO4 | Blinks the *factory reset* pattern from start |
| Button | GPIO9 (Boot jumper J5) | GPIO0 (BOOT) | Created, but has no action yet. Held (shorted) while resetting, it starts the ROM download mode |

?> LED status patterns are not finished yet. Build for the HAN board with
`idf.py set-target esp32c3`: the pins are chosen from the target.

## Defaults

| Setting | Default |
| ------- | ------- |
| Node name | `VSCP Smart meter i/f` |
| Zone / subzone | 0 / 0 |
| Web | Port 80, `vscp` / `secret` |
| VSCP link server | On, port 9598, `vscp` / `secret`, TLS off |
| VSCP link client | Off, port 9598, `admin` / `secret` |
| MQTT | Off |
| Multicast | Off, `224.0.23.158:9598`, encryption on, heartbeat on |
| UDP | Off, `255.255.255.255:33333`, encryption on |
| Websockets | Off, port 8884, `vscp` / `secret` |
| Open box alert | Off, GPIO3 (ESP32-C3), 1250 mV no-magnet level, 100 mV threshold, alarm byte 100 |
| Encryption level (Module page) | AES-128, with the VSCP default key |
| Time server | `pool.ntp.org` |
| Time zone | `CET-1CEST,M3.5.0,M10.5.0/3` |

!> Change the default passwords before the node is on a network others can use. See [Security](security.md) for what the node protects and what you should do.

[filename](./bottom-copyright.md ':include')
