# Web interface

The node has a built in web server on port 80. Open the node's address in a
browser. The default user name is `vscp` and the default password `secret`.

## Main menu

| Button | Page | What it does |
| ------ | ---- | ------------ |
| Power Meter | `/power` | Live readings and energy history. See [Power meter page](power-meter.md) |
| Configuration | `/config` | All settings, see below |
| Node Information | `/info` | System, application, event and connection information, and the node's [WiFi setup code](security.md#wifi-setup) |
| Live Logs | `/logs` | The node's log output, updated live |
| Firmware Upgrade | `/upgrade` | Upgrade from a URL or upload a firmware file |
| Restart | `/reset` | Restart the node |

## Configuration

| Page | Settings |
| ---- | -------- |
| Module | Node name, [GUID](device-functionality.md#node-guid) (must end in `00:00`), zone, subzone, security key (also used for the websocket login) and encryption level (AES-128, AES-192 or AES-256, for UDP and multicast) |
| HAN P1 Parser | Meter input, events and alarms. See [HAN P1 parser](p1-parser.md) |
| Power Sensing | Phase current limits that send VSCP events and write Modbus TCP registers. See [Power sensing](power-sensing.md) |
| WiFi | Primary and secondary network, static IP. **Power**: maximum transmit power (dBm) and radio start delay after power-up, see [Current limit and slow start](hardware.md#current-limit-and-slow-start-rev-d) |
| Web interface | Port, user name and password |
| VSCP Link Srv | VSCP link protocol server (TCP, port 9598): enable, **Send heartbeat**, user name, password, **Use TLS**. Shows the TLS certificate fingerprint and has a **New certificate** button. See [Security](security.md#encrypting-the-link-server-tls) |
| VSCP Link Client | Connect to a remote VSCP server and send it the events (and a heartbeat every minute: **Send heartbeat**). See [VSCP link client](link-client.md) |
| MQTT | Broker, topics, format, TLS, **Send heartbeat** |
| Multicast | VSCP multicast (port 9598). A heartbeat is always sent every minute when multicast is on |
| UDP | VSCP UDP (port 33333), **Send heartbeat** |
| Outgoing event filters | Separate allowlists for UDP, multicast, WS1 and WS2 |
| Websockets | VSCP websocket ws1/ws2, **Send heartbeat** |
| Open box alert | Hall sensor GPIO, no-magnet level and threshold, alarm byte, zone and subzone. Shows the present reading and box state, and can learn the no-magnet level. See [Open box alert](device-functionality.md#open-box-alert) |
| Logging | Log level and where logs are sent |
| Backup / Restore | Save or load all settings as a JSON file |
| Set factory defaults | Erase all settings |

Saving Module settings updates persistent storage without restarting WiFi or
disconnecting the browser.

## Outgoing event filters

The **Outgoing event filters** page configures independent allowlists for UDP,
multicast, WS1 and WS2. Each list can contain up to eight rules. An empty list
allows every event; otherwise, an event is sent only if it matches at least one
rule. Rules are applied to outgoing events only, before serialization or
encryption. Existing WS1 and WS2 per-client filters still apply separately:
an event must pass both the interface allowlist and the client's filter.

Each rule has a filter and mask for priority (0–7), class, type (0–65535), and
GUID (16 hexadecimal bytes). A mask bit of 1 requires the corresponding event
bit to equal the filter bit; 0 ignores that bit. For example, to allow class 10,
type 6 regardless of priority or GUID, set the class and type filters to 10 and
6, their masks to 65535, and all other masks to zero. Add another rule to allow
another class/type. A rule with all masks zero matches everything.

Multicast heartbeat events are filtered too. Their current sender constructs
them with an all-zero GUID and priority 0. Changes take effect when saved and
survive restart; they are included in configuration backups and cleared by a
factory reset. Restoring an older backup without filters leaves the current
filters unchanged.

[filename](./bottom-copyright.md ':include')
