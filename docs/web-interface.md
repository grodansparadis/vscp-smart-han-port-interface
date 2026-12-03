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
| WiFi | Primary and secondary network, static IP |
| Web interface | Port, user name and password |
| VSCP Link Srv | VSCP link protocol server (TCP, port 9598): enable, user name, password, **Use TLS**. Shows the TLS certificate fingerprint and has a **New certificate** button. See [Security](security.md#encrypting-the-link-server-tls) |
| VSCP Link Client | Connect to a remote VSCP server and send it the events. See [VSCP link client](link-client.md) |
| MQTT | Broker, topics, format, TLS |
| Multicast | VSCP multicast (port 9598), heartbeat |
| UDP | VSCP UDP (port 33333) |
| Websockets | VSCP websocket ws1/ws2 |
| Logging | Log level and where logs are sent |
| Backup / Restore | Save or load all settings as a JSON file |
| Set factory defaults | Erase all settings |

Saving Module settings updates persistent storage without restarting WiFi or
disconnecting the browser.

[filename](./bottom-copyright.md ':include')
