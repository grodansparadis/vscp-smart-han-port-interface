# HTTP API

The web pages get their data from these addresses. You can use them from
scripts too. All answers are JSON and are never cached.

## Readings

### GET /power.json

The latest values from the meter.

```json
{"ok":true,"seq":1734,"age":640,"uptime":1745012,"meter":"ELL5_253833635_A",
 "v":[113495.929,0.001,1787.84,11356.006,1.78,0,0,1.016,0.547,0.876,0.355,0,0,0,0,0,0,0.158,0.264,0.593,232.4,233.5,235.3,2.7,4.3,3.2]}
```

| Field | Meaning |
| ----- | ------- |
| `ok` | `true` when there are valid readings |
| `seq` | Telegram counter |
| `age` | Milliseconds since the last telegram, -1 if none |
| `uptime` | Milliseconds since the node started |
| `meter` | Meter identification |
| `v` | 26 values in the order below, `null` when not available |

| Index | OBIS | Unit | Index | OBIS | Unit |
| :---: | ---- | ---- | :---: | ---- | ---- |
| 0 | 1.8.0 | kWh | 13 | 62.7.0 | kW |
| 1 | 2.8.0 | kWh | 14 | 23.7.0 | kvar |
| 2 | 3.8.0 | kvarh | 15 | 43.7.0 | kvar |
| 3 | 4.8.0 | kvarh | 16 | 63.7.0 | kvar |
| 4 | 1.7.0 | kW | 17 | 24.7.0 | kvar |
| 5 | 2.7.0 | kW | 18 | 44.7.0 | kvar |
| 6 | 3.7.0 | kvar | 19 | 64.7.0 | kvar |
| 7 | 4.7.0 | kvar | 20 | 32.7.0 | V |
| 8 | 21.7.0 | kW | 21 | 52.7.0 | V |
| 9 | 41.7.0 | kW | 22 | 72.7.0 | V |
| 10 | 61.7.0 | kW | 23 | 31.7.0 | A |
| 11 | 22.7.0 | kW | 24 | 51.7.0 | A |
| 12 | 42.7.0 | kW | 25 | 71.7.0 | A |

### GET /power-hourly.json

Energy per hour for the last 24 hours, oldest first.

```json
{"synced":true,"now":1797084000000,"hours":[[1797001200000,0.8123,3600000,0.0,3600000]]}
```

Each hour is `[start, import kWh, import ms covered, export kWh, export ms covered]`.
Start is in milliseconds since 1970 (UTC). Less than 3600000 ms covered means
a partial hour; 0 means no data. `synced` is `false` until the clock is set,
and then `hours` is empty.

### GET /power-months.json

Energy per month for up to ten years, oldest first.

```json
{"synced":true,"y":2026,"m":12,"months":[[2026,11,720.0,0,240.0,0],[2026,12,95.4,0,0.4,0]]}
```

Each month is `[year, month, import kWh, import partial, export kWh, export partial]`.
kWh is `null` when there is no data for that direction. `y` and `m` are the
current local year and month.

## VSCP link client

### GET /linkclistatus.json

```json
{"enabled":true,"connected":true,"server":"192.168.1.10:9598","sent":120,"received":0,
 "errors":0,"connects":1,"overruns":0,"last-error":"","tls":true,"check":"fingerprint",
 "server-fingerprint":"3F:9A:…:C2"}
```

| Field | Meaning |
| ----- | ------- |
| `connected` | Logged in to the server |
| `server` | The server the client uses or tries |
| `sent`, `received` | Events since start |
| `errors` | Problems since start (connect, login, refused event, lost connection) |
| `connects` | Successful logins since start |
| `overruns` | Events dropped because the send queue was full |
| `last-error` | The latest problem, cleared on a successful login |
| `tls` | TLS is turned on |
| `check` | How the server's certificate is checked: `fingerprint`, `ca` or `none` |
| `server-fingerprint` | SHA-256 fingerprint of the server's certificate from the latest TLS handshake, also a failed one. Empty without TLS, and with the `ca` check |

## HAN P1 parser

### GET /p1status.json

```json
{"running":true,"telegrams":1734,"nocrc":0,"crc-errors":2,"overflows":0,"events":4524,
 "age":640,"header":"ELL5\\253833635_A","last-error":"","telegram":"/ELL5\\253833635_A\r\n\r\n0-0:1.0.0(…",
 "input-bytes":1220480,"input-telegrams":1734,"input-hdlc-frames":0,"stored":false,"rx-gpio":20,"baudrate":115200,
 "bits":8,"parity":"N","stopbits":1,"rx-invert":false,
 "guid":"FF:FF:FF:FF:FF:FF:FF:FE:A1:B2:C3:D4:E5:F6:00:00","items":26,"alarms":0}
```

| Field | Meaning |
| ----- | ------- |
| `telegrams` | Good telegrams since start |
| `nocrc` | Of those, telegrams without CRC (DSMR < 4) |
| `crc-errors`, `overflows` | Dropped telegrams |
| `input-hdlc-frames` | Binary HDLC frame starts (`7E Ax`) seen in the same period. Frames without telegrams mean the meter sends DLMS/COSEM instead of ASCII P1 |
| `input-bytes`, `input-telegrams` | Bytes and good telegrams since the input was last set up (start or a change of the serial settings). Bytes without telegrams usually means wrong polarity or speed |
| `rx-gpio`, `baudrate`, `bits`, `parity`, `stopbits`, `rx-invert` | Meter input settings in use |
| `repeat-gpio`, `repeat-invert` | Repeater output in use, `repeat-gpio` -1 = off |
| `repeat-bytes`, `repeat-dropped` | Bytes passed on to the repeater output, and bytes dropped because the output couldn't keep up, since the input was last set up |
| `guid` | Node GUID. Item events use it with the last byte set to the item's `guid-lsb` |
| `guid-problem` | Only present if the node GUID breaks the rules (last two bytes not `00:00`, or all zero) |
| `events` | Events sent |
| `age` | Milliseconds since the last good telegram, -1 if none |
| `stored` | `true` if a saved configuration is used, `false` for the defaults |

### GET /p1config.json

The configuration in use. See [HAN P1 parser](p1-parser.md#configuration).

### GET /p1default.json

The built in default configuration.

### POST /docfgp1

Save and use a new configuration. Send the JSON as the request body (at most
8192 bytes).

```bash
curl -u vscp:secret -X POST -H 'Content-Type: application/json' \
     --data @p1-config.json http://192.168.1.42/docfgp1
```

Answer: `{"ok":true}`, or HTTP 400 with `{"ok":false,"error":"items[3]: \"vscp-type\" is missing"}`.

### POST /docfgp1reset

Remove the saved configuration and use the built in defaults. Answer as
above.

## Power sensing

See [Power sensing](power-sensing.md).

### GET /psensestatus.json

```json
{"age":850,"rules":[{"name":"Charger L1","enable":true,"phase":"L1","measure":"current",
  "unit":"A","alarm":"over","value":17.2,
  "state":"normal","pending":"over","pending-s":4,"need-s":10,
  "over-count":2,"under-count":2,"repeats":0,"last-ago":3600,"modbus":"under: wrote 0 to holding register 100"}]}
```

| Field | Meaning |
| ----- | ------- |
| `age` | Milliseconds since the last meter reading, -1 if none |
| `measure`, `unit` | `current` (A) or `voltage` (V) |
| `alarm` | `over` or `under`: the edge that raises the alarm |
| `value` | Current in A or voltage in V, `null` if there is no valid reading |
| `state` | `normal`, or `over` / `under` (the `alarm` setting) while in alarm |
| `pending` | `over` or `under` while a limit is passed and the time is still running, else `null` |
| `pending-s`, `need-s` | Seconds the limit has been passed, and seconds needed |
| `over-count`, `under-count` | Transitions since start |
| `repeats` | Alarm events repeated in the current alarm (0 when normal) |
| `last-ago` | Seconds since the last transition, -1 if none |
| `modbus` | Result of the last Modbus write, empty if none |

### GET /psenseconfig.json

The configuration in use. See [Power sensing](power-sensing.md#configuration).

### POST /docfgpsense

Save and use a new configuration (at most 6144 bytes). Needs basic
authentication.

```bash
curl -u vscp:secret -X POST -H 'Content-Type: application/json' \
     --data @psense.json http://192.168.1.42/docfgpsense
```

Answer: `{"ok":true}`, or HTTP 400 with `{"ok":false,"error":"..."}`.

### POST /docfgpsensetest

Write one holding register or coil now, without saving anything. Needs basic
authentication. `type` is `holding` or `coil`; `multiple` (optional, default
`false`) selects functions 15/16 instead of 5/6.

```bash
curl -u vscp:secret -X POST -H 'Content-Type: application/json' \
     --data '{"host":"192.168.1.20","port":502,"unit":1,"multiple":false,"type":"holding","register":100,"value":1}' \
     http://192.168.1.42/docfgpsensetest
```

Answer as above. The error text gives the reason, for example
`Exception 2: illegal data address` or `Cannot connect to 192.168.1.20:502`.

[filename](./bottom-copyright.md ':include')
