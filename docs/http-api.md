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
 "errors":0,"connects":1,"overruns":0,"last-error":""}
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

## HAN P1 parser

### GET /p1status.json

```json
{"running":true,"telegrams":1734,"nocrc":0,"crc-errors":2,"overflows":0,"events":4524,
 "age":640,"header":"ELL5\\253833635_A","last-error":"","telegram":"/ELL5\\253833635_A\r\n\r\n0-0:1.0.0(…",
 "stored":false,"rx-gpio":20,"baudrate":115200,"items":26,"alarms":0}
```

| Field | Meaning |
| ----- | ------- |
| `telegrams` | Good telegrams since start |
| `nocrc` | Of those, telegrams without CRC (DSMR < 4) |
| `crc-errors`, `overflows` | Dropped telegrams |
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
