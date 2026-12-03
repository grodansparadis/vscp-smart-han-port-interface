# VSCP link client

The node can connect to a remote VSCP server, for example the
[VSCP daemon](https://github.com/grodansparadis/vscp) on port 9598, log in
with the tcp/ip link protocol and send it every event the node produces. This
is the easiest way to get the meter readings into a VSCP system when the node
and the server are on different networks, or when you don't want the server
to connect to the node.

It is a client: the node opens the connection. It is separate from the
node's own **VSCP link server** (Configuration → VSCP Link Srv), which other
programs connect to. Both can be used at the same time.

## Setup

Open **Configuration → VSCP Link Client** (`/cfglinkcli`).

| Setting | Default | Description |
| ------- | ------- | ----------- |
| Enable | off | Connect to the server and send events |
| Server | | Host name or IPv4 address of the server |
| Port | 9598 | The server's link protocol port |
| Username | `admin` | Leave empty for a server that does not ask for a login |
| Password | `secret` | Leave the field empty to keep the stored password |
| Receive events from the server | off | Also fetch events from the server, see below |

Settings take effect when you press **Save**; the client drops its
connection and connects again with the new settings. The settings are
included in **Backup / Restore**, with the password encrypted.

The page shows whether the client is connected and how many events have been
sent and received, how many times it has connected, how many events were
dropped because the queue was full, and the last problem.

## How it works

1. Connect to the server and wait for its greeting (`+OK`).
2. Log in with `user` and `pass`.
3. Send each event with `send`, waiting for `+OK` before the next one.
4. Send `noop` after 30 seconds without traffic, so a dead connection is
   noticed.
5. If the connection fails, try again after 5 seconds, doubling the wait up
   to one minute.

Up to 20 events wait in a queue while the client is busy. Events produced
while the client is not connected are not kept, so after a reconnect the
server gets current readings, not old ones. An event being sent at the
moment the connection breaks is lost.

Events are sent in the classic form

```
head,class,type,obid,YYYY-MM-DDTHH:MM:SS,timestamp,GUID,data,...
```

for example

```
send 0,1040,14,0,2026-12-02T10:05:07,8812345,FF:FF:FF:FF:FF:FF:FF:FE:60:55:F9:AB:CD:EF:00:04,4,0,0,0,49,55,56,48
```

When the node's clock is not set, date and time stamp are left empty and the
server adds its own time.

## Receiving events

With **Receive events from the server** on, the client asks the server for
up to 16 waiting events every second (`retr 16`). They are counted as
received events on the node. The node doesn't act on received events yet,
and they are not sent on to the node's other transports, so the server's own
events cannot loop back to it.

Leave this off unless you need it: the server keeps a queue of events for
every client, and an unread queue fills up.

The client reads event lines with a date with or without a trailing `Z`, an
empty date, a nanosecond time stamp without a date (newer servers), and
numbers in decimal or `0x` hex.

## Troubleshooting

| Last problem | Check |
| ------------ | ----- |
| Cannot resolve *host* | The server name, and the DNS server under **WiFi** |
| Cannot connect to *host:port* | Is the server running and listening on that port? Is a firewall in the way? |
| No greeting from the server | The port belongs to something else than a VSCP link server |
| Login failed (user name or password) | User name and password, and that the user may log in from the node's address |
| Server refused event | The user needs the right to send events, or the server's filter rejects them |
| Connection to *host:port* lost | Network or server restart. The client reconnects by itself |

[filename](./bottom-copyright.md ':include')
