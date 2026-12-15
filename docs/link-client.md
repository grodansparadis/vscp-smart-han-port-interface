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
| Use TLS | off | Encrypt the connection. The server must use TLS on this port |
| Check the server's certificate | Fingerprint | **Fingerprint**, **Signed by a public certificate authority** or **Don't check**, see [TLS](#tls) |
| Server certificate fingerprint | | SHA-256 fingerprint of the server's certificate, 64 hex digits, with or without `:` |

Settings take effect when you press **Save**; the client drops its
connection and connects again with the new settings. The settings are
included in **Backup / Restore**, with the password encrypted.

The page shows whether the client is connected and how many events have been
sent and received, how many times it has connected, how many events were
dropped because the queue was full, and the last problem.

## TLS

Without TLS the password and every event travel as plain text. With **Use
TLS** on, the client starts TLS right after connecting, before the greeting,
in the same way as `openssl s_client` does. It works with any server that
speaks the link protocol over TLS, for example another node with TLS on
under VSCP Link Srv.

How the node knows it reached the right server:

- **Fingerprint** (default): the server's certificate must have the saved
  SHA-256 fingerprint. Dates, names and who signed it don't matter, so it
  works with self-signed certificates. Leave the fingerprint empty at first:
  the node connects, shows the server's fingerprint under the status and
  refuses to log in. Check it against the server (see
  [Security](security.md#encrypting-the-link-client-tls)), press **Use this
  fingerprint** and **Save**.
- **Signed by a public certificate authority**: the certificate must be
  valid, signed by one of the well-known authorities built into the
  firmware, and issued for the server name you gave. Use a host name, not an
  IP address. The firmware has the common authorities (the ESP-IDF "common
  CA" list: Let's Encrypt, DigiCert, Sectigo, GlobalSign and the others
  that sign most sites), not every one there is. If the server's authority
  is not among them, use **Fingerprint**.
- **Don't check**: encrypted, but not safe against someone pretending to be
  the server. The fingerprint is still shown.

The status shows "(TLS)" while connected with TLS, and the
`linkclistatus.json` status adds `tls`, `check` (`fingerprint`, `ca` or
`none`) and `server-fingerprint`.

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
| TLS handshake failed | The server doesn't use TLS on this port, or TLS is off on the server |
| TLS: no fingerprint set | Expected the first time: check the fingerprint shown and save it |
| TLS: the server's fingerprint doesn't match | The server has a new certificate, or something is in between. Check before saving the new one |
| TLS: certificate not accepted | With the public-authority check: the certificate is self-signed, expired, or for another name |

[filename](./bottom-copyright.md ':include')
