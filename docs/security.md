# Security

This page explains, without assuming any security knowledge, what the node
protects, what it doesn't, and what you should do. If you only read one
part, read [the checklist](#the-checklist).

## Why it matters

The node knows more about your home than it may seem:

- **Your electricity use shows your daily life.** From the readings, someone
  can tell when you are at home, when you sleep and when you are away on
  holiday.
- **The node can switch things.** With [power sensing](power-sensing.md) and
  [load shedding](examples.md#turning-off-loads-when-the-site-draws-too-much)
  it can turn off a water heater or an EV charger.
- **It holds secrets:** your WiFi password, its own passwords and the
  security key used to encrypt its messages.

The node **can't change anything in the electricity meter**. The meter's
HAN/P1 port only sends readings; the node can't talk back to it.

## The checklist

1. **Change the default passwords.** All logins start as `vscp` / `secret`
   (the link client as `admin` / `secret`). Everybody can look these up.
   Change them under **Configuration → Web interface**, **VSCP Link Srv**
   and **Websockets**.
2. **Set your own security key** under **Configuration → Module**. The
   default key is the same in every VSCP device in the world, so it protects
   nothing. See [Making a key](#making-a-key).
3. **Keep the node on your home network**, and don't make it reachable from
   the internet. Don't forward router ports to it. If your router has a
   separate network for smart-home devices (often called a *guest* or *IoT*
   network), put the node there.
4. **Write down the node's WiFi setup code** and keep it with the node. See
   [WiFi setup](#wifi-setup).
5. **Keep the backup file private.** It contains your passwords and key,
   only lightly hidden. See [Backup file](#backup-file).
6. **Use MQTT with TLS** if the MQTT broker isn't on your home network.
7. **Turn on TLS for the VSCP link server** if your client supports it. See
   [Encrypting the link server](#encrypting-the-link-server-tls). Do the
   same for the **link client** if you use it, see
   [Encrypting the link client](#encrypting-the-link-client-tls).
8. **Turn on HMAC for UDP and multicast** once your receivers support it.
   See [Authenticated UDP and multicast](#authenticated-udp-and-multicast-hmac).
9. **Keep the node where strangers can't take it.** See
   [If someone has the node in their hands](#if-someone-has-the-node-in-their-hands).

## A few words explained

| Word | Meaning |
| ---- | ------- |
| **Password** | Proves that *you* may log in. It doesn't hide anything that is sent afterwards |
| **Encryption** | Scrambles a message so that only someone with the right key can read it. Like a letter in a locked box |
| **Key** | The secret that locks and unlocks. Everybody who should read the messages needs the same key. Anyone who has it can read *and* send |
| **AES-128, AES-192, AES-256** | The lock used. The number is the key length in bits (16, 24 or 32 bytes). All three are considered strong today; a longer key gives more margin for the future |
| **Plain text** | Not encrypted. Anyone who can listen on the network can read it |
| **TLS** | The encryption used by `https://` web sites. Here it is available for MQTT, the VSCP link server and the VSCP link client |
| **HMAC** | A seal on a message, made with a second key. A receiver with that key can tell whether the message really comes from someone who has the key and wasn't changed on the way |
| **Certificate** and **fingerprint** | With TLS, the node shows a certificate: its ID card. The fingerprint is a short checksum of it. If the fingerprint your program shows matches the one on the node's web page, you are talking to your node and not to an impostor |

## What is protected, and what isn't

[![Which connections are hidden from others on your network](images/security-overview.svg)](images/security-overview.svg ':ignore :target=_blank')

"Readable" below means: **another device on the same network** (a hacked
smart TV, a guest's phone, someone on your WiFi) could read it by listening.
Someone on the internet can't, as long as the node is not reachable from
the internet.

| Connection | Login | Can others on the network read it? | What to do |
| ---------- | ----- | ---------------------------------- | ---------- |
| **Web pages** (`http://`, port 80) | User name and password | **Yes**, including the password, since the pages are not `https://` | Change the password. Only use the web pages on a network you trust |
| **VSCP link server** (port 9598) | User name and password | **Yes**, including the password, unless TLS is turned on | Change the password. Turn on TLS |
| **VSCP link client** | Password to the remote server | **Yes**, including the password, unless TLS is turned on | Turn on [TLS](#encrypting-the-link-client-tls) |
| **MQTT** | The broker's user name and password | **Yes**, unless TLS is set up | Turn on TLS for brokers outside your home |
| **UDP and multicast** | None. Receivers that have the key ignore messages that don't decrypt with it. With [HMAC](#authenticated-udp-and-multicast-hmac) on, changed or forged messages are refused | **No**, encrypted with the key (on by default). The heartbeat ("I am here", node GUID, zone and subzone) is always sent unencrypted | Set your own key; give it only to your own receivers. Turn on HMAC |
| **Websockets** | User name and password, sent encrypted with the key | The login: **no**. Events: only if the client sends encrypted frames (ws1 binary) | Change the password and the key |
| **Firmware upgrade** on the web page | The web password | Yes | Only upgrade on a network you trust |

## How the encryption works

Think of every UDP or multicast message as **a letter in a locked box**:

- **Everybody in the family has a copy of the same key.** The node and every
  receiver you set up get the key. They can open each other's boxes and
  lock new ones.
- **Each box looks different**, even when the letter inside is the same.
  The node adds a fresh random value (called the *IV*) to every message, so
  a listener can't even tell that two messages say the same thing.
- **A box locked with the wrong key doesn't open.** Receivers ignore it. So
  someone without the key can't send a fake "turn off the water heater".

What the locked box **doesn't** do:

- **It doesn't stop someone re-sending an old box.** A listener could
  record a real "turn off" message and send the same box again later. The
  receiver opens it fine, because it really was locked with your key.
- **One key for everyone.** If one receiver is stolen or hacked, the key in
  it opens all boxes. Then change the key on all devices.
- **It doesn't hide that the node is talking**, how often, or to which
  address.

In practice: encryption keeps neighbours and other devices on your network
from reading your consumption or faking commands. It is not meant for a
network you don't trust.

## Authenticated UDP and multicast (HMAC)

Encryption alone has a gap: a box can be *changed* without being opened. A
listener who flips bits in a recorded message produces a box that opens to
garbage, or, with some luck, to a slightly different message. The receiver
only notices if the result happens to fail the checksum inside.

**Authenticate (HMAC)** on the **UDP** and **Multicast** pages closes that
gap. Each message also gets a seal, made with a second key, the **HMAC key**:

- **A changed or forged message is refused** before it is even opened. Only
  someone with both keys can make a message the receiver accepts.
- **The two keys are different.** The HMAC key is 32 random bytes, made by
  the node on its first start. It is shown on **Configuration → Module**,
  where you can also set your own (64 hex digits, for example from
  `openssl rand -hex 32`). The page refuses an HMAC key that is the same as
  the security key.
- **Messages are always encrypted** with HMAC on, except the heartbeat: it is
  always sent unencrypted, so other devices can find the node. Receivers that
  require HMAC ignore it.
- **Only sealed messages are accepted** with HMAC on. Without HMAC, the node
  still accepts sealed messages from senders that have its keys.

Receivers need both keys, and must understand the sealed format: a newer
VSCP daemon, other VSCP devices that support it, or the
[example receiver](examples.md#_3-receivers) with `HMAC_KEY` set. Turn HMAC
on when all your receivers can handle it: older receivers ignore sealed
messages.

What HMAC **doesn't** change: an old message can still be **replayed**. The
seal proves who made it and that it is unchanged, not when. Receivers should
still act on a state ("off until told otherwise") rather than on a single
message.

The sealed format is the VSCP *authenticated frame* (packet version 1):
`0x55`, a 16-bit word with version 1 and the length, the type byte, the
AES-CBC encrypted frame, the 16-byte IV, and a 16-byte tag. The tag is the
first half of HMAC-SHA-256 over everything before it, with the HMAC key.

## Making a key

The security key is set under **Configuration → Module**, together with the
**Encryption level**. The key is written as hex digits (0–9 and A–F):

| Encryption level | Key | Hex digits |
| ---------------- | --- | :--------: |
| AES-128 (default) | 16 bytes | 32 |
| AES-192 | 24 bytes | 48 |
| AES-256 | 32 bytes | 64 |

The page refuses a key that doesn't match the level.

**Make the key with a random generator**, not by typing something you
invent. People are bad at random. On a computer with Python:

```bash
python3 -c "import secrets; print(secrets.token_hex(16))"   # AES-128
python3 -c "import secrets; print(secrets.token_hex(32))"   # AES-256
```

or with OpenSSL: `openssl rand -hex 16` (or `24`, `32`).

Then:

1. Paste the key on the node's Module page, choose the level and save.
2. Put the same key in every receiver: other VSCP devices, the VSCP daemon,
   your scripts (for example `KEY` in the
   [load shedding receiver](examples.md#_3-receivers)).
3. Keep a copy somewhere safe, such as a password manager.

When you change the key, receivers with the old key stop understanding the
node until you change them too.

## WiFi setup

On its first start, before it has WiFi settings, the node waits for the
*ESP BLE Prov* app over Bluetooth (see [Getting started](getting-started.md#connect-to-wifi)).
The app asks for the node's **setup code** (the app calls it *proof of
possession*). Without the code, the app can't talk to the node.

- **Every node has its own code**: eight letters and digits, made by the
  node's random number generator the first time it starts, for example
  `K7MXQ2PA`. It never changes, also not with factory defaults. Only erasing
  the whole flash makes a new one.
- **Where to find it:** it is printed in the serial log while the node waits
  for setup (together with a QR code for the app), and shown on the web
  interface's **Node Information** page once the node is on your network.
- **Write it on a label on the node.** You need it again if the node ever
  has to be set up for a new WiFi network.

Someone within Bluetooth range who doesn't know the code can't set up the
node. Setup is only possible while the node has no WiFi settings.

## Encrypting the link server (TLS)

The VSCP link server (port 9598) sends everything as plain text, including
the login. Turn on **Use TLS** under **Configuration → VSCP Link Srv** to
encrypt the connection, in the same way as an `https://` web site.

- **The node makes its own certificate** the first time it is needed. It is
  *self-signed*: no company has vouched for it, so your program will warn
  that it can't check it. That is expected.
- **Check the fingerprint once.** The VSCP Link Srv page shows the
  certificate's fingerprint, a long row of hex pairs. The first time your
  program connects, compare the fingerprint it shows with the one on the
  page. If they match, tell the program to trust it. If they don't, someone
  may be in between: don't log in.
- **Clients must use TLS too.** With TLS on, a plain-text client (such as
  `telnet`) can't connect any more. To test by hand:

  ```bash
  openssl s_client -connect 192.168.1.42:9598 -quiet
  ```

  To show the fingerprint, to compare with the node's page:

  ```bash
  openssl s_client -connect 192.168.1.42:9598 </dev/null 2>/dev/null \
    | openssl x509 -noout -fingerprint -sha256
  ```
- **New certificate** on the same page makes a new one, for example if a
  copy of the node's flash may have leaked. Programs that trusted the old
  fingerprint must be shown the new one.

TLS is **off by default**, so clients that don't support it keep working.
Factory defaults turn it off again but keep the certificate.

## Encrypting the link client (TLS)

The [VSCP link client](link-client.md) connects from the node to a remote
VSCP server and logs in. Without TLS the password and every event can be
read on the way. Turn on **Use TLS** under **Configuration → VSCP Link
Client**. The server must use TLS on the port you give.

Then choose how the node checks that it is talking to your server:

| Check | When to use it |
| ----- | -------------- |
| **Fingerprint** (default) | The server has its own (self-signed) certificate, as a VSCP daemon or another node usually has. The node connects only if the certificate's fingerprint is the one saved |
| **Signed by a public certificate authority** | The server has a certificate from a public authority such as Let's Encrypt, and you give its name (not an IP address) as the server |
| **Don't check** | Only for a test. The connection is encrypted, but anyone in between can pretend to be the server and get the password |

**Setting the fingerprint.** Turn on TLS with the fingerprint check and
leave the fingerprint empty. The node connects, shows the server's
fingerprint on the page and refuses to log in. Compare it with the server's
own fingerprint, for example

```bash
openssl x509 -in server.crt -noout -fingerprint -sha256
```

on the server, or the fingerprint shown on another node's VSCP Link Srv
page. If they match, press **Use this fingerprint** and **Save**. If the
server later gets a new certificate, the node stops connecting until you
save the new fingerprint.

## Backup file

**Configuration → Backup** saves all settings in a file. The passwords, the
security key and the MQTT certificates in it are scrambled, so they can't
be read at a glance. But the scrambling is the same in every node and is
described in the public source code, so **anyone with the file can recover
them**. Treat the file like a list of your passwords: don't email it or put
it in a shared folder.

## If someone has the node in their hands

The node's memory is not encrypted, and the firmware is not locked to
signed versions. Someone who takes the node, or opens it, can read the WiFi
password, the node's passwords and the security key, or put other firmware
on it. Mount it where strangers can't reach it, which next to the electricity
meter usually means inside your home.

If a node is lost or stolen, change your WiFi password and the security key
on your other devices.

## Known weak spots

What the node does **not** protect against today, in order of how much it
matters for most homes. The [checklist](#the-checklist) works around most of
them.

| Weak spot | What it means | What you can do |
| --------- | ------------- | --------------- |
| **The web pages are not encrypted** (`http://`, not `https://`) | Another device on your network can read the pages, the settings you save, and the web password as you log in. The pages also show other passwords and the security key in the forms | Use the web pages only on a network you trust. Use a password you don't use anywhere else |
| **The link server is plain text unless TLS is on** | Without TLS, the login and all events can be read on the network | Turn on [TLS](#encrypting-the-link-server-tls) |
| **The link client is plain text unless TLS is on** | Without TLS, the password to the remote server and all events can be read on the way | Turn on [TLS](#encrypting-the-link-client-tls) with the fingerprint check |
| **UDP and multicast messages can be changed unless HMAC is on** | Without HMAC, a changed message is only noticed if it fails the checksum inside | Turn on [HMAC](#authenticated-udp-and-multicast-hmac) |
| **UDP and multicast messages can be replayed** | Someone who records an encrypted message can send the same message again later, also with HMAC on. Receivers accept it | Make receivers act on a state ("off until told otherwise") rather than on a single message. See [How the encryption works](#how-the-encryption-works) |
| **One shared key** | Every device that has the key can read and send. A stolen receiver gives away the key | Change the key on all devices if one is lost |
| **The node doesn't require encryption on messages it receives over UDP** | The node accepts unencrypted VSCP events sent to its UDP port. Today it only counts them and doesn't act on them, so no harm is done | Leave UDP off if you don't need it |
| **The backup file only scrambles secrets** | Anyone with the file can recover the passwords and the key | Keep the file private. See [Backup file](#backup-file) |
| **The flash is not encrypted, and the firmware is not signed** | Someone holding the node can read all its secrets, or load other firmware | Mount the node where strangers can't reach it. See [below](#if-someone-has-the-node-in-their-hands) |
| **The setup code is in the serial log** | Someone who can connect a cable to the node can read it | The same as above: keep the node out of reach |
| **No limit on login attempts** | A program could try many passwords quickly | Use a long password |
| **The "OTA URL" upgrade field does nothing yet** | Upgrading from a URL is not implemented; only file upload on the Upgrade page works | Upgrade by uploading the file |

## If you suspect a problem

1. Change the node's passwords and the security key, and the key on all
   receivers.
2. Change the WiFi password if the node or a backup file may have been
   copied.
3. **Configuration → Set factory defaults** erases the node's settings,
   including passwords and key, but keeps its WiFi settings, the WiFi setup
   code and the link server certificate. Make a
   [new certificate](#encrypting-the-link-server-tls) on the VSCP Link Srv
   page. To remove everything, erase the flash with `idf.py erase-flash` and
   flash the firmware again: the node then makes a new setup code.

[filename](./bottom-copyright.md ':include')
