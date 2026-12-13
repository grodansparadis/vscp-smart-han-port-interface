# Getting started

## What you need

- A HAN port interface board (see [Hardware](hardware.md))
- An RJ12 cable to the meter's HAN/P1 port
- The HAN port enabled on the meter. In Sweden you usually ask the grid
  company (for example through their web portal) to activate it.
- A 2.4 GHz WiFi network

## Build the firmware

The firmware is in the `firmware` folder and is built with
[ESP-IDF](https://docs.espressif.com/projects/esp-idf/) 6.

```bash
cd firmware
idf.py set-target esp32c3
idf.py build
```

Flash it and watch the log output:

```bash
idf.py -p /dev/ttyUSB0 flash monitor
```

Press `Ctrl-]` to leave the monitor.

### Building with VS Code

If you build with the
[ESP-IDF VS Code extension](https://marketplace.visualstudio.com/items?itemName=espressif.esp-idf-extension)
and open the multi-root workspace file
(`vscp-smart-han-port-interface.code-workspace`), note that the extension
targets the *first* workspace folder by default. That is the repository
root, which has no `CMakeLists.txt`, so the build fails with:

```
CMake Error: The source directory ".../vscp-smart-han-port-interface" does not appear to contain CMakeLists.txt.
```

Run **ESP-IDF: Pick a Workspace Folder** from the Command Palette
(`Ctrl+Shift+P`) and select **firmware** before building. The selection is
per-window, so repeat it if the build targets the repository root again in
a new window.

## Connect to WiFi

On first start the node has no WiFi credentials and starts provisioning
over Bluetooth LE (or a SoftAP, depending on the build configuration).
Use Espressif's *ESP BLE Prov* app (Android or iOS) to give the node your
network name and password. The app asks for the node's setup code, which
is printed in the log together with a QR code for the app:

```
W (1234) main: WiFi setup code (proof of possession): K7MXQ2PA
```

Every node has its own code. Write it on a label on the node: you need it
again to move the node to another WiFi network (see [Security](security.md#wifi-setup)).

When the node has joined the network, its address is printed in the log:

```
Connected with IP Address:192.168.1.42
```

## Open the web interface

Browse to the node's address, for example `http://192.168.1.42`. The default
user name is `vscp` and the default password is `secret`.

!> Change the password under **Configuration → Web interface** before you
connect the node to a network others can use.

## Connect the meter

1. Plug the RJ12 cable into the meter's HAN port and into the board.
2. Open **Configuration → HAN P1 Parser**. Within a few seconds
   **Telegrams** should start counting and **Last telegram** should show
   *now*.
3. Open **Power Meter** from the main menu to see the readings.

If no telegrams arrive, see [Troubleshooting](p1-parser.md#troubleshooting).

## Send events to your system

Measurement events are sent on every transport that is enabled. To get the
readings in an MQTT broker, enable MQTT under **Configuration → MQTT** and set
the broker address. See [VSCP events](vscp-events.md) for what is sent.

[filename](./bottom-copyright.md ':include')
