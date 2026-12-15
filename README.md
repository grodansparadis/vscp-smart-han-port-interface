# vscp-smart-han-port-interface

BLE/WiFi unit to log P1 data from power meters

Still at prototype stage. 

**Live demo:** [demo.vscp.org/power.html](https://demo.vscp.org/power.html)
shows live data from a node on a real meter.

[![Live power meter demo](docs/images/demo_power.png)](https://demo.vscp.org/power.html)

**Manual:** [online](https://grodansparadis.github.io/vscp-smart-han-port-interface/), or as a
[PDF](https://github.com/grodansparadis/vscp-smart-han-port-interface/releases/download/docs-latest/vscp-smart-han-port-interface.pdf) to print. The PDF is made by
CI each time the docs change (see [docs/tools/README.md](docs/tools/README.md)).

## Building the firmware

The application source and ESP-IDF project are in [firmware/](firmware/).
Keep the repository root open in VS Code and press **Ctrl+Shift+B** to run
the default **Build firmware** task. The task uses the configured ESP-IDF setup
and limits the build to four parallel jobs.

From an ESP-IDF terminal at the repository root, run:

```sh
idf.py -C firmware -j 4 build
```

Build artifacts are written to `firmware/build/`.

## P1 meter simulator

[simulator/](simulator/) is a separate ESP-IDF project for an ESP32-C3 that
behaves like a meter's P1 port: realistic, random telegrams (Swedish HAN or
Dutch DSMR 5.0.2) with the right signal levels and CRC, to test the reader on
the bench, on an ESP32-C3 or on a PC with a USB to TTL serial adapter. See
[docs/simulator.md](docs/simulator.md) for how to use it, with schematics.

![](images/Screenshot-from-2022-10-18-22-13-59.png)

![](images/Screenshot-from-2022-10-18-22-36-40.png)

