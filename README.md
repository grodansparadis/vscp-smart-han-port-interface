# vscp-smart-han-port-interface

BLE/WiFi unit to log P1 data from power meters

Still at prototype stage. 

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

![](images/Screenshot-from-2022-10-18-22-13-59.png)

![](images/Screenshot-from-2022-10-18-22-36-40.png)

