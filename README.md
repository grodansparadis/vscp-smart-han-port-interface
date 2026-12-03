# vscp-smart-han-port-interface

BLE/WiFi unit to log P1 data from power meters

Still at prototype stage. 

The root BLE application supports classic ESP32 without internal temperature
updates: ESP-IDF's temperature-sensor driver is unavailable on that chip.
Initialization and periodic temperature updates are enabled only on targets
with `SOC_TEMP_SENSOR_SUPPORTED`, such as ESP32-C3.

![](images/Screenshot-from-2022-10-18-22-13-59.png)

![](images/Screenshot-from-2022-10-18-22-36-40.png)

