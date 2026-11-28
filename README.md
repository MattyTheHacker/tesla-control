# tesla-control

## Build

Needs ESP-IDF **v6.1.1** for the `esp32` target. Install it with the ESP-IDF Installation Manager (EIM) and pick only the **core** feature.

Open an ESP-IDF terminal (EIM creates a shortcut for it), then from the repo folder:

```sh
idf.py build
idf.py -p PORT flash monitor
```

`PORT` is the board's serial port, for example `/dev/ttyUSB0` on Linux or `COM3` on Windows. Press `Ctrl+]` to leave the monitor.

`idf.py -p PORT erase-flash flash` wipes the whole flash and reflashes the app. This deletes the device's car key, so the device must then be paired with the car again.
