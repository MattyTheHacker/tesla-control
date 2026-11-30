# tesla-control

## Build

Needs ESP-IDF **v6.1.1** for the `esp32s3` target. Install it with the ESP-IDF Installation Manager (EIM) and pick only the **core** feature.

Open an ESP-IDF terminal (EIM creates a shortcut for it), then from the repo folder:

```sh
idf.py build
idf.py -p PORT flash monitor
```

`PORT` is the board's serial port, for example `/dev/ttyUSB0` on Linux or `COM3` on Windows. Press `Ctrl+]` to leave the monitor.

## Tests

The host tests check the CAN decoding and the command mapping without a board. They use ESP-IDF's `linux` target, so they run on Linux or macOS but not Windows. CI runs them on every pull request. From the repo folder:

```sh
idf.py -C test/host --preview set-target linux
idf.py -C test/host build
test/host/build/tesla_control_host_test.elf
```

## Car settings

Copy `main/vehicle_config.example.h` to `main/vehicle_config.h` and put your car's VIN in it. Git ignores that file, so the VIN stays out of the repo.

The first time the device connects to the car, it asks to be paired. Tap your key card on the centre console to approve it.

## Resetting

`idf.py -p PORT erase-flash flash` wipes the whole flash and reflashes the app. This deletes the device's car key, so the device must then be paired with the car again.
