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

The host tests check the CAN decoding, the command mapping and the serial console's commands without a board. They use ESP-IDF's `linux` target, so they run on Linux or macOS but not Windows. CI runs them on every pull request. From the repo folder:

```sh
idf.py -C test/host --preview set-target linux
idf.py -C test/host build
test/host/build/tesla_control_host_test.elf
```

## Car settings

Copy `main/vehicle_config.example.h` to `main/vehicle_config.h` and put your car's VIN in it. Git ignores that file, so the VIN stays out of the repo.

The first time the device connects to the car, it asks to be paired. Tap your key card on the centre console to approve it.

## Serial console

For bench testing, the firmware can include a command line on the board's **UART** USB port. It shows the car state and can send every car command, **including unlock**, to anyone with a cable, so it is off by default. Turn it on in `idf.py menuconfig` under **tesla-control → Serial console for bench testing**. Turn it off again before using the device for real, and don't commit `sdkconfig` with it on.

Open it with `idf.py -p PORT monitor`, then press Enter for the `tesla>` prompt. Type `help` for the full list.

| Command | What it does |
| --- | --- |
| `state` | Show the car state |
| `lock`, `unlock` | Lock or unlock |
| `trunk`, `frunk` | Open the boot or the frunk |
| `charge-port open\|close` | Open or close the charge port |
| `windows vent\|close` | Vent or close the windows |
| `climate on\|off`, `defrost on\|off`, `wheel-heat on\|off` | Climate controls |
| `temp 21.5` | Set the cabin temperature, 15.0 to 28.0 C |
| `seat-heat 0-3` | Set the driver's seat heater level |
| `play`, `next`, `prev`, `volume up\|down` | Media controls |
| `can-ids [seconds]` | List every CAN ID seen (default 5 s), with its frame count, rate and last frame |
| `can-watch [-t seconds] <id>...` | Show a frame from each CAN ID (hex, up to 8) whenever its data changes (default 30 s). Press Enter to stop early |

Car commands are only sent while the BLE link is up. The result of each one appears in the log.

### Checking CAN signals

Several CAN signals in `components/vehicle_can/vehicle_can_decode.c` are unconfirmed on newer cars. To check one, run `can-ids` with the car awake to see which IDs your car sends. Then `can-watch` the ID while you change what it should carry, such as `can-watch 2F3` while turning the temperature up and down. The CAN reading stays listen-only throughout.

## Resetting

`idf.py -p PORT erase-flash flash` wipes the whole flash and reflashes the app. This deletes the device's car key, so the device must then be paired with the car again.
