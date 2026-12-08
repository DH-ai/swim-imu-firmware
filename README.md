# Swim IMU Firmware

Firmware for a wrist-mounted Seeed Studio XIAO ESP32-C3 with an MPU-6050-class IMU and a FAT32 microSD card. The logger saves timestamped raw acceleration and angular-rate samples alongside estimated orientation and linear acceleration.

## Wiring

Use 3.3 V-compatible modules with a common ground. Check the actual breakout pin labels before applying power.

| Peripheral | Signal | XIAO pin |
| --- | --- | --- |
| IMU | SDA, SCL | D4, D5 |
| microSD | SCK, MISO (DO), MOSI (DI), CS | D2, D3, D10, D7 |

## Build targets

| Target | Behavior |
| --- | --- |
| `logger100` | Starts logging to microSD at boot at 100 Hz. Default build. |
| `logger50` | Starts logging to microSD at boot at 50 Hz. |
| `logger100_manual` | Logs at 100 Hz after a USB serial `START` command. |
| `logger100_sealed` | Starts at boot and saves automatically after 30 minutes of acquisition. |
| `logger100_ble` | Starts after Bluetooth calibration and a start request. Logs at 100 Hz, previews at 25 Hz, and serves saved files to a compatible client. |
| `demo50`, `demo50_c3` | Streams live 50 Hz IMU samples over USB. |

## Flash and record

Install PlatformIO Core. On a dry bench, connect the board with a USB data cable and leave the battery disconnected. Insert the formatted card with the board unpowered. Use the serial port shown by `pio device list` in place of the example path.

```sh
pio run -e logger100_manual
pio device list
pio run -e logger100_manual -t upload --upload-port /dev/cu.usbmodemXXXX
pio device monitor -e logger100_manual --port /dev/cu.usbmodemXXXX --eol CRLF
```

In the serial monitor, send `INFO` for configuration, `STATUS` to check the sensor and session, and `START` to begin recording. Once it reports `RECORDING`, leave the sensor still for about two seconds to establish the orientation reference. Send `STOP` and wait for `STOPPED` before disconnecting power and removing the card.

Copy the session BIN from the card’s `SESSIONS` directory. The decoder in [Swim IMU ML](https://github.com/DH-ai/swim-imu-ml#predict-on-a-logger-recording) converts the recording to CSV.
