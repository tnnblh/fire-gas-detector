# Smart Fire & Gas Detection System (ESP32-C3 + ESP RainMaker)

OBE/IBM 5043 Advanced Embedded Systems – Project (Sep 2026)

Web report: https://tnnblh.github.io/fire-gas-detector/  
Demo video: https://www.youtube.com/shorts/z_J_2iwjT9Q  
Wokwi simulation: https://wokwi.com/projects/483186144195150849

A smoke / gas / heat detector built on a **Seeed XIAO ESP32-C3**. The MQ-2
watches for smoke and gas, the DHT22 watches for heat. Readings and a
**SAFE / SMOKE-GAS / HIGH HEAT / FIRE** status show on the OLED and in the
**ESP RainMaker** app. Smoke switches the exhaust fan on by itself, and
smoke + heat together is treated as a **FIRE** alert.

## Features

| Feature | How |
|---|---|
| Live readings in the RainMaker app | Gas level (0–500), temperature, humidity, status text |
| Remote control | Exhaust fan on/off, alarm on/off, gas limit and heat limit sliders |
| Push notifications | *"Warning! Smoke/Gas Detected: level 357/500. Exhaust fan ON"*, *"FIRE ALERT! … Get out now!"* |
| Voice control | "Alexa, turn on the exhaust fan" · "Hey Google, what's the temperature?" · "Alexa, turn on Emergency" (SOS push) |
| Auto exhaust fan | Turns on with smoke/gas, turns itself off once it clears (unless you switched it on) |
| FIRE logic | Smoke **and** heat together -> 4 s buzzer (even if muted) + push that skips the cooldown |
| OTA updates | Upload a new `.bin` in the RainMaker dashboard (e.g. to change the sensor sensitivity) |
| Dashboard | Espressif Insights – logs, crashes, heap, Wi-Fi signal |
| Auto recovery | Reconnects by itself after a power cut or router reboot (event-driven, back-off 1 -> 30 s) |
| Re-handshake button | Short press = reconnect Wi-Fi, hold 5 s = forget Wi-Fi and set up a new one |

## Hardware (XIAO ESP32-C3)

| Part | XIAO pin | GPIO |
|---|---|---|
| MQ-2 AO (through 10k/20k divider, VCC on 5V) | D2 | 4 |
| DHT22 data (10k pull-up to 3V3) | D10 | 10 |
| OLED SSD1306 SDA / SCL | D4 / D5 | 6 / 7 |
| Exhaust fan LED (or relay) + 330 Ω | D1 | 3 |
| Alarm LED (red) + 330 Ω | D3 | 5 |
| Active buzzer (via 2N2222) | D6 | 21 |
| Wi-Fi re-handshake button | D7 | 20 |
| Local fan toggle | BOOT button | 9 |

## Firmware layout

```
main/
├── main.c           start-up: NVS, RTOS objects, Wi-Fi, RainMaker, Insights
├── app_config.h     limits, timings, priorities, shared types
├── sensors.c        Task 1 – MQ-2 every 1 s, DHT22 every 2 s, threshold + FIRE logic
├── cloud.c          Task 2 cloud · Task 3 alerts + auto fan · Task 4 voice/app · Task 5 OTA
├── connectivity.c   Wi-Fi recovery task + buttons
└── ui.c             OLED display task, buzzer, LEDs
components/
├── board/           pin map + GPIO helpers
├── dht22/           DHT22 driver
└── oled/            SSD1306 text driver
```

### FreeRTOS tasks

| Task | Prio | Waits on | Job |
|---|---|---|---|
| `wifi_recovery` | 6 | event group | reconnect with back-off, re-handshake, re-provision |
| `buttons` | 6 | task notification from ISR | short / long press |
| `control` (Task 4) | 5 | `g_ctrl_q` | fan, alarm, limits, SOS from app / voice / BOOT |
| `notify` (Task 3) | 5 | `g_alert_q` | buzzer, red LED, auto fan, push alerts |
| `sensor` (Task 1) | 4 | `vTaskDelayUntil` 1 s | read MQ-2 / DHT22, detect limit crossings |
| `cloud` (Task 2) | 3 | `g_sample_q` + `EVT_CLOUD_UP` | report to RainMaker every 5 s |
| `ota` (Task 5) | 3 | `g_ota_q` | OTA progress on the OLED |
| `display` | 2 | task notification / 1 s | redraw OLED |

Shared state (`g_state`) is protected by `g_state_mutex`. No task uses a
blocking delay to wait for something.

## Folder layout

This folder **is** the ESP-IDF project – open this folder itself in VS Code.

| Item | What it is |
|---|---|
| `main/` | Firmware source, `main/main.c` is the entry point |
| `components/` | Board pin map, DHT22 and OLED drivers |
| `prebuilt_binaries/` | Already-compiled firmware – flash it without building |
| `wokwi_simulation/` | `sketch.ino` + `diagram.json` (breadboard layout) for wokwi.com |
| `.vscode/settings.json` | Sets the ESP-IDF extension target to ESP32-C3 |

Tested: compiles with **ESP-IDF v5.3.2 and v6.0.2** for **esp32c3** with no errors.

## Build and flash in VS Code (ESP-IDF extension)

1. **File -> Open Folder…** -> choose **this folder** (the one with `CMakeLists.txt`).
2. Status bar: set the target to **esp32c3** (already set by `.vscode/settings.json` and `sdkconfig.defaults`).
3. Click **Build**, then **Flash** (UART), then **Monitor**.

The first build needs internet: the RainMaker components are downloaded automatically.
If an old `build` folder or `sdkconfig` from another ESP-IDF version exists, delete both and build again.

Terminal instead:

```bash
idf.py set-target esp32c3
idf.py build
idf.py -p PORT flash monitor
```

## Flash the prebuilt firmware (no build needed)

```bash
pip install esptool
cd prebuilt_binaries
esptool.py --chip esp32c3 -p PORT -b 460800 write_flash 0x0 fire_gas_detector_merged.bin
```

PORT on a Mac looks like `/dev/cu.usbmodem1101` (`ls /dev/cu.usb*`), on Windows like `COM5`.
If the board isn't detected: hold **BOOT**, tap **RESET**, release **BOOT**.
For RainMaker OTA, upload `fire_gas_detector.bin` (not the merged one) in the RainMaker dashboard.

## Wokwi simulation

wokwi.com -> New Project -> **ESP32-C3** -> paste `wokwi_simulation/sketch.ino` and `diagram.json` -> Start.
Type `status`, `fan on`, `ota` … in the serial monitor.
