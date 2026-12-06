## Features

- **1–6 configurable relay channels** (per-channel or global Active LOW / Active HIGH, custom names, manual ON/OFF override).
- **8 schedules per relay** with second-level precision (`HH:MM:SS`), weekday filter, day-of-month filter, month filter, overnight spans, and Always-ON (`start == stop`).
- **Triple time sync:** Automatic NTP with fallback servers, optional DS3231 I2C RTC module (`0x68`), and manual browser time sync (64-bit epoch support past year 2038).
- **Resilient storage:** LittleFS atomic writes with `.bak` auto-recovery and CRC32 validation on system configuration.
- **MQTT integration:** Real-time state reporting (retained JSON), LWT availability, and `ON` / `OFF` / `AUTO` commands.
- **Offline AP mode:** Captive portal SoftAP remains available even when Wi-Fi Station is disabled or disconnected.

---

## Default Pinout (NodeMCU / ESP-12E)

| Function | GPIO | Board Pin | Notes |
| --- | --- | --- | --- |
| Relay 1 | GPIO16 | D0 | Active LOW (default) |
| Relay 2 | GPIO14 | D5 | Active LOW (default) |
| Relay 3 | GPIO12 | D6 | Active LOW (default) |
| Relay 4 | GPIO13 | D7 | Active LOW (default) |
| Relay 5 | GPIO3 | RX | Reclaimed (`Serial` disabled) |
| Relay 6 | GPIO1 | TX | Reclaimed (`Serial` disabled) |
| DS3231 SDA *(optional)* | GPIO4 | D2 | I2C `0x68` |
| DS3231 SCL *(optional)* | GPIO5 | D1 | I2C `0x68` |
| Status LED | GPIO2 | D4 | Onboard LED (Active LOW) |
| Factory Reset Button | GPIO0 | D3 / FLASH | Hold **5 seconds** (`INPUT_PULLUP`) |

> **Tip:** Disconnect relays wired to **GPIO1 (TX)** and **GPIO3 (RX)** while flashing over USB-UART if they interfere with upload.

---

## Building & Flashing

1. Install the **ESP8266 Board Package** in Arduino IDE or `arduino-cli`.
2. Install these libraries via Library Manager:
   - **ArduinoJson** (v6.x)
   - **NTPClient**
   - **RTClib** (Adafruit)
   - **PubSubClient**
3. Select your ESP8266 board and choose a **Flash Size** option that includes **LittleFS** (e.g. `4MB (FS:1MB OTA:~1019KB)`).
4. Open the `.ino` file (`mqtt_relay_fixed.ino` / `ESP8266-MQTT.ino`) and upload.

---

## Quick Start

1. Power on the ESP8266 and connect to its Wi-Fi Access Point:
   - **SSID:** `ESP8266_6CH_Timer_Switch`
   - **Password:** `12345678`
2. Open **`http://192.168.4.1`** in your browser (or follow the captive portal prompt).
3. Go to **`/wifi`**, scan or enter your router's SSID and password, and click **Save & Connect**.
4. Once connected to your LAN, access the device via its router-assigned IP or **`http://esp8266relay.local`** (customizable on `/system`).
5. Go to **`/ntp`** to set your GMT offset in seconds (default `28800` = UTC+8), DST offset, NTP server, and auto-sync interval (`1–24` hours), or click **Sync Browser** when offline.
6. Go to **`/ap`** to change the default AP password.

> **Password fields (`/wifi`, `/ap`, `/mqtt`):** Leaving a password box blank **keeps** the currently saved password. Tick **Clear saved password** to explicitly remove it.

---

## Web Interface Pages

| Path | Description |
| --- | --- |
| `/` | Relay control (manual ON/OFF/AUTO), inline rename, and 8-slot schedules |
| `/wifi` | Wi-Fi Station credentials, network scan, and Station ON/OFF toggle |
| `/ntp` | NTP server, GMT/DST offset, sync interval, manual NTP & browser sync |
| `/ap` | SoftAP SSID, password, Wi-Fi channel (`1–13`), and hidden SSID toggle |
| `/pins` | Add/remove relays (1–6), reassign GPIOs, per-relay logic, reset defaults |
| `/system` | IP/RSSI/heap/uptime/RTC info, mDNS hostname, Wi-Fi reconnect, factory reset |
| `/mqtt` | MQTT broker settings, credentials, base topic, and connection status |

---

## Time Sync & Scheduling Notes

- **Fallback NTP servers:** `time.google.com` → `time.windows.com` → `time.cloudflare.com` → `time.facebook.com`.
- **Overnight schedules:** Set start time later than stop time (e.g. `22:00:00` → `06:00:00`).
- **Always ON:** Set start time equal to stop time (still respects day/month filters).
- **Config auto-save:** Relay/schedule edits flush to flash automatically (5 s minimum delay, 30 s interval).
- **Pin reassignment:** Schedules and manual states stay attached to their physical GPIO pin when adding, removing, or reordering relays on `/pins`.

---

## MQTT Reference

Configure MQTT on **`/mqtt`**. Default port is **`1883`**, client ID is `esp8266-<CHIP_ID>`, and default base topic is **`esp8266/<CHIP_ID>`** (letters, digits, `/`, `_`, `-` only; max 70 chars; use a unique base per device).

| Topic | Direction | Retained | Payload |
| --- | --- | --- | --- |
| `<base>/availability` | Publish (LWT) | Yes | `online` / `offline` |
| `<base>/relay/<n>/state` | Publish | Yes | `{"state":"ON","mode":"AUTO","assigned":true,"name":"Relay 1"}` |
| `<base>/relay/<n>/set` | Subscribe | **No** | `ON`, `OFF`, or `AUTO` *(exact uppercase)* |

- `<n>` is **1-based** (`1` to current relay count).
- State messages publish on connect, on state/mode/name change, and every **30 seconds**. Reducing the relay count clears retained state topics for removed channels.
- **Do not retain** messages sent to `<base>/relay/<n>/set`, or the device will re-execute the command on every reconnect.

**Example (`mosquitto_pub`):**
```bash
mosquitto_pub -h <broker-ip> -t "esp8266/1A2B3C/relay/1/set" -m "ON"
mosquitto_pub -h <broker-ip> -t "esp8266/1A2B3C/relay/1/set" -m "AUTO"
```

---

## Status LED Indicators

| Pattern | Meaning |
| --- | --- |
| **Off** | Normal operation (connected & time synced, or AP-only & time synced) |
| **Fast blink (200 ms)** | Wi-Fi Station enabled and not connected |
| **Slow blink (1000 ms)** | Clock not yet synced (waiting for NTP, DS3231, or browser sync) |
| **Very fast blink (100 ms)** | Self-recovery / factory reset sequence in progress |
| **Accelerating → solid ON** | Holding FLASH button toward 5-second factory reset threshold |

---

## Factory Reset

Clears all saved Wi-Fi, AP, NTP, MQTT, pin, and schedule settings back to defaults:

- **Hardware:** Hold the **FLASH (GPIO0)** button for **5 seconds** until the status LED turns solid ON, then release.
- **Web UI:** Open **`/system`** and click **Factory Reset**.

---

## License

GPLv3
