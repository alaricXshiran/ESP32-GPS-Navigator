# ESP32 GPS & Compass Handheld Navigator

A handheld navigation device built on an ESP32. It reads a GPS module over serial and a QMC5883P compass over I²C, shows everything on a 128×64 OLED, and guides you to saved waypoints with distance, direction, ETA and arrival time. Waypoints can be managed from your phone over the device's own Wi-Fi hotspot.

## Features

- **GPS:** position, satellites, fix status, HDOP (accuracy), speed, date and local time (Sri Lanka, UTC+5:30)
- **Compass:** smoothed 0–359° heading, 8-point direction, north arrow, calibration (hard + soft iron) saved to flash. While moving faster than walking pace, navigation uses the GPS course instead
- **Waypoints:** up to 400, stored as CSV in LittleFS (crash-safe saving). Add, edit, rename, delete, mark current position, nearest-first list, CSV import/export
- **Navigation:** arrow pointing to the waypoint, distance left, LEFT / RIGHT / AHEAD guidance, average speed, ETA, arrival time, trip distance and lifetime total
- **Wi-Fi web page:** off by default. Hold ENTER to start a hotspot and manage everything from a phone browser
- **Battery:** voltage, percentage, 6-bar display and a battery icon on the main screen (disabled until the voltage divider is wired)

## Hardware

| Part | Notes |
|------|-------|
| ESP32 dev board | Any ESP32-WROOM board |
| GPS module | NMEA at 9600 baud (e.g. NEO-6M / NEO-M8N) |
| QMC5883P compass | I²C address `0x2C` |
| SSD1306 OLED 128×64 | I²C address `0x3C` |
| 4 push buttons | Wired between the pin and GND (internal pull-ups used) |
| 2 × 100 kΩ resistors | Optional battery voltage divider |

## Wiring

| ESP32 pin | Connects to |
|-----------|-------------|
| GPIO 21 (SDA) | OLED SDA, compass SDA |
| GPIO 22 (SCL) | OLED SCL, compass SCL |
| GPIO 16 (RX2) | GPS TX |
| GPIO 17 (TX2) | GPS RX |
| GPIO 25 | UP button |
| GPIO 26 | DOWN button |
| GPIO 27 | ENTER button |
| GPIO 32 | BACK button |
| GPIO 34 | Battery divider middle point (optional) |

Battery divider: `Battery+ — 100k — GPIO34 — 100k — GND`, then set `BATTERY_SENSE_ENABLED` to `1`.

## Getting started

1. Install the **ESP32 board package** in the Arduino IDE (Boards Manager → "esp32" by Espressif).
2. Install these libraries from the Library Manager:
   - Adafruit SSD1306
   - Adafruit GFX Library
   - TinyGPSPlus
3. Copy `GPS_Navigator/secrets.example.h` to `GPS_Navigator/secrets.h` and set your own hotspot name and password (8+ characters). `secrets.h` is git-ignored.
4. Open `GPS_Navigator/GPS_Navigator.ino`, select your ESP32 board and port, and upload.
5. Take it outside for the first GPS fix, then run **Menu → Calibration** and rotate the device flat in slow circles for 15 seconds.

## Controls

| Button | Action |
|--------|--------|
| ENTER (short press) | Open menu / select |
| ENTER (hold 1.5 s) | Start the Wi-Fi hotspot |
| UP / DOWN | Move through lists (hold to scroll fast) |
| BACK | Go back, stop navigation, or turn Wi-Fi off |

## Phone web page

1. Hold ENTER until the Wi-Fi screen appears.
2. Connect your phone to the hotspot shown on screen.
3. Open `http://192.168.4.1` in a browser.

From there you can add, edit and delete waypoints, import/export CSV (max 64 KB), stop navigation and reset the total distance. If the waypoint list changed after you loaded a page (for example you marked a location on the device), edit and delete are refused. Reload the page and try again.

## Waypoint CSV format

```csv
name,latitude,longitude
Galle Face Green,6.9271000,79.8450000
```

Commas are not allowed in names. Importing a CSV **replaces** all waypoints. See [`examples/waypoints-example.csv`](examples/waypoints-example.csv).

## Settings

Near the top of the sketch:

- `UTC_OFFSET_SECONDS`: your time zone (default Sri Lanka, `19800`)
- `MAG_DECLINATION_DEG`: magnetic declination for your area (default `-2.0` for Sri Lanka; check yours with the [NOAA calculator](https://www.ngdc.noaa.gov/geomag/calculators/magcalc.shtml))
- `ARRIVAL_RADIUS_M`, `MIN_MOVING_SPEED_KMH`, `GPS_FIX_TIMEOUT_MS`, `MAX_HDOP`: navigation behaviour
- `GPS_HEADING_ON_KMH` / `GPS_HEADING_OFF_KMH`: speeds at which navigation switches between GPS course and compass
- `COMPASS_SMOOTHING`, `SPEED_SMOOTHING`: how much the heading and ETA speed are smoothed

## Known limitations

- No tilt compensation, so hold the device flat for an accurate heading.
- The trip average speed includes time spent stopped (the ETA uses smoothed current speed instead).

## License

[MIT](LICENSE) © 2026 Alaric Shiran Premarathna
