<picture>
  <source media="(max-width: 600px) and (prefers-color-scheme: dark)" srcset="assets/header-mobile-dark.svg">
  <source media="(max-width: 600px)" srcset="assets/header-mobile.svg">
  <source media="(prefers-color-scheme: dark)" srcset="assets/header-dark.svg">
  <img src="assets/header.svg" width="100%" alt="ESP32 Environment Monitor. Measures air, light and UV on my own 4-layer board, running FreeRTOS.">
</picture>

## The finished board

<img src="assets/esp-photo.jpg" width="520" alt="The finished board with ESP32 module, OLED display and two sensor boards">

▶ [Watch it running](Hardware/Project_Media/Video.mp4)

<picture>
  <source media="(max-width: 600px) and (prefers-color-scheme: dark)" srcset="assets/stats-mobile-dark.svg">
  <source media="(max-width: 600px)" srcset="assets/stats-mobile.svg">
  <source media="(prefers-color-scheme: dark)" srcset="assets/stats-dark.svg">
  <img src="assets/stats.svg" width="100%" alt="PCB layers: 4. FreeRTOS tasks on two cores: 3. Readings from two sensors: 5. Failed reads before a sensor restarts: 3.">
</picture>

## Design decisions

- **One task per job.** Each sensor and the display has its own task, so a slow sensor doesn't hold up the others.
- **Always the latest value.** Each sensor writes to a queue that holds one reading. A new reading replaces the old one, so the display is never behind.
- **One lock for the shared bus.** All three devices use the same I2C bus, protected by a mutex. The LTR390 task releases it during its 500 ms measurement, so others can use the bus.

| Task | Core | Priority | Job |
|---|---|---|---|
| `bme280` | 1 | 3 | Reads temperature, humidity and pressure |
| `ltr390` | 1 | 3 | Switches between ambient light and UV |
| `ssd1306` | 0 | 2 | Alternates the display between the two sensors |

## When a sensor fails

- The BME280 restarts after three failed reads in a row, even if it lost power.
- The LTR390 is set up again if it was missing at start-up or dropped into standby.
- Every reading is marked valid or invalid. If a sensor fails, the display shows an error and never an old value.

## Status

- [x] 4-layer PCB built and working
- [x] First version as a simple loop (tag [`v1.0-superloop`](https://github.com/hamzava/esp32-environment-monitor/tree/v1.0-superloop))
- [x] FreeRTOS tasks, queues and mutex
- [x] Fault detection and recovery
- [ ] WiFi and MQTT publishing

## Build it

You need ESP-IDF 5.5.

```
cd firmware
idf.py build
idf.py flash monitor
```

## Main parts

| Part | Job |
|---|---|
| ESP32-DevKitC-32D | Main controller |
| BME280 | Temperature, humidity and pressure |
| LTR390 | Ambient light and UV index |
| SSD1306, 0.96 inch | OLED display |
| AMS1117-3.3 | 3.3 V supply |

## Files

- [firmware](firmware): ESP-IDF project, with tasks, queues and drivers as separate components
- [Hardware](Hardware): KiCad project, Gerbers, photo and video
- [Docs](Docs): datasheets
