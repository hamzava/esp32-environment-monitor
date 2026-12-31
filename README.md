# 🌱 ESP32 Environment Monitoring System
### ESP32 + ESP-IDF + FreeRTOS + I2C sensors on a custom 4-layer PCB

An environment monitor that measures temperature, humidity, pressure, ambient light and UV index, and shows them live on an OLED display. It covers the full path from schematic and 4-layer PCB to a multi-task FreeRTOS firmware.

![Prototype](Hardware/Project_Media/Prototype.jpg)

## ◆ Hardware

| Part | Role |
|---|---|
| ESP32-DevKitC-32D | Main controller |
| BME280 | Temperature, humidity and pressure (I2C, 0x76) |
| LTR390 | Ambient light and UV index (I2C, 0x53) |
| 0.96" SSD1306 OLED | Live display (I2C) |
| AMS1117-3.3 | 3.3 V regulation |

The PCB is a 4-layer KiCad design. All three I2C devices share one 100 kHz bus.

## ◆ Firmware architecture

Written in C with ESP-IDF 5.5. Each sensor and the display has its own FreeRTOS task:

| Task | Core | Priority | Job |
|---|---|---|---|
| `bme280` | 1 | 3 | Reads the BME280 and publishes the latest values |
| `ltr390` | 1 | 3 | Alternates between ambient light and UV mode |
| `ssd1306` | 0 | 2 | Alternates the display between the two sensors |

- **Queues:** each sensor task writes to a one-item queue with `xQueueOverwrite`, so the display always gets the newest reading.
- **Mutex:** one mutex protects the shared I2C bus. It is released during the LTR390's 500 ms measurement wait so other tasks can use the bus.
- **Separation:** application tasks, sensor wrappers and the I2C driver are separate ESP-IDF components.

### Fault handling
- The BME280 is restarted after three failed reads in a row, including when it has lost power and returned to sleep mode.
- The LTR390 is initialised again if it was missing at boot, and re-enabled if a power dip put it in standby.
- Every reading carries a `valid` flag. If a sensor fails, the display shows an error and not an old value.

## ◆ Status

✅ 4-layer PCB, built and working  
✅ Super-loop firmware (tag [`v1.0-superloop`](https://github.com/hamzava/esp32-environment-monitor/tree/v1.0-superloop))  
✅ Migration to FreeRTOS tasks, queues and mutex  
✅ OLED display  
✅ Sensor fault detection and recovery  
🟡 Planned: WiFi and MQTT publishing

## ◆ Build

```
cd firmware
idf.py build
idf.py flash monitor
```

## ◆ Repository structure

```
Docs/        Datasheets
Hardware/    KiCad schematic and PCB, Gerbers, photo and video
firmware/
  main/                    Start-up and task creation
  components/tasks/        FreeRTOS tasks
  components/app_queues/   Queues between tasks
  components/i2c_driver/   Shared I2C bus and mutex
  components/bme_280/      BME280 driver and wrapper
  components/esp_ltr390/   LTR390 driver and wrapper
  components/esp_ssd1306/  OLED driver and wrapper
```
