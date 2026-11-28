# Smart Desk Monitor

An ESP32-based IoT prototype, simulated in Wokwi, that monitors desk occupancy, ambient light and electricity usage, shows the readings on an OLED display and sends them to Supabase.

**[Run the simulation on Wokwi](https://wokwi.com/projects/473219420825105409)**

## Features

- Detects occupancy with a PIR motion sensor
- Reads ambient light level with an LDR
- Reads voltage, current, power, energy, frequency and power factor from a PZEM-004T over Modbus RTU, implemented in the sketch without a PZEM library
- Shows status and readings on an SSD1306 OLED display
- Sends data to the Supabase REST API every 3 seconds
- Debounces the push button and keeps each press until it is sent successfully
- Retries the Wi-Fi connection if it drops

## System Flow

```mermaid
flowchart LR
    PIR[PIR Sensor] --> ESP[ESP32]
    LDR[LDR] --> ESP
    BTN[Push Button] --> ESP
    PZEM[PZEM-004T] -->|UART / Modbus RTU| ESP
    ESP --> OLED[SSD1306 OLED]
    ESP -->|HTTPS| DB[(Supabase)]
```

## Pin Mapping

| Component | ESP32 Pin |
|---|---|
| PIR sensor | GPIO 13 |
| LDR | GPIO 34 |
| Push button | GPIO 14 |
| PZEM-004T TX | GPIO 16 (RX2) |
| PZEM-004T RX | GPIO 17 (TX2) |
| OLED (I2C, address 0x3C) | SDA / SCL |

## Setup

1. Create a Supabase table named `sensor_readings` with these columns: `is_occupied`, `light_value`, `button_pressed`, `pzem_ok`, `voltage`, `current_amp`, `power_watt`, `energy_wh`, `frequency_hz`, `power_factor`
2. Add a Row Level Security policy that allows inserts
3. In `sketch.ino`, replace `YOUR_PROJECT_REF` and `YOUR_SUPABASE_ANON_KEY`
4. Start the simulation and click the PIR sensor to simulate motion

> **Note:** This prototype skips TLS certificate verification (`setInsecure()`). Add the root CA certificate before real-world use.
