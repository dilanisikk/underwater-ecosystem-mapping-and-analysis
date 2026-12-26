# Underwater Ecosystem Mapping and Analysis

<p align="center">
  <img width="420" alt="Underwater Ecosystem Mapper" src="https://github.com/user-attachments/assets/ce5351b5-6d12-4baf-ace9-217f6abf41a2" />
</p>

An embedded underwater ecosystem mapping and species prediction system. It measures environmental parameters such as **temperature, depth, light and water current** across different locations, classifies each location into an **ecological zone** in real time, predicts which species could live there and logs the data to an SD card for **2D depth maps**.

The firmware is written in **bare-metal C** for the **ATmega2560**: no Arduino libraries, with UART, SPI, I2C, ADC and timers driven directly through the microcontroller's registers.

## Features

- 🌡️ **Multi-sensor measurement:** temperature, depth, light and current/tilt, read in real time
- 🧹 **Data filtering:** unreliable sensor readings are detected and filtered out
- 🗺️ **Ecological zone classification:** each location is assigned to one of five habitat zones
- 🐟 **Species prediction:** a rule-based engine predicts species suited to the measured conditions
- 🌿 **Biodiversity index:** estimated from the variability (standard deviation) of the last 10 seconds of measurements
- 📍 **Multiple locations:** a push button switches between measurement locations
- 📟 **Live display:** a 20×4 LCD shows the current location and readings
- 💾 **SD card logging:** measurements are stored for building 2D depth maps
- 🖥️ **Serial reports:** every measurement is also sent over UART

<p align="center">
  <img width="560" alt="System screenshot" src="https://github.com/user-attachments/assets/2501a06c-c9f9-466e-8393-1cf90211404e" />
</p>

## Hardware

| Component | Role | Interface |
|---|---|---|
| **ATmega2560** (Arduino Mega) | Main microcontroller, 16 MHz | – |
| **DHT22** | Temperature | Single-wire (custom driver) |
| **LDR** | Light intensity | ADC |
| **HC-SR04** | Distance → depth | Timer / GPIO |
| **MPU6050** | Tilt, used to estimate water current | I2C |
| **20×4 LCD** | Live display | I2C |
| **SD card module** | Data logging | SPI |
| **Push button** | Location selection | GPIO |

The system was developed and tested in the **[Wokwi](https://wokwi.com/)** simulator.

<p align="center">
  <img width="800" alt="Circuit" src="https://github.com/user-attachments/assets/b0953bae-1d71-40f3-b1eb-590eeee536c3" />
</p>

## Ecological zones

Each location is classified by four parameters: depth, light, temperature and current.

| Zone | Depth | Light (ADC) | Temperature | Current |
|---|---|---|---|---|
| **Shallow coast** | < 50 cm | > 700 | > 18 °C | < 20 cm/s |
| **Coral belt** | 50–150 cm | 400–700 | 20–28 °C | 10–40 cm/s |
| **Mid water** | 150–300 cm | 100–400 | 10–20 °C | any |
| **Deep water** | > 300 cm | < 100 | < 12 °C | any |
| **Current transition** | any | any | any | > 50 cm/s |

*Depth values are scaled for the simulation environment.*

<p align="center">
  <img width="700" alt="Zone classification output" src="https://github.com/user-attachments/assets/b959eb43-11e0-4df4-8da3-200aa902d3a4" />
</p>

## How it works

```
 Sensors ──► Filtering ──► Zone classification ──► Species prediction
 (DHT22,     (unreliable     (5 habitat zones,      + biodiversity index
  LDR,        readings        rule-based)                  │
  HC-SR04,    removed)                                     ▼
  MPU6050)                                  LCD · UART · SD card (CSV log)
                                                           │
                                                           ▼
                                                    2D depth maps
```

1. A hardware timer gives the system a 1-second tick. The DHT22 is read every 2 seconds, the other sensors every tick.
2. Raw readings are checked and unreliable values are filtered out.
3. The filtered values are compared with the zone thresholds to classify the location.
4. The species prediction engine uses the zone and the measured conditions to suggest species, and the biodiversity index is calculated from recent variability.
5. Results are shown on the LCD, reported over UART and written to the SD card.

## Results

<p align="center">
  <img width="440" alt="Result" src="https://github.com/user-attachments/assets/ed7a26e2-8fd2-48ca-b49c-fe4badc98695" />
  <img width="420" alt="Result" src="https://github.com/user-attachments/assets/b29d313c-89f6-4f5e-9fd9-8f3696e38160" />
</p>

<p align="center">
  <img width="440" alt="Result" src="https://github.com/user-attachments/assets/018e8fdc-a7c1-47af-8877-5e87827f26fb" />
  <img width="440" alt="Result" src="https://github.com/user-attachments/assets/e2d8373b-21fc-4226-bbc0-8168f8556a70" />
</p>

<p align="center">
  <img width="420" alt="Result" src="https://github.com/user-attachments/assets/25ccae15-0f0f-4458-a5f5-8f521ebfb789" />
  <img width="420" alt="Result" src="https://github.com/user-attachments/assets/9052c4bf-0827-415a-9200-a04f24f13314" />
</p>

## Running the project

1. Open the project in [Wokwi](https://wokwi.com/) with the provided `diagram.json`.
2. Build and run `main.c` for the **Arduino Mega (ATmega2560)**.
3. Press the button to switch between locations, and change the sensor values in the simulator to see the zone and species predictions change.
4. Open the serial monitor (9600 baud) to see the measurement reports.

## Technical highlights

- **Bare-metal AVR C:** registers configured directly for UART (9600 baud), SPI, I2C (TWI), ADC and Timer1, with interrupts
- **Custom drivers:** DHT22 single-wire protocol, HC-SR04 echo timing, MPU6050 over I2C, I2C LCD and SD card over SPI
- **Real-time loop:** timer-based scheduling, so slow sensors (DHT22) do not block the rest of the system
- **Rule-based classification** suited to a microcontroller with limited memory and no floating-point unit

## Tech stack

`C` · `AVR` · `ATmega2560` · `Wokwi` · `UART` · `SPI` · `I2C` · `ADC`

---

*Individual course project, February – May 2026.*
