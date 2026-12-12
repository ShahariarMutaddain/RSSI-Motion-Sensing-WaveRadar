# WaveRadar — RSSI-Based Motion Sensing System

\<p align="center">   \<b>Wi-Fi RSSI + PIR + Camera-Assisted Motion Detection\</b> \</p>

\<p align="center">   \<img src="[https://img.shields.io/badge/Platform-ESP32--S3-blue](https://img.shields.io/badge/Platform-ESP32--S3-blue)" />   \<img src="[https://img.shields.io/badge/Framework-Arduino-orange](https://img.shields.io/badge/Framework-Arduino-orange)" />   \<img src="[https://img.shields.io/badge/Build-PlatformIO-purple](https://img.shields.io/badge/Build-PlatformIO-purple)" />   \<img src="[https://img.shields.io/badge/Status-Experimental-yellow](https://img.shields.io/badge/Status-Experimental-yellow)" /> \</p>

## Overview

**WaveRadar** is an experimental motion-sensing system built around the ESP32-S3. It explores the use of Wi-Fi Received Signal Strength Indicator (RSSI) variations to detect environmental movement, supported by a PIR sensor and an integrated camera.

Instead of depending entirely on conventional camera-based surveillance, WaveRadar uses changes in the surrounding Wi-Fi signal as an initial indication of possible movement.

When RSSI variation is detected, the system can activate additional sensing mechanisms to investigate the event.

The objective is to explore a layered, low-cost sensing architecture combining wireless signal analysis, infrared motion sensing and lightweight computer vision.

## Key Features

- **Wi-Fi RSSI monitoring:** Tracks signal strength variations from a selected Wi-Fi access point.
- **Motion activity detection:** Uses a rolling signal window and threshold-based logic to identify significant RSSI changes.
- **PIR confirmation:** Uses an HC-SR501 sensor to provide additional evidence of movement.
- **Camera-assisted analysis:** Activates computer vision after RSSI activity to analyze image-frame changes.
- **Experimental person-like motion estimation:** Evaluates spatial changes and movement across camera frames.
- **BLE communication:** Supports BLE-based device communication and camera-frame transmission.
- **Web dashboard:** Displays sensor status, RSSI measurements and movement events.
- **Serial diagnostics:** Provides real-time information for debugging and monitoring.
- **RGB status indication:** Uses the onboard NeoPixel to indicate the current operating state.

## System Architecture

```text
             Wi-Fi Access Point
                     |
                     v
              ESP32-S3 Wi-Fi
                     |
               RSSI Monitoring
                     |
              Signal Processing
                     |
              Activity Detected
                     |
          +----------+----------+
          |                     |
          v                     v
      PIR Sensor            Camera Module
          |                     |
          v                     v
     PIR Confirmation    Visual Motion Analysis
          |                     |
          +----------+----------+
                     |
                     v
              Event Monitoring
                     |
          +----------+----------+
          |                     |
          v                     v
      Web Dashboard         BLE / Serial
```

## Hardware Requirements

| Component                               | Purpose                        |
| --------------------------------------- | ------------------------------ |
| ESP32-S3-N16R8 camera development board | Main processing unit           |
| Compatible camera module                | Visual motion analysis         |
| HC-SR501 PIR sensor                     | Additional motion confirmation |
| Onboard RGB NeoPixel                    | System status indication       |
| Wi-Fi access point                      | RSSI reference signal          |
| USB cable and power supply              | Programming and power          |

**Important:** The camera pin configuration must match the actual ESP32-S3 camera board. Refer to the project's `camera_pins.h` file.

## Software Requirements

- Visual Studio Code
- PlatformIO IDE extension
- ESP32 Arduino framework
- ESP32 camera driver
- Adafruit NeoPixel library

The required NeoPixel dependency is configured in `platformio.ini`.

## Repository Structure

```text
RSSI-Motion-Sensing-WaveRadar/
│
├── boards/
├── include/
├── lib/
├── src/
│   ├── main.cpp
│   ├── camera_pins.h
│   └── SerialLog.h
│
├── test/
├── RSSI Cam/
├── RSSI non Cam/
├── WaveRadar.html
└── platformio.ini
```

*The exact placement of headers and supporting files should be checked against the current repository.*

## How It Works

### 1. Wi-Fi RSSI Monitoring

The ESP32-S3 scans for the configured Wi-Fi network and obtains its RSSI value.

RSSI is measured in dBm. A less negative value generally represents a stronger received signal.

For example:

- -40 dBm: Relatively strong signal
- -60 dBm: Moderate signal
- -80 dBm: Weak signal

The system monitors short-term changes rather than relying only on the absolute RSSI value.

### 2. Signal Variation Detection

A rolling window of RSSI samples is maintained.

The firmware calculates:

[
\Delta RSSI = RSSI\_{\max}-RSSI\_{\min}
]

When the signal range reaches the configured activity threshold, possible movement is detected.

This approach helps identify short-term fluctuations in the wireless environment.

### 3. PIR Confirmation

Following an RSSI activity event, the HC-SR501 sensor provides an additional motion indication.

The firmware checks for PIR activity within a confirmation window.

This creates two distinct observations:

- RSSI variation detected.
- RSSI variation supported by PIR activity.

PIR confirmation is additional evidence, not proof that the RSSI variation was caused by a person.

### 4. Camera-Assisted Motion Analysis

The camera is activated for a limited period following a sensing event.

The firmware performs lightweight grayscale frame comparison to identify changes between consecutive frames.

The implementation also evaluates the spatial distribution and displacement of motion candidates.

The camera-assisted functionality is experimental and should not be interpreted as reliable person identification.

### 5. Monitoring and Visualization

The project provides a web interface and BLE-based communication.

The dashboard can display:

- RSSI measurements
- Signal variation
- PIR confirmation
- Camera status
- Movement events
- Experimental visual motion estimates

## Installation and Setup

### 1. Clone the repository

```bash
git clone https://github.com/ShahariarMutaddain/RSSI-Motion-Sensing-WaveRadar.git

cd RSSI-Motion-Sensing-WaveRadar
```

### 2. Open the project

Open the folder in Visual Studio Code with PlatformIO installed.

### 3. Configure Wi-Fi

Open `src/main.cpp` and locate the network configuration:

```cpp
constexpr char TARGET_SSID[] = "Area 51";
```

Replace it with the SSID of the Wi-Fi access point you want to monitor.

Also configure the hotspot credentials before deploying the device.

### 4. Connect the hardware

- Connect the compatible camera module.
- Connect the HC-SR501 output to GPIO 3.
- Ensure the camera pin mapping matches the board.
- Check the power and ground connections.

### 5. Build and upload

Use the PlatformIO Build and Upload commands.

The project environment is configured as:

```ini
[env:esp32-s3-n16r8-cam]
platform = espressif32
board = esp32-s3-n16r8-cam
framework = arduino
monitor_speed = 115200
```

### 6. Open Serial Monitor

Set the baud rate to:

```text
115200
```

Monitor the RSSI measurements, PIR events and camera diagnostics.

## Experimental Applications

- Wireless motion sensing research
- Camera-assisted motion monitoring
- Sensor fusion experiments
- Smart-room monitoring
- Low-cost indoor sensing
- Research into RF-based environmental sensing

## Limitations

- RSSI is affected by multipath propagation, interference and environmental changes.
- Motion detection does not guarantee human detection.
- PIR sensors have limited coverage and detection characteristics.
- Camera analysis is lightweight and experimental.
- Performance depends on the Wi-Fi environment, access-point placement and hardware configuration.
- This project is a research prototype, not a security or safety-certified detection system.

## Future Improvements

- More robust RSSI filtering and adaptive thresholds.
- Multi-access-point RSSI comparison.
- Improved motion classification.
- More reliable camera-based object analysis.
- Statistical evaluation of detection accuracy and false positives.
- Long-term data logging and visualization.
- Improved BLE and web dashboard integration.

## Research Direction

WaveRadar explores whether changes in existing Wi-Fi signals can provide useful information about movement in an indoor environment.

The project investigates how wireless sensing can complement conventional sensors and camera-based systems.

## Author

**Shahariar Mutaddain**

GitHub: [@ShahariarMutaddain](https://github.com/ShahariarMutaddain)

## License

Check the repository for the applicable license before redistributing or modifying this project.
