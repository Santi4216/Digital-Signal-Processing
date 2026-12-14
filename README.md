# IMU MPU6050 3D Simulator – ESP32 + Python

Real-time orientation estimation and 3D visualization for an MPU6050 IMU. An ESP32 streams accelerometer and gyroscope data over USB serial, and a Python desktop application (PyQt5 + PyQtGraph + PyOpenGL) filters it, estimates roll, pitch and yaw, and displays the result as live plots, gauges and a 3D aircraft model.

This project was developed as a team project for a Digital Signal Processing course at Universidad Militar Nueva Granada (Mechatronics Engineering) by David Santiago García Suárez and Isabella De La Ossa. David started the code development; both authors tested the software and co-wrote the course technical report.

The original version of the code, tagged [`v1.0-course`](https://github.com/Santi4216/Digital-Signal-Processing/tree/v1.0-course), is the one described in the course technical report ([`docs/Technical_Report_v1_ES.pdf`](docs/Technical_Report_v1_ES.pdf), written in Spanish). The current version in this repository was refactored and extended independently by David Santiago García Suárez after the course (calibration logic, error handling, English documentation and a timestamped serial protocol), so it differs from what the report describes.

## Features

**Signal processing**
- Per-channel Kalman filter on the six raw IMU signals
- Complementary filter that fuses gyroscope and accelerometer data for roll and pitch
- Accelerometer trust is reduced when its magnitude deviates from 1 g (linear acceleration)
- Adaptive gyroscope bias estimation, updated only while the sensor is nearly still
- Real integration time step taken from the ESP32 `micros()` timestamp of each sample, with 32-bit wrap-around handling

**Auto-calibration**
- Stillness detection: the zero reference is set only after 50 consecutive still samples
- Any motion during calibration restarts the window, so vibration cannot produce a bad reference
- "Recalibrate" button to set a new zero pose at any time

**Desktop interface (PyQt5)**
- Dark theme
- Live plots for accelerometer and gyroscope with the current values
- Gauge-style instruments for pitch, roll and yaw
- Serial port list with a refresh button, plus a connection and calibration status banner

**3D visualization (PyOpenGL + PyQtGraph)**
- Low-poly aircraft model driven by roll, pitch and yaw
- World axes, aircraft body axes and a reference grid
- Smoothed animation that takes the shortest path across the ±180° wrap

**Serial robustness**
- Incomplete lines are buffered until a newline arrives
- Malformed lines (boot logs, `NaN`, wrong field count) are discarded with a rate-limited warning
- A lost connection (unplugged cable) is detected and reported

## Hardware

| MPU6050 | ESP32 |
|---------|-------|
| VCC     | 3.3V  |
| GND     | GND   |
| SCL     | GPIO22 |
| SDA     | GPIO21 |

Firmware configuration: I2C at 400 kHz (address `0x68`), accelerometer ±2 g, gyroscope ±250 °/s, sensor low-pass filter at about 44 Hz, 100 Hz output rate.

## Serial protocol

115200 baud, one sample per line:

```
ax,ay,az,gx,gy,gz,timestamp_us
```

| Field | Unit |
|-------|------|
| `ax, ay, az` | g |
| `gx, gy, gz` | °/s |
| `timestamp_us` | microseconds, ESP32 `micros()` (32-bit, wraps every ~71.6 min) |

- Lines with only the first six fields are also accepted. In that case the nominal 10 ms period is used.
- Lines starting with `#` are status or error messages from the firmware.
- The application expects the MPU6050's native axes. A different firmware can be used if it outputs this format.

## Repository structure

```
.
├── IMU_ESP32/
│   └── IMU_ESP32.ino                  # ESP32 firmware
├── python_gui/
│   └── EulerAngles_MPUInterface.py    # Desktop application
├── docs/
│   └── Technical_Report_v1_ES.pdf     # Course report (Spanish), describes v1.0-course
├── LICENSE
└── README.md
```

## How to run

1. **Install the Python dependencies**
   ```bash
   pip install PyQt5 pyqtgraph pyopengl numpy pyserial
   ```
2. **Flash the firmware.** Open `IMU_ESP32/IMU_ESP32.ino` in the Arduino IDE with ESP32 board support installed, select your ESP32 board and port, and upload.
3. **Place the sensor flat and still.** The firmware calibrates for a few seconds at startup. Opening the serial port usually resets ESP32 boards, so this happens each time the application connects.
4. **Start the application**
   ```bash
   python python_gui/EulerAngles_MPUInterface.py
   ```
5. Select the serial port, click **Connect**, and keep the IMU still until the status banner shows that calibration is complete.

## Known limitations

- **Yaw drifts over time.** It is obtained by integrating the gyroscope only, because the MPU6050 has no magnetometer. It is relative to the starting pose.
- The sensor must be still during calibration. Otherwise the calibration will not finish.
- The firmware applies accelerometer offsets only if the board starts flat with Z up. Otherwise only the gyroscope bias is corrected.
- The 3D model assumes the aircraft nose points along +Y. The model orientation relative to the physical sensor mounting is not adjustable in the interface.

## Tech stack

Python 3 · PyQt5 · PyQtGraph · PyOpenGL · NumPy · PySerial · ESP32-WROOM-32 (C++/Arduino) · MPU6050 (I2C)

## License

Released under the MIT License (see [LICENSE](LICENSE)). The technical report in `docs/` is provided for reference.

## Authors

Isabella De La Ossa and David Santiago García Suárez, Mechatronics Engineering, Universidad Militar Nueva Granada, Bogotá, Colombia.
