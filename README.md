# IMU MPU6050 3D Simulator – ESP32 + Python
Real-time 3D visualization for the MPU6050 IMU using an ESP32 and an advanced Python environment (PyQt5 + PyOpenGL + PyQtGraph). 
Includes Kalman filtering, sensor fusion, auto-calibration, and dynamic real-time plots.

## ✨ Key Features

- 🔧 **Advanced IMU Signal Processing**
  - Per-axis Kalman filter
  - Accelerometer + gyroscope sensor fusion
  - Automatic bias correction
  - Optimized Pitch, Roll, and Yaw calculation

- 🧭 **Smart Auto-Calibration**
  - Stillness detection
  - Automatic offset adjustment
  - Prevention of erroneous calibration caused by vibration

- 🖥 **Professional Graphical Interface (PyQt5)**
  - Dark theme
  - Real-time plots for accelerometer, gyroscope, and Euler angles
  - Gauge-style instruments
  - Automatic serial port selection

- ✈ **3D Simulation (PyOpenGL + PyQtGraph)**
  - Full 3D aircraft model
  - Real-time rotations: Roll → Pitch → Yaw
  - Smooth interpolation
  - Coordinate axes, directional arrows, and spatial grid

- 🔌 **ESP32 Compatibility**
  - Stable serial communication
  - Compatible with any firmware outputting MPU6050 data in ASCII format
  - Incomplete packet handling

## 🧩 Tech Stack

- Python 3
- PyQt5
- PyQtGraph
- PyOpenGL
- NumPy
- PySerial
- ESP32-WROOM-32 (C++ / Arduino)
- MPU6050 (I2C)

## 🚀 How to Run

1. **Install dependencies:**
   ```bash
   pip install PyQt5 pyqtgraph pyopengl numpy pyserial
   ```
2. **Upload firmware:** Flash the code inside the `IMU_ESP32` folder onto your ESP32 board.
3. **Run the application:** Execute the main Python script inside the interface folder and select the corresponding serial port.
