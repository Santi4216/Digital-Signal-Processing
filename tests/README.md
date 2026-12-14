# Simulated-hardware tests

A simulated ESP32 + MPU6050 that lets you test the whole software chain **without any physical hardware**: the real firmware, the serial protocol, the signal processing and the GUI.

> **Scope.** The simulator is a development tool for testing the software when no board is at hand. It checks that the code behaves as designed, but it does **not** replace a test with the real sensor (see [What it does not cover](#what-it-does-not-cover)).

## Quick start

From the repository root, with the application dependencies installed (`pip install PyQt5 pyqtgraph pyopengl numpy pyserial`):

```bash
python tests/run_tests.py
```

| Option | Meaning |
|--------|---------|
| `--source auto` (default) | Use the real firmware if a C++ compiler is found, otherwise the Python generator |
| `--source firmware` | Compile `IMU_ESP32/IMU_ESP32.ino` against the simulated sensor (needs `g++`, `clang++` or `c++`) |
| `--source python` | Use the pure-Python generator (works on any computer, no compiler needed) |
| `--gui` | Also run the real application window fed through a fake serial port (needs a display) |
| `--show` | With `--gui`: display the window while the simulated data is replayed (about 10 s), so you can watch it |

On Linux without a screen, run the GUI test with `xvfb-run -a python tests/run_tests.py --gui`.
The exit code is `0` when every check passes and `1` otherwise.

## What is tested

1. **Parser and timing helpers** – valid and malformed lines, the legacy 6-field format, the `micros()` 32-bit wrap-around, timestamps that jump after an ESP32 reset.
2. **Serial stream** – the lines produced by the firmware: format, `#` status messages, sensor configuration registers, 100 Hz rate without drift, a simulated I2C failure (the firmware must skip the samples, not send garbage), and bias removal at rest.
3. **Signal processing** – auto-calibration, the *Recalibrate* function and the accuracy of roll, pitch and yaw against a known motion.
4. **GUI** (`--gui`) – the real window processes the whole stream arriving in random chunks that split lines, preceded by ESP32 boot garbage. It must not raise exceptions, must reject the garbage, must follow the real timestamps and must show the correct final pose.

## How it works

```
tests/scenario.txt ──► simulated MPU6050 ──► real IMU_ESP32.ino ──► serial text ──► parser ──► filters ──► GUI
 (known motion)         (I2C register map,     (compiled unmodified   (same lines as     (python_gui/EulerAngles_MPUInterface.py)
                         bias, noise,           on your computer)      the real board)
                         injected failures)
```

- `firmware_sim/Wire.h` replaces the Arduino `Wire` and `Serial` APIs and emulates the MPU6050 registers, so the **unmodified** firmware compiles and runs on a normal computer. Time is virtual, so a run takes about a second.
- `firmware_sim/sim_main.cpp` generates the sensor data: gravity and rotation rates from the scenario, constant biases (so the firmware calibration has something to remove) and Gaussian noise with a fixed seed.
- `sensor_model.py` reads the scenario, computes the **ground truth** angles and contains the pure-Python generator used when no compiler is available.
- `run_tests.py` compares what the application reports with that ground truth.

### The scenario

`scenario.txt` is a plain text file you can edit. Each line is one motion segment (`duration_s gx gy gz`, in deg/s). The default one rotates the sensor +30° and -30° in roll, +20° and -20° in pitch and +90° and -90° in yaw, with still periods in between, a simulated I2C failure at 5.0 s and a recalibration request at 3.2 s.

## Reference results

Obtained with the default scenario (`--source firmware`; the exact numbers may differ slightly between compilers because of the random noise):

| Check | Result |
|-------|--------|
| Sample rate | 100.00 Hz, no drift |
| Malformed data lines | 0 of 1645 |
| Simulated I2C failure | 5 samples skipped, 60 ms gap visible in the timestamps |
| Auto-calibration | complete after 0.49 s |
| Max angle error at rest | roll 0.14°, pitch 0.09°, yaw 0.03° |
| Max angle error while rotating | roll 3.4°, pitch 1.8°, yaw 7.8° (Kalman filter delay) |

## What it does not cover

- Real I2C timing, real sensor noise, temperature drift and mounting errors.
- The USB-serial chip and driver of your board, and whether the board resets when the port is opened.
- Compilation with the real ESP32 Arduino toolchain (the host compiler is used instead).
- Graphics performance on real hardware (the GUI test may run with software OpenGL).

## Files

| File | Purpose |
|------|---------|
| `run_tests.py` | Test runner and checks |
| `scenario.txt` | Motion, I2C failure and recalibration used by the tests |
| `sensor_model.py` | Scenario parser, ground truth and Python stream generator |
| `firmware_sim/Wire.h` | Simulated Arduino `Wire`/`Serial` API and MPU6050 register map |
| `firmware_sim/sim_main.cpp` | Sensor model and driver that runs the real firmware |
