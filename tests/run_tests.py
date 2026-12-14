#!/usr/bin/env python3
"""Simulated-hardware tests for the IMU MPU6050 3D simulator.

Runs the project WITHOUT any physical ESP32 or MPU6050:

  1. Parser and timing helpers      (pure functions of the GUI module)
  2. Serial stream                  (from the real firmware compiled against a simulated
                                     MPU6050, or from an equivalent Python generator)
  3. Signal processing              (calibration, recalibration and angle accuracy
                                     against the known motion in tests/scenario.txt)
  4. GUI (optional, --gui)          (the real window fed through a fake serial port)

Usage:
    python tests/run_tests.py [--source auto|firmware|python] [--gui]

Exit code: 0 if every check passed, 1 otherwise. See tests/README.md.
"""
import argparse
import contextlib
import importlib.util
import io
import math
import os
import random
import shutil
import statistics
import subprocess
import sys
import tempfile
import time
from collections import deque

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
GUI_PATH = os.path.join(ROOT, "python_gui", "EulerAngles_MPUInterface.py")
INO_PATH = os.path.join(ROOT, "IMU_ESP32", "IMU_ESP32.ino")
SIM_DIR = os.path.join(HERE, "firmware_sim")
SCENARIO_PATH = os.path.join(HERE, "scenario.txt")

sys.path.insert(0, HERE)
from sensor_model import load_scenario, python_stream  # noqa: E402

# Pass/fail thresholds (degrees unless stated)
MAX_CALIBRATION_TIME_S = 0.7      # still samples needed: 50 at 100 Hz = 0.5 s
MAX_HOLD_ERROR = 0.5              # sensor still, 0.6 s after any motion
MAX_MOTION_ERROR_ROLL_PITCH = 5.0 # while rotating (Kalman filter delay)
MAX_MOTION_ERROR_YAW = 10.0       # 90 deg/s rotation, larger delay
SETTLE_MARGIN_S = 0.6


class Report:
    """Collects check results and prints them."""

    def __init__(self):
        self.passed = 0
        self.failed = 0
        self.skipped = 0
        self.metrics = []

    def section(self, title):
        print(f"\n{title}")

    def check(self, name, ok, detail=""):
        self.passed += bool(ok)
        self.failed += not ok
        print(f"  [{'PASS' if ok else 'FAIL'}] {name}" + (f"  ({detail})" if detail else ""))
        return ok

    def skip(self, name, reason):
        self.skipped += 1
        print(f"  [SKIP] {name}  ({reason})")

    def metric(self, label, value):
        self.metrics.append((label, value))


def load_gui_module():
    """Import python_gui/EulerAngles_MPUInterface.py without running the application."""
    spec = importlib.util.spec_from_file_location("imu_gui", GUI_PATH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


# ---------------------------------------------------------------- 1. helpers
def check_helpers(rep, gui):
    rep.section("1. Parser and timing helpers")
    rep.check("parses a 7-field line (6 values + timestamp)",
              gui.parse_sample("0.01,0.02,1.0,0.1,0.2,0.3,123456")
              == ([0.01, 0.02, 1.0, 0.1, 0.2, 0.3], 123456))
    rep.check("accepts the legacy 6-field line without timestamp",
              gui.parse_sample("0.01,0.02,1.0,0.1,0.2,0.3") == ([0.01, 0.02, 1.0, 0.1, 0.2, 0.3], None))
    invalid = ["Calibrating...", "1,2,3", "nan,0,1,0,0,0,10", "1,2,3,4,5,6,-5",
               "1,2,3,4,5,6,abc", "1,2,3,4,5,6,99999999999", ""]
    rep.check("rejects malformed lines", all(gui.parse_sample(line) is None for line in invalid))
    rep.check("dt between normal samples", gui.compute_dt(1_000_000, 1_010_000) == 0.01)
    wrap_dt = gui.compute_dt(4_294_967_000, 200)
    rep.check("dt across the 32-bit micros() wrap-around",
              wrap_dt is not None and abs(wrap_dt - 0.000496) < 1e-9, f"{wrap_dt}")
    rep.check("dt ignored after an ESP32 reset (timestamp goes back)", gui.compute_dt(5_000_000, 100) is None)
    rep.check("dt ignored after a long serial gap", gui.compute_dt(0, 2_000_000) is None)
    rep.check("angle wrap-around", gui.wrap_angle(190) == -170 and gui.wrap_angle(-190) == 170)


# ---------------------------------------------------------------- 2. stream
def find_compiler():
    for name in ("g++", "clang++", "c++"):
        path = shutil.which(name)
        if path:
            return path
    return None


def firmware_stream(workdir):
    """Compile the real .ino against firmware_sim/ and run it. Returns (lines, info)."""
    compiler = find_compiler()
    if compiler is None:
        return None, "no C++ compiler (g++/clang++) found"
    exe = os.path.join(workdir, "fw_sim" + (".exe" if os.name == "nt" else ""))
    command = [compiler, "-std=c++17", "-O1", "-I", SIM_DIR, "-x", "c++",
               INO_PATH, os.path.join(SIM_DIR, "sim_main.cpp"), "-o", exe]
    build = subprocess.run(command, capture_output=True, text=True)
    if build.returncode != 0:
        return None, "firmware build failed:\n" + build.stderr[-1500:]
    run = subprocess.run([exe, SCENARIO_PATH], capture_output=True, text=True, timeout=120)
    if run.returncode != 0:
        return None, "firmware simulation failed:\n" + run.stderr[-1500:]
    regs = next((line for line in run.stderr.splitlines() if line.startswith("[sim] regs:")), "")
    return run.stdout.splitlines(), {"regs": regs}


def check_stream(rep, gui, sc, lines, info, source):
    rep.section(f"2. Serial stream (source: {source})")
    status = [line for line in lines if line.startswith("#")]
    data_lines = [line for line in lines if line and not line.startswith("#")]
    parsed = [gui.parse_sample(line) for line in data_lines]
    bad = [line for line, sample in zip(data_lines, parsed) if sample is None or sample[1] is None]
    rep.check("every data line is 'ax,ay,az,gx,gy,gz,timestamp_us'", not bad,
              f"{len(data_lines)} lines, {len(bad)} malformed")
    rep.check("status messages use the '#' prefix and report calibration",
              any("Calibration complete" in line for line in status))
    if info and info.get("regs"):
        rep.check("firmware configured the sensor (+/-2 g, +/-250 deg/s, DLPF 44 Hz)",
                  "PWR_MGMT_1=0x00 CONFIG=0x03 GYRO_CONFIG=0x00 ACCEL_CONFIG=0x00" in info["regs"], info["regs"][6:])
    if bad or not parsed:
        return []

    rows = [(sample[0], sample[1]) for sample in parsed]     # (six values, timestamp_us)
    stamps = [ts for _, ts in rows]
    steps_ms = [(b - a) / 1000.0 for a, b in zip(stamps, stamps[1:])]
    rep.check("timestamps strictly increase", all(s > 0 for s in steps_ms))

    normal = [s for s in steps_ms if s < 15]
    mean_step = statistics.mean(normal)
    rep.check("sample rate is 100 Hz without drift", abs(mean_step - 10.0) < 0.05,
              f"mean period {mean_step:.3f} ms")
    rep.metric("Samples received", f"{len(rows)}")
    rep.metric("Mean sample period", f"{mean_step:.3f} ms ({1000 / mean_step:.2f} Hz)")

    if sc.i2c_fail:
        missing = round((sc.i2c_fail[1] - sc.i2c_fail[0]) * 100)
        gaps = [s for s in steps_ms if s >= 15]
        expected_gap = (missing + 1) * 10.0
        rep.check("simulated I2C failure: samples skipped, no garbage sent",
                  len(gaps) == 1 and abs(gaps[0] - expected_gap) < 1.0
                  and any("WARNING" in line for line in status),
                  f"gaps {gaps} ms, expected one gap of {expected_gap:.0f} ms")
        rep.metric("I2C failure handling", f"{missing} samples skipped, {expected_gap:.0f} ms gap visible in timestamps")

    still = [values for values, ts in rows if (ts - stamps[0]) / 1e6 < 1.5]
    means = [statistics.mean(v[i] for v in still) for i in range(6)]
    rep.check("calibration removes sensor bias at rest (|a| ~ 1 g, gyro ~ 0)",
              abs(means[0]) < 0.01 and abs(means[1]) < 0.01 and abs(means[2] - 1) < 0.01
              and all(abs(m) < 0.05 for m in means[3:]),
              "mean ax,ay,az = " + ",".join(f"{m:+.4f}" for m in means[:3]))
    return rows


# ------------------------------------------------------------ 3. processing
def check_processing(rep, gui, sc, rows):
    rep.section("3. Signal processing (calibration and accuracy against the known motion)")
    if not rows:
        rep.skip("signal processing", "no valid stream")
        return
    processor = gui.IMUProcessor()
    t0 = rows[0][1]
    previous_ts = None
    recal_requested = False
    recal_ref = (0.0, 0.0, 0.0)
    recal_time = None
    first_calibrated = None
    recal_done = None
    track = []                                  # (t, calibrated, pitch, roll, yaw)

    with contextlib.redirect_stdout(io.StringIO()):       # the processor prints calibration messages
        for values, ts in rows:
            t = (ts - t0) / 1e6
            dt = gui.compute_dt(previous_ts, ts)
            previous_ts = ts
            if sc.recalibrate_at is not None and not recal_requested and t >= sc.recalibrate_at:
                processor.reset_calibration(verbose=False)
                recal_requested = True
                recal_time = t
                recal_ref = sc.angles(t)               # pose that becomes the new zero
            out = processor.process(*values, dt=dt)
            pitch, roll, yaw = out[6], out[7], out[8]
            track.append((t, processor.calibrated, pitch, roll, yaw))
            if processor.calibrated:
                if first_calibrated is None:
                    first_calibrated = t
                if recal_requested and recal_done is None:
                    recal_done = t

    rep.check("auto-calibration completes at startup",
              first_calibrated is not None and first_calibrated <= MAX_CALIBRATION_TIME_S,
              f"done at {first_calibrated:.2f} s" if first_calibrated is not None else "never")
    rep.metric("Auto-calibration time", f"{first_calibrated:.2f} s" if first_calibrated is not None else "n/a")
    if recal_requested:
        took = None if recal_done is None else recal_done - recal_time
        rep.check("'Recalibrate' sets a new zero reference", took is not None and took <= MAX_CALIBRATION_TIME_S,
                  f"took {took:.2f} s" if took is not None else "never completed")
        rep.check("new zero reference equals the pose at the request",
                  abs(processor.roll_offset - recal_ref[0]) < 0.5 and abs(processor.pitch_offset - recal_ref[1]) < 0.5,
                  f"roll offset {processor.roll_offset:.2f} deg, expected {recal_ref[0]:.2f}")

    errors = {"hold": {"roll": [], "pitch": [], "yaw": []},
              "motion": {"roll": [], "pitch": [], "yaw": []}}
    for t, calibrated, pitch, roll, yaw in track:
        if not calibrated or t < MAX_CALIBRATION_TIME_S:
            continue                                        # angles are defined as 0 while calibrating
        ref = recal_ref if (recal_requested and t >= recal_time) else (0.0, 0.0, 0.0)
        true_roll, true_pitch, true_yaw = (a - b for a, b in zip(sc.angles(t), ref))
        kind = "hold" if sc.is_settled(t, SETTLE_MARGIN_S) else "motion"
        errors[kind]["roll"].append(abs(roll - true_roll))
        errors[kind]["pitch"].append(abs(pitch - true_pitch))
        errors[kind]["yaw"].append(abs(yaw - true_yaw))

    def worst_of(values):
        return max(values) if values else float("inf")        # no calibrated samples at all = failure

    for axis in ("roll", "pitch", "yaw"):
        worst = worst_of(errors["hold"][axis])
        rep.check(f"{axis}: error at rest <= {MAX_HOLD_ERROR} deg", worst <= MAX_HOLD_ERROR, f"max {worst:.2f} deg")
        rep.metric(f"Max {axis} error at rest", f"{worst:.2f} deg")
    limits = {"roll": MAX_MOTION_ERROR_ROLL_PITCH, "pitch": MAX_MOTION_ERROR_ROLL_PITCH, "yaw": MAX_MOTION_ERROR_YAW}
    for axis in ("roll", "pitch", "yaw"):
        worst = worst_of(errors["motion"][axis])
        rep.check(f"{axis}: error while rotating <= {limits[axis]:.0f} deg (filter delay)", worst <= limits[axis],
                  f"max {worst:.2f} deg")
        rep.metric(f"Max {axis} error while rotating", f"{worst:.2f} deg")


# ------------------------------------------------------------------ 4. GUI
class FakeSerial:
    """Minimal pyserial stand-in that delivers pre-split chunks of bytes."""

    def __init__(self, chunks):
        self.chunks = deque(chunks)

    @property
    def in_waiting(self):
        return len(self.chunks[0]) if self.chunks else 0

    def read(self, size):
        return self.chunks.popleft()

    def reset_input_buffer(self):
        pass

    def close(self):
        pass


_QT_APP = None


def check_gui(rep, gui, sc, lines, show=False):
    rep.section("4. GUI (real window, fake serial port)")
    try:
        from PyQt5.QtWidgets import QApplication
    except ImportError:
        rep.skip("GUI", "PyQt5 not installed")
        return
    if (sys.platform.startswith("linux") and not os.environ.get("DISPLAY")
            and not os.environ.get("WAYLAND_DISPLAY") and not os.environ.get("QT_QPA_PLATFORM")):
        rep.skip("GUI", "no display; on Linux run: xvfb-run -a python tests/run_tests.py --gui")
        return
    global _QT_APP
    _QT_APP = QApplication.instance()
    if _QT_APP is None:
        _QT_APP = QApplication(sys.argv[:1])      # module-level reference: must outlive every widget
    app = _QT_APP
    try:
        window = gui.IMUSimulator()
    except Exception as exc:                                    # e.g. no OpenGL support
        rep.skip("GUI", f"window could not be created: {exc}")
        return

    boot_garbage = [b"ets Jul 29 2019 12:21:46\r\n", b"rst:0x1 (POWERON_RESET),boot:0x13\r\n",
                    b"\xff\xfe\x00garbage\r\n"]                    # what an ESP32 prints when it boots
    payload = b"".join(boot_garbage) + "".join(line + "\r\n" for line in lines).encode()
    rng = random.Random(7)
    chunks, pos = [], 0
    while pos < len(payload):                                      # random chunk sizes split lines mid-way
        size = rng.randint(1, 200)
        chunks.append(payload[pos:pos + size])
        pos += size

    window.serial_port = FakeSerial(chunks)
    errors = []
    try:
        if show:                                                   # watch the replay in a real window
            window.show()
        step = 0
        while window.serial_port.chunks:
            window.read_serial_data()
            step += 1
            if show and step % 4 == 0:
                window.update_display()
                app.processEvents()
                time.sleep(0.02)
        window.update_display()
        app.processEvents()
    except Exception as exc:
        errors.append(repr(exc))

    data_rows = [gui.parse_sample(line) for line in lines if line and not line.startswith("#")]
    span = (data_rows[-1][1] - data_rows[0][1]) / 1e6 + gui.SAMPLE_PERIOD_S
    rep.check("no exceptions while processing the whole stream", not errors, "; ".join(errors))
    rep.check("incomplete lines are reassembled, boot garbage is rejected",
              window.invalid_line_count == len(boot_garbage) and window.serial_buffer == "",
              f"{window.invalid_line_count} rejected")
    rep.check("time axis follows the real timestamps", abs(window.time_counter - span) < 0.02,
              f"{window.time_counter:.3f} s vs {span:.3f} s")
    rep.check("status banner shows calibration complete", window._status_state == "ready")
    pitch, roll, yaw = window.latest_angles
    end_roll, end_pitch, end_yaw = sc.angles(span)       # the GUI test does not recalibrate
    rep.check("final angles match the final pose", max(abs(pitch - end_pitch), abs(roll - end_roll), abs(yaw - end_yaw)) < 1.0,
              f"pitch {pitch:+.2f}, roll {roll:+.2f}, yaw {yaw:+.2f} deg")
    window.close()


# --------------------------------------------------------------------- main
def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--source", choices=("auto", "firmware", "python"), default="auto",
                        help="serial data source: real firmware in simulation, or the Python generator")
    parser.add_argument("--show", action="store_true",
                        help="with --gui: display the window while the simulated data is replayed (~10 s)")
    parser.add_argument("--gui", action="store_true", help="also run the real GUI window (needs a display)")
    args = parser.parse_args()

    try:
        gui = load_gui_module()
    except ImportError as exc:
        print(f"Cannot import the GUI module ({exc}).\n"
              "Install the dependencies: pip install PyQt5 pyqtgraph pyopengl numpy pyserial")
        return 2

    rep = Report()
    scenario = load_scenario(SCENARIO_PATH)
    check_helpers(rep, gui)

    lines, info, source = None, None, None
    if args.source in ("auto", "firmware"):
        with tempfile.TemporaryDirectory() as workdir:
            lines, info = firmware_stream(workdir)
        if lines is not None:
            source = "real firmware compiled against a simulated MPU6050"
        elif args.source == "firmware":
            print(f"\nFirmware simulation not available: {info}")
            return 2
        else:
            print(f"\nNote: firmware simulation skipped ({info.splitlines()[0]}); using the Python generator.")
    if lines is None:
        lines, info, source = list(python_stream(scenario)), None, "Python generator (no firmware involved)"

    rows = check_stream(rep, gui, scenario, lines, info, source)
    check_processing(rep, gui, scenario, rows)
    if args.gui:
        check_gui(rep, gui, scenario, lines, show=args.show)

    print("\nMeasured values")
    for label, value in rep.metrics:
        print(f"  {label:<36} {value}")
    print(f"\nResult: {rep.passed} passed, {rep.failed} failed, {rep.skipped} skipped")
    return 1 if rep.failed else 0


if __name__ == "__main__":
    sys.exit(main())
