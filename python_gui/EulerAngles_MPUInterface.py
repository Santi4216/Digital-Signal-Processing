"""
MPU6050 IMU 3D Simulator - Enhanced Version with Auto-Calibration
=================================================================

Real-time GUI that reads MPU6050 data streamed by an ESP32 over a serial port,
filters it, estimates orientation and shows it in 3D plus live graphs.

Expected serial protocol (one sample per line, 115200 baud):

    ax,ay,az,gx,gy,gz,timestamp_us\\n

    ax, ay, az   : acceleration in g
    gx, gy, gz   : angular rate in deg/s
    timestamp_us : ESP32 micros() (32-bit, wraps every ~71.6 min); the
                   difference between samples is the real integration step.

Lines with only the first six fields (older firmware) are still accepted and
use the nominal 100 Hz period. Lines starting with '#' are firmware messages.

Processing pipeline:
    1. Per-channel Kalman filter (noise reduction).
    2. Still-detection based auto-calibration (zero reference for pitch/roll).
    3. Complementary filter (gyroscope + accelerometer) for roll and pitch.
    4. Gyroscope integration for yaw (drifts over time, no magnetometer).
"""

import math
import os
import sys
from collections import deque

# pyqtgraph picks whichever Qt binding it finds first (PyQt6/PySide6 before PyQt5).
# This application uses PyQt5, so pin pyqtgraph to it; otherwise a machine that also
# has PyQt6 or PySide6 installed crashes with "Must construct a QApplication...".
os.environ.setdefault("PYQTGRAPH_QT_LIB", "PyQt5")

import numpy as np
import pyqtgraph as pg
import pyqtgraph.opengl as gl
import serial
import serial.tools.list_ports
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QColor, QFont, QPalette
from PyQt5.QtWidgets import (QApplication, QComboBox, QGroupBox, QHBoxLayout,
                             QLabel, QMainWindow, QPushButton, QSplitter,
                             QTabWidget, QVBoxLayout, QWidget)

# ==================== CONFIGURATION ====================
BAUD_RATE = 115200
SERIAL_POLL_MS = 10             # How often the serial port is polled
DISPLAY_INTERVAL_MS = 33        # GUI refresh period (~30 FPS)
SAMPLE_PERIOD_S = 0.01          # Nominal period (100 Hz); fallback when no valid timestamp
MAX_POINTS = 500                # Samples kept for the live graphs
MAX_SERIAL_BUFFER = 4096        # Max characters kept while waiting for '\n'
TIMESTAMP_WRAP_US = 1 << 32     # micros() is a 32-bit counter
MAX_VALID_DT_S = 0.1            # Larger steps (ESP32 reset, serial gap) are ignored
FIELDS_WITH_TIMESTAMP = 7       # ax, ay, az, gx, gy, gz, timestamp_us
FIELDS_LEGACY = 6             # ax, ay, az, gx, gy, gz

CALIBRATION_SAMPLES = 50        # Consecutive still samples needed to calibrate
STILL_ACCEL_TOLERANCE_G = 0.15  # |norm(accel) - 1 g| allowed while "still"
STILL_GYRO_LIMIT_DPS = 2.0      # |gyro| allowed while "still"

SERIES_COLORS = ['#00eaff', '#ffb300', '#ff0055']
GAUGE_RADIUS = 120
GAUGE_NEEDLE_LENGTH = 105


def wrap_angle(angle):
    """Wrap an angle in degrees to the [-180, 180) range."""
    return (angle + 180.0) % 360.0 - 180.0


def parse_sample(line):
    """Parse one serial data line.

    Accepted formats:
        ax,ay,az,gx,gy,gz,timestamp_us   (current firmware)
        ax,ay,az,gx,gy,gz                (older firmware, no timestamp)

    Returns:
        (values, timestamp_us) where `values` is a list of six floats and
        `timestamp_us` is an int or None; or None if the line is invalid.
    """
    parts = line.split(',')
    if len(parts) not in (FIELDS_LEGACY, FIELDS_WITH_TIMESTAMP):
        return None
    try:
        values = [float(p) for p in parts[:6]]
        timestamp_us = int(parts[6]) if len(parts) == FIELDS_WITH_TIMESTAMP else None
    except ValueError:
        return None
    if not all(math.isfinite(v) for v in values):
        return None
    if timestamp_us is not None and not 0 <= timestamp_us < TIMESTAMP_WRAP_US:
        return None
    return values, timestamp_us


def compute_dt(prev_us, curr_us):
    """Return the time step in seconds between two micros() timestamps.

    Handles the 32-bit wrap-around. Returns None when there is no previous
    timestamp or the step is implausible (ESP32 reset, long serial gap), so
    the caller falls back to the nominal period.
    """
    if prev_us is None or curr_us is None:
        return None
    dt = ((curr_us - prev_us) % TIMESTAMP_WRAP_US) * 1e-6
    if 0.0 < dt <= MAX_VALID_DT_S:
        return dt
    return None


# ==================== KALMAN FILTER ====================
class KalmanFilter:
    """Minimal 1-D Kalman filter used to smooth a single sensor channel."""

    def __init__(self, process_variance, measurement_variance, estimation_error):
        self.process_variance = process_variance
        self.measurement_variance = measurement_variance
        self._initial_error = estimation_error
        self.estimation_error = estimation_error
        self.estimate = 0.0
        self._has_estimate = False

    def reset(self):
        """Forget the current estimate; the next sample re-seeds the filter."""
        self.estimation_error = self._initial_error
        self.estimate = 0.0
        self._has_estimate = False

    def update(self, measurement):
        """Feed one measurement and return the filtered value."""
        if not self._has_estimate:
            # Seed with the first measurement to avoid a start-up transient
            self.estimate = measurement
            self._has_estimate = True
            return self.estimate
        self.estimation_error += self.process_variance
        gain = self.estimation_error / (self.estimation_error + self.measurement_variance)
        self.estimate += gain * (measurement - self.estimate)
        self.estimation_error *= (1 - gain)
        return self.estimate


# ==================== IMU DATA PROCESSOR ====================
class IMUProcessor:
    """Filters raw IMU data and estimates roll, pitch and yaw (degrees).

    Angle convention (aerospace style):
        roll  : rotation about X, driven by gx, measured as atan2(ay, az)
        pitch : rotation about Y, driven by gy, measured as atan2(-ax, hypot(ay, az))
        yaw   : rotation about Z, driven by gz (gyro only, drifts)
    """

    ALPHA = 0.98               # Gyro weight in the complementary filter
    BIAS_ALPHA = 0.001         # Adaptation speed of the gyro bias estimate
    ACCEL_TRUST_TOLERANCE_G = 0.3
    LOW_TRUST_FACTOR = 0.1
    BIAS_GYRO_LIMIT_DPS = 2.0
    BIAS_ACCEL_TOLERANCE_G = 0.1

    def __init__(self):
        self.dt = SAMPLE_PERIOD_S
        self._filters = [KalmanFilter(0.001, 0.1, 1.0) for _ in range(6)]
        self.reset()

    def reset(self):
        """Full reset: Kalman filters, gyro bias, angles and calibration."""
        for kf in self._filters:
            kf.reset()
        self.gyro_bias_x = 0.0
        self.gyro_bias_y = 0.0
        self.gyro_bias_z = 0.0
        self.reset_calibration(verbose=False)

    def reset_calibration(self, verbose=True):
        """Discard the zero reference and recalibrate from the current pose.

        Kalman filters and the learned gyro bias are kept on purpose.
        """
        self.calibrated = False
        self.movement_detected = False
        self.pitch_offset = 0.0
        self.roll_offset = 0.0
        self.pitch = 0.0
        self.roll = 0.0
        self.yaw = 0.0
        self._still_count = 0
        self._sum_ax = 0.0
        self._sum_ay = 0.0
        self._sum_az = 0.0
        if verbose:
            print("Calibration reset - keep the sensor still...")

    # ---------- helpers ----------
    @staticmethod
    def _accel_roll(ay, az):
        return math.degrees(math.atan2(ay, az))

    @staticmethod
    def _accel_pitch(ax, ay, az):
        return math.degrees(math.atan2(-ax, math.hypot(ay, az)))

    def _calibration_step(self, ax, ay, az, gx, gy, gz, acc_magnitude):
        """Accumulate still samples; set the zero reference when enough are seen.

        The counter restarts on any movement, so the reference is always
        computed from an uninterrupted still window.
        """
        still = (abs(acc_magnitude - 1.0) <= STILL_ACCEL_TOLERANCE_G
                 and abs(gx) <= STILL_GYRO_LIMIT_DPS
                 and abs(gy) <= STILL_GYRO_LIMIT_DPS
                 and abs(gz) <= STILL_GYRO_LIMIT_DPS)
        self.movement_detected = not still
        if not still:
            self._still_count = 0
            self._sum_ax = self._sum_ay = self._sum_az = 0.0
            return

        self._still_count += 1
        self._sum_ax += ax
        self._sum_ay += ay
        self._sum_az += az
        if self._still_count < CALIBRATION_SAMPLES:
            return

        n = self._still_count
        ax_avg, ay_avg, az_avg = self._sum_ax / n, self._sum_ay / n, self._sum_az / n
        self.pitch_offset = self._accel_pitch(ax_avg, ay_avg, az_avg)
        self.roll_offset = self._accel_roll(ay_avg, az_avg)
        self.pitch = self.roll = self.yaw = 0.0
        self.calibrated = True
        print("Calibration complete.")
        print(f"   Offsets: Pitch={self.pitch_offset:.2f} deg, Roll={self.roll_offset:.2f} deg")
        print("   Initial pose set as (0, 0, 0) deg")

    # ---------- main entry point ----------
    def process(self, ax, ay, az, gx, gy, gz, dt=None):
        """Process one raw sample.

        `dt` is the time since the previous sample in seconds; if None the
        nominal period is used.

        Returns:
            (ax, ay, az, gx, gy, gz, pitch, roll, yaw) with filtered sensor
            values and fused angles in degrees. Angles are 0 until calibrated.
        """
        ax_f, ay_f, az_f, gx_f, gy_f, gz_f = (
            kf.update(v) for kf, v in zip(self._filters, (ax, ay, az, gx, gy, gz)))
        acc_magnitude = math.sqrt(ax_f ** 2 + ay_f ** 2 + az_f ** 2)

        if not self.calibrated:
            self._calibration_step(ax_f, ay_f, az_f, gx_f, gy_f, gz_f, acc_magnitude)
            return ax_f, ay_f, az_f, gx_f, gy_f, gz_f, 0.0, 0.0, 0.0

        # Gyro bias compensation (adaptive)
        gx_c = gx_f - self.gyro_bias_x
        gy_c = gy_f - self.gyro_bias_y
        gz_c = gz_f - self.gyro_bias_z

        # Reduce accelerometer influence when it is not measuring gravity only
        trust = 1.0
        if abs(acc_magnitude - 1.0) > self.ACCEL_TRUST_TOLERANCE_G:
            trust = self.LOW_TRUST_FACTOR
        adaptive_alpha = self.ALPHA + (1 - self.ALPHA) * (1 - trust)

        # Gyroscope integration
        dt = self.dt if dt is None else dt
        roll_gyro = self.roll + gx_c * dt
        pitch_gyro = self.pitch + gy_c * dt
        self.yaw = wrap_angle(self.yaw + gz_c * dt)

        # Complementary filter. The accelerometer error is wrapped so the
        # blend stays correct across the +/-180 deg discontinuity.
        if acc_magnitude > 0.01:
            roll_acc = wrap_angle(self._accel_roll(ay_f, az_f) - self.roll_offset)
            pitch_acc = wrap_angle(self._accel_pitch(ax_f, ay_f, az_f) - self.pitch_offset)
            roll_err = wrap_angle(roll_acc - roll_gyro)
            pitch_err = wrap_angle(pitch_acc - pitch_gyro)
        else:
            roll_err = pitch_err = 0.0  # No valid gravity vector: trust the gyro
        self.roll = wrap_angle(roll_gyro + (1 - adaptive_alpha) * roll_err)
        self.pitch = wrap_angle(pitch_gyro + (1 - adaptive_alpha) * pitch_err)

        # Adaptive gyro bias: learn only while the sensor is almost still
        if (abs(gx_c) < self.BIAS_GYRO_LIMIT_DPS
                and abs(gy_c) < self.BIAS_GYRO_LIMIT_DPS
                and abs(gz_c) < self.BIAS_GYRO_LIMIT_DPS
                and abs(acc_magnitude - 1.0) < self.BIAS_ACCEL_TOLERANCE_G):
            self.gyro_bias_x += self.BIAS_ALPHA * gx_c
            self.gyro_bias_y += self.BIAS_ALPHA * gy_c
            self.gyro_bias_z += self.BIAS_ALPHA * gz_c

        return ax_f, ay_f, az_f, gx_f, gy_f, gz_f, self.pitch, self.roll, self.yaw


# ==================== ENHANCED 3D VISUALIZATION ====================
class Enhanced3DWidget(gl.GLViewWidget):
    """3D view with world axes, a grid and an airplane model driven by Euler angles.

    NOTE: the model's nose points along +Y, but 'roll' rotates about X and
    'pitch' about Y. Make sure this matches how the sensor is mounted.
    """

    AXIS_LENGTH = 3.5
    MODEL_SCALE = 0.7   # Size of the airplane relative to the world axes and grid

    def __init__(self):
        super().__init__()
        self.setBackgroundColor('#0a0a0a')
        self.setCameraPosition(distance=8, elevation=20, azimuth=45)

        self.smoothing_factor = 0.3  # Higher = faster response
        self.current_pitch = 0.0
        self.current_roll = 0.0
        self.current_yaw = 0.0
        self._rotating_items = []

        self._create_world_axes()
        self._create_airplane_model()

    def _create_world_axes(self):
        """Draw the X (red), Y (green) and Z (blue) axes with arrow heads, plus a grid."""
        axes = (((1, 0, 0), (1, 0, 0, 1)),
                ((0, 1, 0), (0, 1, 0, 1)),
                ((0, 0, 1), (0, 0, 1, 1)))
        for direction, color in axes:
            end = np.array(direction, dtype=float) * self.AXIS_LENGTH
            line = gl.GLLinePlotItem(pos=np.array([[0, 0, 0], end]), color=color,
                                     width=4, antialias=True)
            self.addItem(line)
            self.addItem(self._create_arrow(end, direction, color))

        grid = gl.GLGridItem()
        grid.setSize(10, 10)
        grid.setSpacing(1, 1)
        grid.translate(0, 0, -2)
        self.addItem(grid)

    @staticmethod
    def _create_arrow(position, direction, color):
        """Build an arrow head (line segments) at `position` pointing along `direction`."""
        arrow_size = 0.3
        pos = np.array(position, dtype=float)
        dir_vec = np.array(direction, dtype=float)

        # Two vectors perpendicular to the arrow direction
        helper = [0, 0, 1] if abs(dir_vec[2]) < 0.9 else [1, 0, 0]
        perp1 = np.cross(dir_vec, helper)
        perp1 = perp1 / np.linalg.norm(perp1)
        perp2 = np.cross(dir_vec, perp1)

        base = pos - dir_vec * arrow_size
        points = np.array([
            pos, base + perp1 * arrow_size * 0.5,
            pos, base - perp1 * arrow_size * 0.5,
            pos, base + perp2 * arrow_size * 0.5,
            pos, base - perp2 * arrow_size * 0.5,
        ])
        return gl.GLLinePlotItem(pos=points, color=color, width=3, mode='lines')

    @staticmethod
    def _make_mesh(vertices, faces, rgb, alpha=1.0, smooth=False):
        """Create a lit, uniformly colored mesh.

        Face winding is corrected so every normal points away from the mesh centre,
        which keeps the shading consistent (all parts here are roughly convex).
        """
        vertices = np.asarray(vertices, dtype=float) * Enhanced3DWidget.MODEL_SCALE
        faces = np.asarray(faces, dtype=int).copy()
        centre = vertices.mean(axis=0)
        tri = vertices[faces]
        normals = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        outward = tri.mean(axis=1) - centre
        flip = np.einsum('ij,ij->i', normals, outward) < 0
        faces[flip] = faces[flip][:, [0, 2, 1]]
        mesh_data = gl.MeshData(vertexes=vertices, faces=faces)
        return gl.GLMeshItem(meshdata=mesh_data, color=(*rgb, alpha), smooth=smooth,
                             shader='balloon', drawEdges=False, glOptions='opaque')

    @staticmethod
    def _revolve(profile, center=(0.0, 0.0, 0.0), z_scale=1.0, segments=20):
        """Surface of revolution around the Y axis from (y, radius) pairs (nose to tail).

        Returns (vertices, faces). A radius of 0 at the first/last point closes the tip.
        """
        angles = np.linspace(0, 2 * np.pi, segments, endpoint=False)
        verts, rings = [], []
        for y, radius in profile:
            if radius <= 1e-9:
                rings.append([len(verts)])
                verts.append([center[0], center[1] + y, center[2]])
            else:
                rings.append(list(range(len(verts), len(verts) + segments)))
                for ang in angles:
                    verts.append([center[0] + radius * np.cos(ang),
                                  center[1] + y,
                                  center[2] + radius * np.sin(ang) * z_scale])
        faces = []
        for r0, r1 in zip(rings[:-1], rings[1:]):
            for i in range(segments):
                j = (i + 1) % segments
                if len(r0) == 1:
                    faces.append([r0[0], r1[j], r1[i]])
                elif len(r1) == 1:
                    faces.append([r0[i], r0[j], r1[0]])
                else:
                    faces.append([r0[i], r0[j], r1[j]])
                    faces.append([r0[i], r1[j], r1[i]])
        return np.array(verts), np.array(faces)

    @staticmethod
    def _prism(outline, z_bottom, z_top):
        """Extrude a convex 2D outline (x, y) between two heights into a closed solid."""
        n = len(outline)
        bottom = [[x, y, z_bottom] for x, y in outline]
        top = [[x, y, z_top] for x, y in outline]
        verts = np.array(bottom + top, dtype=float)
        faces = []
        for i in range(1, n - 1):                      # triangle fans for the two caps
            faces.append([0, i, i + 1])
            faces.append([n, n + i, n + i + 1])
        for i in range(n):                             # side walls
            j = (i + 1) % n
            faces.append([i, j, n + j])
            faces.append([i, n + j, n + i])
        return verts, np.array(faces)

    def _create_airplane_model(self):
        """Build a lit airplane (fuselage, canopy, swept wings, tail, engines)."""
        white, dark_glass = (0.92, 0.94, 0.97), (0.10, 0.22, 0.40)
        accent, engine_grey = (0.90, 0.25, 0.15), (0.35, 0.37, 0.42)

        # Fuselage: (y, radius) from nose to tail; the nose cone is pointed and the tail tapers.
        fuselage = self._revolve([(1.65, 0.0), (1.55, 0.07), (1.35, 0.15), (1.0, 0.21),
                                  (0.3, 0.23), (-0.5, 0.20), (-1.0, 0.13), (-1.35, 0.06),
                                  (-1.45, 0.0)], center=(0, 0, 0.0), z_scale=0.95)
        canopy = self._revolve([(1.15, 0.0), (1.05, 0.08), (0.80, 0.13), (0.45, 0.12),
                                (0.25, 0.0)], center=(0, 0, 0.14), z_scale=0.8)

        # Swept, tapered wings (outline points are (x, y)); mirrored for the left side.
        right_wing = [(0.18, 0.55), (1.65, -0.30), (1.65, -0.55), (0.18, -0.40)]
        left_wing = [(-x, y) for x, y in reversed(right_wing)]
        right_tail = [(0.10, -0.95), (0.70, -1.25), (0.70, -1.42), (0.10, -1.32)]
        left_tail = [(-x, y) for x, y in reversed(right_tail)]

        # Vertical fin: extrude in X using a (y, z) outline.
        fin_yz = [(-0.65, 0.12), (-1.22, 0.78), (-1.40, 0.78), (-1.35, 0.12)]
        fin_v = np.array([[x, y, z] for x in (-0.03, 0.03) for y, z in fin_yz], dtype=float)
        fin_f = []
        m = len(fin_yz)
        for i in range(1, m - 1):
            fin_f += [[0, i, i + 1], [m, m + i, m + i + 1]]
        for i in range(m):
            j = (i + 1) % m
            fin_f += [[i, j, m + j], [i, m + j, m + i]]

        parts = [
            self._make_mesh(*fuselage, white, smooth=True),
            self._make_mesh(*canopy, dark_glass, smooth=True),
            self._make_mesh(*self._prism(right_wing, -0.02, 0.03), accent),
            self._make_mesh(*self._prism(left_wing, -0.02, 0.03), accent),
            self._make_mesh(*self._prism(right_tail, 0.0, 0.025), accent),
            self._make_mesh(*self._prism(left_tail, 0.0, 0.025), accent),
            self._make_mesh(fin_v, np.array(fin_f), accent),
        ]
        for side in (-1, 1):                                    # one engine under each wing
            engine = self._revolve([(0.45, 0.0), (0.40, 0.07), (0.30, 0.09), (-0.15, 0.09),
                                    (-0.25, 0.05), (-0.28, 0.0)],
                                   center=(side * 0.62, 0.0, -0.08))
            parts.append(self._make_mesh(*engine, engine_grey, smooth=True))

        # --- Airplane body axes ---
        body_axes = [
            gl.GLLinePlotItem(pos=self.MODEL_SCALE * np.array([[-1.8, 0.3, 0.1], [1.8, 0.3, 0.1]]),
                              color=(1, 0, 0, 1), width=4),
            gl.GLLinePlotItem(pos=self.MODEL_SCALE * np.array([[0, -1.5, 0.1], [0, 1.8, 0.1]]),
                              color=(0, 1, 0, 1), width=4),
            gl.GLLinePlotItem(pos=self.MODEL_SCALE * np.array([[0, 0.3, -0.3], [0, 0.3, 0.8]]),
                              color=(0, 0, 1, 1), width=4),
        ]

        for item in parts + body_axes:
            self.addItem(item)
            self._rotating_items.append(item)

    @staticmethod
    def _smooth_angle(current, target, factor):
        """Move `current` toward `target` along the shortest arc (handles +/-180 wrap)."""
        return wrap_angle(current + wrap_angle(target - current) * factor)

    def update_orientation(self, pitch, roll, yaw):
        """Smoothly rotate the whole airplane toward the given Euler angles (degrees)."""
        f = self.smoothing_factor
        self.current_pitch = self._smooth_angle(self.current_pitch, pitch, f)
        self.current_roll = self._smooth_angle(self.current_roll, roll, f)
        self.current_yaw = self._smooth_angle(self.current_yaw, yaw, f)

        for item in self._rotating_items:
            item.resetTransform()
            item.rotate(self.current_roll, 1, 0, 0)    # Roll about X
            item.rotate(self.current_pitch, 0, 1, 0)   # Pitch about Y
            item.rotate(self.current_yaw, 0, 0, 1)     # Yaw about Z


# ==================== MAIN APPLICATION ====================
class IMUSimulator(QMainWindow):
    """Main window: serial connection, live graphs, Euler gauges and 3D view."""

    SENSOR_KEYS = ('ax', 'ay', 'az', 'gx', 'gy', 'gz')

    STATUS = {
        'disconnected': ("Disconnected. Select a port and click Connect.", '#aaaaaa'),
        'calibrating': ("⏳ Calibrating initial position... Keep the IMU still", '#ffb300'),
        'moving': ("⚠️ Motion detected! Keep the IMU completely still to calibrate.", '#ff0055'),
        'ready': ("✓ Calibration complete. IMU ready.", '#00eaff'),
    }

    def __init__(self):
        super().__init__()
        self.setWindowTitle("IMU MPU6050 3D Simulator - Enhanced Version")
        self.setGeometry(50, 50, 1800, 1000)

        # Data storage
        self.time_data = deque(maxlen=MAX_POINTS)
        self.series = {key: deque(maxlen=MAX_POINTS) for key in self.SENSOR_KEYS}
        self.time_counter = 0.0
        self.latest_angles = (0.0, 0.0, 0.0)  # (pitch, roll, yaw)

        # Serial connection
        self.serial_port = None
        self.is_connected = False
        self.serial_buffer = ""
        self.invalid_line_count = 0
        self.last_timestamp_us = None  # Previous micros() value from the ESP32

        # Widgets filled in by setup_ui()
        self.graph_lines = {}
        self.value_labels = {}
        self.euler_gauges = {}
        self._status_state = None

        self.imu_processor = IMUProcessor()

        self.setup_ui()
        self.apply_dark_theme()
        self.set_status_state('disconnected')

        self.serial_timer = QTimer()
        self.serial_timer.timeout.connect(self.read_serial_data)
        self.display_timer = QTimer()
        self.display_timer.timeout.connect(self.update_display)

    # ---------- UI construction ----------
    def setup_ui(self):
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        main_layout = QVBoxLayout(central_widget)
        main_layout.setSpacing(10)
        main_layout.setContentsMargins(10, 10, 10, 10)

        main_layout.addWidget(self.create_control_panel())

        splitter = QSplitter(Qt.Horizontal)

        # Left side: 3D visualization
        left_widget = QWidget()
        left_layout = QVBoxLayout(left_widget)
        left_layout.setSpacing(10)

        title_3d = QLabel("🎯 Real-Time 3D Visualization (auto-calibration on start)")
        title_3d.setFont(QFont("Arial", 13, QFont.Bold))
        title_3d.setAlignment(Qt.AlignCenter)
        title_3d.setStyleSheet("background: #23233a; padding: 8px; border-radius: 8px; "
                               "color: #00eaff; border: 2px solid #00eaff;")
        left_layout.addWidget(title_3d)

        self.status_label = QLabel()
        self.status_label.setFont(QFont("Arial", 14, QFont.Bold))
        self.status_label.setAlignment(Qt.AlignCenter)
        left_layout.addWidget(self.status_label)

        self.view_3d = Enhanced3DWidget()
        left_layout.addWidget(self.view_3d, stretch=1)
        splitter.addWidget(left_widget)

        # Right side: tabs with graphs and gauges
        right_widget = QWidget()
        right_layout = QVBoxLayout(right_widget)
        right_layout.setSpacing(10)
        self.tabs = QTabWidget()
        self.tabs.setStyleSheet('''
            QTabBar::tab { background: #23233a; color: #fff; font-weight: bold; padding: 8px 32px; min-width: 180px; min-height: 32px; border: 1px solid #23233a; border-bottom: none; }
            QTabBar::tab:selected { background: #181828; color: #00eaff; border: 2px solid #00eaff; border-bottom: none; }
            QTabWidget::pane { border: 2px solid #23233a; top: -1px; background: #181828; }
        ''')
        self.tabs.addTab(self.create_sensor_tab('Accelerometer (g)', ['ax', 'ay', 'az']),
                         "Accelerometer (MPU)")
        self.tabs.addTab(self.create_sensor_tab('Gyroscope (deg/s)', ['gx', 'gy', 'gz']),
                         "Gyroscope (MPU)")
        self.tabs.addTab(self.create_euler_gauges_tab(), "Euler Angles")
        right_layout.addWidget(self.tabs)
        splitter.addWidget(right_widget)

        splitter.setSizes([900, 900])
        main_layout.addWidget(splitter, stretch=1)

    def create_control_panel(self):
        panel = QGroupBox("Connection && Control")
        panel.setStyleSheet(
            "QGroupBox { font-size: 14px; font-weight: bold; color: #aaa; border: 1.5px solid #aaa; "
            "border-radius: 6px; margin-top: 8px; } "
            "QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 4px 0 4px; }")
        layout = QHBoxLayout(panel)

        self.port_combo = QComboBox()
        self.port_combo.setMinimumWidth(120)
        self.port_combo.setMinimumHeight(32)
        # Explicit colors: the native Windows style would otherwise draw white boxes.
        self.port_combo.setStyleSheet(
            "QComboBox { font-size: 14px; padding: 4px 8px; color: #ffffff; background: #2d2d3c; "
            "border: 1px solid #555; border-radius: 4px; } "
            "QComboBox QAbstractItemView { background: #23233a; color: #ffffff; "
            "selection-background-color: #2a82da; }")
        self.refresh_ports()

        button_style = (
            "QPushButton { font-size: 14px; font-weight: bold; padding: 4px 8px; color: #ffffff; "
            "background: #2d2d3c; border: 1px solid #555; border-radius: 4px; } "
            "QPushButton:hover { background: #3a3a52; } "
            "QPushButton:pressed { background: #23233a; }")
        self.refresh_btn = QPushButton("Refresh Ports")
        self.connect_btn = QPushButton("Connect")
        self.calibrate_btn = QPushButton("Recalibrate")
        for btn in (self.refresh_btn, self.connect_btn, self.calibrate_btn):
            btn.setMinimumWidth(120)
            btn.setMinimumHeight(32)
            btn.setStyleSheet(button_style)
        self.refresh_btn.clicked.connect(self.refresh_ports)
        self.connect_btn.clicked.connect(self.toggle_connection)
        self.calibrate_btn.clicked.connect(self.recalibrate)

        layout.addWidget(QLabel("<b>Serial Port:</b>"))
        layout.addWidget(self.port_combo)
        layout.addWidget(self.refresh_btn)
        layout.addWidget(self.connect_btn)
        layout.addWidget(self.calibrate_btn)
        layout.addStretch(1)
        return panel

    def create_sensor_tab(self, title, keys):
        """Create a tab with a live plot and large current-value labels."""
        widget = QWidget()
        layout = QVBoxLayout(widget)

        plot = pg.PlotWidget(title=title)
        plot.addLegend(labelTextColor='w', brush=pg.mkBrush(30, 30, 40, 200))
        plot.showGrid(x=True, y=True)
        plot.setLabel('bottom', 'Time', 's', color='w')
        plot.setLabel('left', title, color='w')
        for axis_name in ('bottom', 'left'):
            axis = plot.getAxis(axis_name)
            axis.setPen(pg.mkPen('w'))
            axis.setTextPen(pg.mkPen('w'))
        plot.setBackground('#181828')

        value_layout = QHBoxLayout()
        for i, key in enumerate(keys):
            self.graph_lines[key] = plot.plot(pen=pg.mkPen(SERIES_COLORS[i], width=2),
                                              name=key.upper())
            label = QLabel(f"{key.upper()}: 0.00")
            label.setStyleSheet(f"color: {SERIES_COLORS[i]}; font-size: 18px; "
                                "font-weight: bold; padding: 8px;")
            self.value_labels[key] = label
            value_layout.addWidget(label)

        layout.addWidget(plot)
        layout.addLayout(value_layout)
        return widget

    def create_gauge(self, title, color):
        """Create a circular gauge; returns (plot widget, needle item, value label)."""
        gauge = pg.PlotWidget()
        gauge.setFixedSize(260, 260)
        gauge.setBackground('#181828')
        gauge.hideAxis('bottom')
        gauge.hideAxis('left')
        gauge.hideButtons()
        gauge.setMouseEnabled(False, False)
        gauge.setAspectLocked(True)
        gauge.setRange(xRange=(-170, 170), yRange=(-170, 170), padding=0)

        theta = np.linspace(0, 2 * np.pi, 200)
        circle = pg.PlotDataItem(GAUGE_RADIUS * np.cos(theta), GAUGE_RADIUS * np.sin(theta),
                                 pen=pg.mkPen('#444', width=6))
        gauge.addItem(circle)

        needle = pg.PlotDataItem([0, 0], [0, GAUGE_NEEDLE_LENGTH],
                                 pen=pg.mkPen(color=color, width=10))
        gauge.addItem(needle)

        title_label = pg.TextItem(title, color=color, anchor=(0.5, 0.5))
        title_label.setPos(0, 150)
        gauge.addItem(title_label)

        value_label = pg.TextItem("0.0°", color=color, anchor=(0.5, 0.5))
        value_label.setPos(0, -150)
        gauge.addItem(value_label)
        return gauge, needle, value_label

    def create_euler_gauges_tab(self):
        widget = QWidget()
        layout = QHBoxLayout(widget)
        for name, color in zip(["Pitch", "Roll", "Yaw"], SERIES_COLORS):
            gauge, needle, value_label = self.create_gauge(name, color)
            self.euler_gauges[name.lower()] = (needle, value_label)
            layout.addWidget(gauge)
        return widget

    def apply_dark_theme(self):
        palette = QPalette()
        palette.setColor(QPalette.Window, QColor(24, 24, 40))
        palette.setColor(QPalette.WindowText, Qt.white)
        palette.setColor(QPalette.Base, QColor(18, 18, 40))
        palette.setColor(QPalette.AlternateBase, QColor(30, 30, 40))
        palette.setColor(QPalette.ToolTipBase, Qt.white)
        palette.setColor(QPalette.ToolTipText, Qt.white)
        palette.setColor(QPalette.Text, Qt.white)
        palette.setColor(QPalette.Button, QColor(45, 45, 60))
        palette.setColor(QPalette.ButtonText, Qt.white)
        palette.setColor(QPalette.BrightText, Qt.red)
        palette.setColor(QPalette.Link, QColor(42, 130, 218))
        palette.setColor(QPalette.Highlight, QColor(42, 130, 218))
        palette.setColor(QPalette.HighlightedText, Qt.black)
        QApplication.instance().setPalette(palette)

    # ---------- status ----------
    def set_status_message(self, text, color):
        self.status_label.setText(text)
        self.status_label.setStyleSheet(f"color: {color}; background: #23233a; "
                                        "padding: 8px; border-radius: 6px;")

    def set_status_state(self, state):
        """Update the status banner only when the state actually changes."""
        if state == self._status_state:
            return
        self._status_state = state
        self.set_status_message(*self.STATUS[state])

    # ---------- serial handling ----------
    def refresh_ports(self):
        """Repopulate the port list (call again after plugging in the ESP32)."""
        self.port_combo.clear()
        for port in serial.tools.list_ports.comports():
            self.port_combo.addItem(port.device)

    def toggle_connection(self):
        if self.is_connected:
            self.disconnect_serial()
            self.set_status_state('disconnected')
        else:
            self.connect_serial()

    def connect_serial(self):
        port = self.port_combo.currentText()
        if not port:
            self.set_status_message("No serial port selected.", '#ff0055')
            return
        try:
            self.serial_port = serial.Serial(port, BAUD_RATE, timeout=0.1)
        except (serial.SerialException, OSError, ValueError) as exc:
            print(f"Connection error: {exc}")
            self.serial_port = None
            self.set_status_message(f"Could not open {port}: {exc}", '#ff0055')
            return

        self.serial_port.reset_input_buffer()
        self.reset_session()
        self.is_connected = True
        self.connect_btn.setText("Disconnect")
        self.serial_timer.start(SERIAL_POLL_MS)
        self.display_timer.start(DISPLAY_INTERVAL_MS)

    def disconnect_serial(self):
        self.serial_timer.stop()
        self.display_timer.stop()
        if self.serial_port:
            try:
                self.serial_port.close()
            except (serial.SerialException, OSError) as exc:
                print(f"Error while closing port: {exc}")
        self.serial_port = None
        self.is_connected = False
        self.connect_btn.setText("Connect")

    def reset_session(self):
        """Clear buffers, graphs data and filter state for a fresh connection."""
        self.serial_buffer = ""
        self.invalid_line_count = 0
        self.last_timestamp_us = None
        self.time_counter = 0.0
        self.time_data.clear()
        for data in self.series.values():
            data.clear()
        self.latest_angles = (0.0, 0.0, 0.0)
        self.imu_processor.reset()
        self._status_state = None

    def recalibrate(self):
        """Restart calibration from the current pose."""
        self.imu_processor.reset_calibration()
        self.latest_angles = (0.0, 0.0, 0.0)
        self._status_state = None

    def read_serial_data(self):
        if not self.serial_port:
            return
        try:
            waiting = self.serial_port.in_waiting
            if not waiting:
                return
            chunk = self.serial_port.read(waiting).decode('utf-8', errors='ignore')
        except (serial.SerialException, OSError) as exc:
            # Typically the cable was unplugged: stop polling instead of
            # raising the same error every few milliseconds.
            print(f"Serial read error: {exc}")
            self.disconnect_serial()
            self.set_status_message("Serial connection lost.", '#ff0055')
            return

        *lines, self.serial_buffer = (self.serial_buffer + chunk).split('\n')
        if len(self.serial_buffer) > MAX_SERIAL_BUFFER:
            self.serial_buffer = ""  # Garbage without line breaks: discard it
        for line in lines:
            self.process_line(line.strip())

    def process_line(self, line):
        if not line:
            return
        if line.startswith('#'):
            # Status/diagnostic message from the ESP32 firmware (not data)
            print(f"[ESP32] {line[1:].strip()}")
            return
        sample = parse_sample(line)
        if sample is None:
            # ESP32 boot logs or partial lines end up here; report sparingly
            self.invalid_line_count += 1
            if self.invalid_line_count == 1 or self.invalid_line_count % 100 == 0:
                print(f"Warning: ignored malformed line #{self.invalid_line_count}: {line[:60]!r}")
            return

        values, timestamp_us = sample
        dt = compute_dt(self.last_timestamp_us, timestamp_us)
        self.last_timestamp_us = timestamp_us
        step = SAMPLE_PERIOD_S if dt is None else dt

        ax, ay, az, gx, gy, gz, pitch, roll, yaw = self.imu_processor.process(*values, dt=step)
        self.time_counter += step
        self.time_data.append(self.time_counter)
        for key, value in zip(self.SENSOR_KEYS, (ax, ay, az, gx, gy, gz)):
            self.series[key].append(value)
        self.latest_angles = (pitch, roll, yaw)

    # ---------- display ----------
    def update_display(self):
        """Refresh graphs, gauges, 3D model and status at a fixed GUI rate."""
        if not self.time_data:
            return
        self.update_graphs()
        pitch, roll, yaw = self.latest_angles
        self.update_euler_gauges(pitch, roll, yaw)
        self.view_3d.update_orientation(pitch, roll, yaw)

        if self.imu_processor.calibrated:
            self.set_status_state('ready')
        elif self.imu_processor.movement_detected:
            self.set_status_state('moving')
        else:
            self.set_status_state('calibrating')

    def update_graphs(self):
        t = list(self.time_data)
        for key, data in self.series.items():
            self.graph_lines[key].setData(t, list(data))
            self.value_labels[key].setText(f"{key.upper()}: {data[-1]:.2f}")

    def update_euler_gauges(self, pitch, roll, yaw):
        for name, value in zip(("pitch", "roll", "yaw"), (pitch, roll, yaw)):
            needle, value_label = self.euler_gauges[name]
            # 0 deg points up and positive angles rotate clockwise
            theta = math.radians(value)
            x = GAUGE_NEEDLE_LENGTH * math.sin(theta)
            y = GAUGE_NEEDLE_LENGTH * math.cos(theta)
            needle.setData([0, x], [0, y])
            value_label.setText(f"{value:.1f}°")

    def closeEvent(self, event):
        self.disconnect_serial()
        super().closeEvent(event)


if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = IMUSimulator()
    window.show()
    sys.exit(app.exec_())
