#!/usr/bin/env python3
import sys
import time
import threading
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QLabel, QLineEdit, QTabWidget, QSizePolicy, QFileDialog
)
from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QFont, QTextCursor

import rclpy

# Local imports
from scara_cfg_bridge.state_manager import ScaraState
from scara_cfg_bridge.kinematics import (
    calculate_inverse_kinematics,
    calculate_forward_kinematics,
    is_reachable,
    interpolate_cartesian_path,
)
from scara_cfg_bridge.config_store import (
    load_settings,
    save_settings,
    save_trajectory,
    load_trajectory,
)
from scara_cfg_bridge.velocity_worker import VelocityStreamingWorker
from scara_cfg_bridge.ros_node import ScaraRosNode

# PyQt5 UI panels and animations
from scara_cfg_bridge.gui_panels_pyqt import (
    PositionPanel, JogPanel, JointSpacePanel, CartesianIKPanel,
    ServoPanel, MotorConfigPanel, ActionPanel, LogPanel, AutomationLoopPanel
)
from scara_cfg_bridge.gui_animations import StatusPulsator, ScaraVisualizerWidget


class ScaraApp(QMainWindow):
    log_signal = pyqtSignal(str, str)
    playback_finished_signal = pyqtSignal()
    playback_progress_signal = pyqtSignal(str)
    learning_stopped_signal = pyqtSignal()

    MIN_HEIGHT_MM = 0.0
    MAX_HEIGHT_MM = 265.0
    MAX_SAFE_VY_RAW = 20.0  # 20 * 585.83 = 11,716 steps/s (prevents leadscrew pull-out stall)
    HOMING_GRACE_SEC = 45.0

    # Key mappings for keyboard jogging (matches physical WASD/QE control)
    _JOG_KEY_MAP = {
        Qt.Key_W: (0, 1, 0),
        Qt.Key_S: (0, -1, 0),
        Qt.Key_A: (-1, 0, 0),
        Qt.Key_D: (1, 0, 0),
        Qt.Key_Q: (0, 0, 1),
        Qt.Key_E: (0, 0, -1),
    }

    def __init__(self, settings_path=None):
        super().__init__()
        self.setWindowTitle("SCARA Robot Control Center")
        self.resize(1180, 780)
        self._settings_path = settings_path

        # Theme Color definitions
        self.BG = '#1e1e2e'
        self.BG_LIGHT = '#252538'
        self.BG_CARD = '#2a2a40'
        self.FG = '#cdd6f4'
        self.FG_DIM = '#7f849c'
        self.ACCENT = '#89b4fa'
        self.GREEN = '#a6e3a1'
        self.ORANGE = '#fab387'
        self.PURPLE = '#cba6f7'
        self.RED = '#f38ba8'
        self.YELLOW = '#f9e2af'

        # State management
        self.state_manager = ScaraState()
        self.ros_node = None
        self._held_keys = set()
        self._homing_cmd_ts = 0.0
        self._soft_limit_warn_ts = 0.0
        self._motion_cancel_event = threading.Event()
        self._motion_thread = None

        # Playout velocity worker thread
        self.velocity_worker = VelocityStreamingWorker(lambda: self.ros_node)

        # Setup main layouts
        self._apply_style()
        self._setup_ui()
        self._load_persisted_settings()

        # Live servo throttled timer (25 ms single-shot)
        self._servo_timer = QTimer(self)
        self._servo_timer.setSingleShot(True)
        self._servo_timer.setInterval(25)
        self._servo_timer.timeout.connect(self._flush_live_servos)

        # Status indicator pulsing animation
        self.pulsator = StatusPulsator(self.led_status, self.RED)
        self.pulsator.start()

        # Thread-safe signal connections
        self.log_signal.connect(self._log_slot)
        self.playback_finished_signal.connect(self._on_playback_finished)
        self.playback_progress_signal.connect(self._on_playback_progress)
        self.learning_stopped_signal.connect(self._on_learning_stopped)
        self.visualizer.target_clicked.connect(self._on_canvas_clicked)

        # Main UI update polling timer (running at 30Hz / 33ms)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self._update_ui)
        self.timer.start(33)

        self._log("PyQt5 Dashboard loaded successfully. Ready to connect to micro-ROS.", 'info')

    def set_ros_node(self, node):
        self.ros_node = node

    def _apply_style(self):
        self.setStyleSheet(f"""
            QMainWindow {{
                background-color: {self.BG};
            }}
            QFrame {{
                background-color: transparent;
            }}
            QTabWidget::pane {{
                border: 2px solid #313244;
                background-color: {self.BG_LIGHT};
                border-radius: 8px;
            }}
            QTabBar::tab {{
                background-color: #181825;
                color: {self.FG_DIM};
                border: 1px solid #313244;
                border-top-left-radius: 6px;
                border-top-right-radius: 6px;
                padding: 8px 16px;
                margin-right: 2px;
                font-weight: bold;
            }}
            QTabBar::tab:selected, QTabBar::tab:hover {{
                background-color: {self.BG_LIGHT};
                color: {self.ACCENT};
                border-bottom: 2px solid {self.ACCENT};
            }}
            QSlider::groove:horizontal {{
                height: 4px;
                background: #45475a;
                border-radius: 2px;
            }}
            QSlider::handle:horizontal {{
                background: {self.ACCENT};
                width: 12px;
                margin-top: -4px;
                margin-bottom: -4px;
                border-radius: 6px;
            }}
            QScrollBar:vertical {{
                border: none;
                background: #11111b;
                width: 10px;
                margin: 0;
            }}
            QScrollBar::handle:vertical {{
                background: #313244;
                min-height: 20px;
                border-radius: 5px;
            }}
            QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {{
                background: none;
            }}
        """)

    def _setup_ui(self):
        central_widget = QWidget(self)
        self.setCentralWidget(central_widget)

        main_layout = QVBoxLayout(central_widget)
        main_layout.setContentsMargins(12, 12, 12, 12)
        main_layout.setSpacing(10)

        # ── HEADER BAR ──
        header = QHBoxLayout()
        lbl_title = QLabel("SCARA Robot Dashboard")
        lbl_title.setFont(QFont("Segoe UI", 16, QFont.Bold))
        lbl_title.setStyleSheet(f"color: {self.ACCENT};")
        header.addWidget(lbl_title)

        lbl_jog_hint = QLabel("Jog: WASD / QE  |  Stop: SPACE  |  Emergency: ESC")
        lbl_jog_hint.setFont(QFont("Segoe UI", 9))
        lbl_jog_hint.setStyleSheet(f"color: {self.FG_DIM};")
        header.addWidget(lbl_jog_hint)
        header.addStretch()

        self.led_status = QLabel()
        self.led_status.setFixedSize(16, 16)
        self.led_status.setStyleSheet("background-color: #3f3f46; border-radius: 8px;")
        header.addWidget(self.led_status)

        self.lbl_conn = QLabel("● Disconnected")
        self.lbl_conn.setFont(QFont("Segoe UI", 10, QFont.Bold))
        self.lbl_conn.setStyleSheet(f"color: {self.RED}; margin-right: 15px;")
        header.addWidget(self.lbl_conn)

        self.lbl_robot_status = QLabel("● Status: IDLE")
        self.lbl_robot_status.setFont(QFont("Segoe UI", 10, QFont.Bold))
        self.lbl_robot_status.setStyleSheet(f"color: {self.GREEN}; margin-right: 15px;")
        header.addWidget(self.lbl_robot_status)

        main_layout.addLayout(header)

        # ── 3-COLUMN CONTENT PANEL ──
        content_layout = QHBoxLayout()
        content_layout.setSpacing(10)

        # Left Column
        left_col = QVBoxLayout()
        self.position_panel = PositionPanel(self, self)
        left_col.addWidget(self.position_panel)
        self.jog_panel = JogPanel(self, self)
        left_col.addWidget(self.jog_panel)
        content_layout.addLayout(left_col, 1)

        # Center Column
        center_col = QVBoxLayout()
        center_col.setSpacing(8)

        self.visualizer = ScaraVisualizerWidget(self)
        self.visualizer.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.visualizer.setMinimumHeight(350)
        center_col.addWidget(self.visualizer, 3)

        self.tabs = QTabWidget()
        self.target_panel = JointSpacePanel(self, self)
        self.tabs.addTab(self.target_panel, "Joint Targets")

        self.cartesian_panel = CartesianIKPanel(self, self)
        self.tabs.addTab(self.cartesian_panel, "Cartesian (IK)")

        self.auto_panel = AutomationLoopPanel(self, self)
        self.tabs.addTab(self.auto_panel, "Teach & Playback")

        self.servo_panel = ServoPanel(self, self)
        self.tabs.addTab(self.servo_panel, "Servo control")

        self.config_panel = MotorConfigPanel(self, self)
        self.tabs.addTab(self.config_panel, "Config Settings")

        center_col.addWidget(self.tabs, 2)
        content_layout.addLayout(center_col, 2)

        # Right Column
        right_col = QVBoxLayout()
        self.action_panel = ActionPanel(self, self)
        right_col.addWidget(self.action_panel)

        self.log_panel = LogPanel(self, self)
        right_col.addWidget(self.log_panel)
        content_layout.addLayout(right_col, 1)

        main_layout.addLayout(content_layout)

    def _load_persisted_settings(self):
        cfg = load_settings(self._settings_path)
        self.cartesian_panel.cart_entries['L1_mm'][0].setText(f"{cfg['L1_mm']:.1f}")
        self.cartesian_panel.cart_entries['L2_mm'][0].setText(f"{cfg['L2_mm']:.1f}")
        self.cartesian_panel.cart_entries['Off1_deg'][0].setText(f"{cfg['Off1_deg']:.1f}")
        self.cartesian_panel.cart_entries['Off2_deg'][0].setText(f"{cfg['Off2_deg']:.1f}")
        self.cartesian_panel.btn_up.setChecked(bool(cfg['elbow_up']))
        self.cartesian_panel.btn_down.setChecked(not bool(cfg['elbow_up']))

        self.target_panel.scale_entries['scale_j1'].setText(f"{cfg['scale_j1']:.3f}")
        self.target_panel.scale_entries['scale_j2'].setText(f"{cfg['scale_j2']:.3f}")
        self.target_panel.scale_entries['scale_z'].setText(f"{cfg['scale_z']:.3f}")

        self.jog_panel.slider.setValue(int(round(cfg['jog_speed'] * 10.0)))

        cfg_map = {
            'Speed X': int(round(cfg['speed_x'])),
            'Accel X': int(round(cfg['accel_x'])),
            'Speed Y': int(round(cfg['speed_y'])),
            'Accel Y': int(round(cfg['accel_y'])),
            'Speed Z': int(round(cfg['speed_z'])),
            'Accel Z': int(round(cfg['accel_z'])),
        }
        for name, val in cfg_map.items():
            entry, slider, _ = self.config_panel.cfg_vars[name]
            entry.setText(str(val))
            slider.blockSignals(True)
            slider.setValue(max(slider.minimum(), min(slider.maximum(), val)))
            slider.blockSignals(False)

    def _collect_settings(self):
        def _f(entry, fallback):
            try:
                return float(entry.text())
            except ValueError:
                return fallback

        return {
            'L1_mm': _f(self.cartesian_panel.cart_entries['L1_mm'][0], 200.0),
            'L2_mm': _f(self.cartesian_panel.cart_entries['L2_mm'][0], 150.0),
            'Off1_deg': _f(self.cartesian_panel.cart_entries['Off1_deg'][0], 0.0),
            'Off2_deg': _f(self.cartesian_panel.cart_entries['Off2_deg'][0], 0.0),
            'elbow_up': self.cartesian_panel.btn_up.isChecked(),
            'jog_speed': self.jog_panel.get_speed(),
            'scale_j1': max(1e-4, _f(self.target_panel.scale_entries['scale_j1'], 1.0)),
            'scale_j2': max(1e-4, _f(self.target_panel.scale_entries['scale_j2'], 1.0)),
            'scale_z': max(1e-4, _f(self.target_panel.scale_entries['scale_z'], 1.0)),
            'speed_x': _f(self.config_panel.cfg_vars['Speed X'][0], 8000.0),
            'accel_x': _f(self.config_panel.cfg_vars['Accel X'][0], 5000.0),
            'speed_y': _f(self.config_panel.cfg_vars['Speed Y'][0], 12000.0),
            'accel_y': _f(self.config_panel.cfg_vars['Accel Y'][0], 5000.0),
            'speed_z': _f(self.config_panel.cfg_vars['Speed Z'][0], 8000.0),
            'accel_z': _f(self.config_panel.cfg_vars['Accel Z'][0], 5000.0),
        }

    def _save_persisted_settings(self):
        save_settings(self._collect_settings(), self._settings_path)

    def _get_scales(self):
        def _parse(key):
            try:
                v = float(self.target_panel.scale_entries[key].text())
                return v if v > 1e-4 else 1.0
            except ValueError:
                return 1.0
        return _parse('scale_j1'), _parse('scale_j2'), _parse('scale_z')

    def _on_scale_edited(self):
        self._save_persisted_settings()
        s1, s2, sz = self._get_scales()
        self._log(f"Axis scales updated: J1={s1:.3f}, J2={s2:.3f}, Z={sz:.3f}", 'info')

    def _calibrate_axis_90(self, axis):
        cp = self.state_manager.get_state()['current_pos']
        raw = abs(cp['x']) if axis == 'j1' else abs(cp['z'])
        if raw < 1.0:
            self._log(
                f"Calibrate {axis.upper()} failed: Home first, then jog {axis.upper()} to physical 90°.",
                'error',
            )
            return
        new_scale = raw / 90.0
        key = 'scale_j1' if axis == 'j1' else 'scale_j2'
        self.target_panel.scale_entries[key].setText(f"{new_scale:.4f}")
        self._save_persisted_settings()
        self._log(
            f"Calibrated {axis.upper()}: 90° = {raw:.2f} raw -> Scale = {new_scale:.4f}",
            'success',
        )

    def _calibrate_axis_z_100(self):
        cp = self.state_manager.get_state()['current_pos']
        raw = abs(cp['y'])
        if raw < 1.0:
            self._log(
                "Calibrate Z failed: Home first, then jog Height Z up to physical 100 mm (10 cm).",
                'error',
            )
            return
        new_scale = raw / 100.0
        self.target_panel.scale_entries['scale_z'].setText(f"{new_scale:.4f}")
        self._save_persisted_settings()
        self._log(
            f"Calibrated Z: 100 mm = {raw:.2f} raw -> Scale = {new_scale:.4f}",
            'success',
        )

    # Live Servo Handlers (synced across ServoPanel & AutomationLoopPanel)
    def _on_servo_slider_changed(self, s1=None, s2=None):
        if s1 is not None:
            v1 = int(max(-90, min(90, round(s1))))
            for slider, lbl, txt in (
                (self.servo_panel.s1_slider, self.servo_panel.s1_val, f"{v1}"),
                (self.auto_panel.mini_s1_slider, self.auto_panel.mini_s1_val, f"{v1}°"),
            ):
                if slider.value() != v1:
                    slider.blockSignals(True)
                    slider.setValue(v1)
                    slider.blockSignals(False)
                lbl.setText(txt)
        if s2 is not None:
            v2 = int(max(0, min(100, round(s2))))
            for slider, lbl, txt in (
                (self.servo_panel.s2_slider, self.servo_panel.s2_val, f"{v2}"),
                (self.auto_panel.mini_s2_slider, self.auto_panel.mini_s2_val, f"{v2}%"),
            ):
                if slider.value() != v2:
                    slider.blockSignals(True)
                    slider.setValue(v2)
                    slider.blockSignals(False)
                lbl.setText(txt)

        cur_s1 = float(self.servo_panel.s1_slider.value())
        cur_s2 = float(self.servo_panel.s2_slider.value())
        self.state_manager.update_servos(cur_s1, cur_s2)

        if not self._servo_timer.isActive():
            self._servo_timer.start()

    def _flush_live_servos(self):
        cur_s1 = float(self.servo_panel.s1_slider.value())
        cur_s2 = float(self.servo_panel.s2_slider.value())
        self.state_manager.update_servos(cur_s1, cur_s2)
        if self.ros_node:
            self.ros_node.send_servos(cur_s1, cur_s2)

    # Interactive 2D canvas click handler
    def _on_canvas_clicked(self, x_mm, y_mm):
        x_entry, x_slider, _ = self.cartesian_panel.cart_entries['X_mm']
        y_entry, y_slider, _ = self.cartesian_panel.cart_entries['Y_mm']

        x_entry.setText(f"{x_mm:.1f}")
        y_entry.setText(f"{y_mm:.1f}")
        x_slider.blockSignals(True)
        x_slider.setValue(max(x_slider.minimum(), min(x_slider.maximum(), int(round(x_mm)))))
        x_slider.blockSignals(False)
        y_slider.blockSignals(True)
        y_slider.setValue(max(y_slider.minimum(), min(y_slider.maximum(), int(round(y_mm)))))
        y_slider.blockSignals(False)

        self.visualizer.set_target_cartesian(x_mm, y_mm)
        self.tabs.setCurrentWidget(self.cartesian_panel)

        try:
            L1 = float(self.cartesian_panel.cart_entries['L1_mm'][0].text())
            L2 = float(self.cartesian_panel.cart_entries['L2_mm'][0].text())
            reach = is_reachable(x_mm, y_mm, L1, L2)
            self._update_reach_label(reach)
            self._log(
                f"Canvas target selected: X={x_mm:.1f} mm, Y={y_mm:.1f} mm ({'Reachable' if reach else 'Out of reach'})",
                'info' if reach else 'warning',
            )
        except ValueError:
            pass

    def _update_reach_label(self, reach):
        if reach:
            self.cartesian_panel.lbl_reach.setText("Reachable")
            self.cartesian_panel.lbl_reach.setStyleSheet(f"color: {self.GREEN};")
        else:
            self.cartesian_panel.lbl_reach.setText("Out of reach")
            self.cartesian_panel.lbl_reach.setStyleSheet(f"color: {self.RED};")

    # Keyboard Jog Events
    def keyPressEvent(self, event):
        focused = self.focusWidget()
        if isinstance(focused, QLineEdit):
            super().keyPressEvent(event)
            return

        key = event.key()
        if key == Qt.Key_Space or key == Qt.Key_Escape:
            self._emergency()
            return

        # Live keyboard servo control (R/F = Wrist -/+5°, C/V = Gripper -/+5%)
        if key == Qt.Key_R:
            self._on_servo_slider_changed(s1=self.servo_panel.s1_slider.value() - 5)
            return
        if key == Qt.Key_F:
            self._on_servo_slider_changed(s1=self.servo_panel.s1_slider.value() + 5)
            return
        if key == Qt.Key_C:
            self._on_servo_slider_changed(s2=self.servo_panel.s2_slider.value() - 5)
            return
        if key == Qt.Key_V:
            self._on_servo_slider_changed(s2=self.servo_panel.s2_slider.value() + 5)
            return

        if key in self._JOG_KEY_MAP:
            if event.isAutoRepeat():
                return
            self._held_keys.add(key)
            self._recalc_jog()

    def keyReleaseEvent(self, event):
        focused = self.focusWidget()
        if isinstance(focused, QLineEdit):
            super().keyReleaseEvent(event)
            return

        key = event.key()
        if key in self._JOG_KEY_MAP:
            if event.isAutoRepeat():
                return
            self._held_keys.discard(key)
            self._recalc_jog()

    def _clamp_vertical_vel(self, vy):
        vy = max(-self.MAX_SAFE_VY_RAW, min(self.MAX_SAFE_VY_RAW, float(vy)))
        state = self.state_manager.get_state()
        if state['feedback_received']:
            _, _, s_z = self._get_scales()
            height_mm = state['current_pos']['y'] / s_z
            if vy > 0.0 and height_mm >= (self.MAX_HEIGHT_MM - 0.5):
                return 0.0
            if vy < 0.0 and height_mm <= (self.MIN_HEIGHT_MM + 0.2):
                return 0.0
        return vy

    def _recalc_jog(self):
        if not self.ros_node:
            return
        if not self._held_keys:
            self.velocity_worker.set_jog(False)
            return

        spd = self.jog_panel.get_speed()
        vx, vy, vz = 0.0, 0.0, 0.0
        for k in self._held_keys:
            dx, dy, dz = self._JOG_KEY_MAP[k]
            vx += dx * spd
            vy += dy * spd
            vz += dz * spd

        vy = self._clamp_vertical_vel(vy)
        self.velocity_worker.set_jog(True, vx, vy, vz)

    def _jog_start(self, x, y, z):
        if not self.ros_node:
            return
        spd = self.jog_panel.get_speed()
        vy = self._clamp_vertical_vel(y * spd)
        self.velocity_worker.set_jog(True, x * spd, vy, z * spd)

    def _jog_stop(self):
        self._held_keys.clear()
        self.velocity_worker.set_jog(False)

    def _cancel_active_motion(self):
        self._motion_cancel_event.set()
        if self._motion_thread and self._motion_thread.is_alive():
            self._motion_thread.join(timeout=0.3)
        self._motion_cancel_event.clear()

    def _move_to_raw_target(self, raw_x, raw_y, raw_z):
        """
        Routes to native firmware /scara/target_position when within firmware bounds,
        or uses smooth 30Hz closed-loop /scara/cmd_vel when scaled beyond firmware bounds.
        """
        self._cancel_active_motion()
        if (0.0 <= raw_x <= 360.0) and (-180.0 <= raw_y <= 180.0) and (0.0 <= raw_z <= 1200.0):
            self.ros_node.send_target(raw_x, raw_y, raw_z)
        else:
            self._motion_thread = threading.Thread(
                target=self._run_closed_loop_goto,
                args=(raw_x, raw_y, raw_z),
                daemon=True,
            )
            self._motion_thread.start()

    def _run_closed_loop_goto(self, tx, ty, tz):
        try:
            deadline = time.monotonic() + 15.0
            while not self._motion_cancel_event.is_set() and self.ros_node and time.monotonic() < deadline:
                cp = self.state_manager.get_state()['current_pos']
                ex = tx - cp['x']
                ey = ty - cp['y']
                ez = tz - cp['z']
                if abs(ex) < 0.2 and abs(ey) < 0.2 and abs(ez) < 0.5:
                    break
                vx = max(-60.0, min(60.0, 2.2 * ex))
                vy = max(-40.0, min(40.0, 2.2 * ey))
                vz = max(-350.0, min(350.0, 2.2 * ez))
                self.ros_node.send_velocity(vx, vy, vz)
                time.sleep(0.033)
        finally:
            if self.ros_node:
                self.ros_node.send_velocity(0.0, 0.0, 0.0)

    # Action triggers mapped to ROS node
    def _send_cartesian_target(self):
        if not self.ros_node:
            return
        try:
            x_cart = float(self.cartesian_panel.cart_entries['X_mm'][0].text())
            y_cart = float(self.cartesian_panel.cart_entries['Y_mm'][0].text())
            z_mm = float(self.cartesian_panel.cart_entries['Z_mm'][0].text())
            if z_mm < self.MIN_HEIGHT_MM or z_mm > self.MAX_HEIGHT_MM:
                z_mm = max(self.MIN_HEIGHT_MM, min(self.MAX_HEIGHT_MM, z_mm))
                self._log(f"Height Z clamped to safe range [{self.MIN_HEIGHT_MM:.0f}..{self.MAX_HEIGHT_MM:.0f}] mm -> {z_mm:.1f} mm", 'warning')
            L1 = float(self.cartesian_panel.cart_entries['L1_mm'][0].text())
            L2 = float(self.cartesian_panel.cart_entries['L2_mm'][0].text())
            off1 = float(self.cartesian_panel.cart_entries['Off1_deg'][0].text())
            off2 = float(self.cartesian_panel.cart_entries['Off2_deg'][0].text())
            elbow_up = self.cartesian_panel.btn_up.isChecked()

            th1_deg, th2_deg = calculate_inverse_kinematics(x_cart, y_cart, L1, L2, elbow_up)
            self._update_reach_label(True)
            self._save_persisted_settings()

            j1_target = th1_deg - off1
            j2_target = th2_deg - off2
            if -2.0 <= j1_target < 0.0:
                j1_target = 0.0
            if -2.0 <= j2_target < 0.0:
                j2_target = 0.0

            if j1_target < -2.0 or j2_target < -2.0:
                self._log(
                    f"IK angle (J1={j1_target:.1f}°, J2={j2_target:.1f}°) is negative (past Home switch). "
                    f"Toggle Elbow UP/DOWN or adjust Off1/Off2.",
                    'error',
                )
                return

            s_j1, s_j2, s_z = self._get_scales()

            if self.cartesian_panel.chk_linear.isChecked():
                cp = self.state_manager.get_state()['current_pos']
                sx, sy = calculate_forward_kinematics((cp['x'] / s_j1) + off1, (cp['z'] / s_j2) + off2, L1, L2)
                sz = cp['y'] / s_z
                waypoints = interpolate_cartesian_path(
                    (sx, sy, sz), (x_cart, y_cart, z_mm),
                    L1, L2, off1=off1, off2=off2, elbow_up=elbow_up, step_mm=5.0
                )
                raw_pts = []
                for w_th1, w_th2, w_pz in waypoints:
                    if w_th1 < -2.0 or w_th2 < -2.0:
                        self._log("Linear path crosses negative joint angle; aborting.", 'error')
                        return
                    raw_pts.append((max(0.0, w_th1) * s_j1, w_pz * s_z, max(0.0, w_th2) * s_j2))

                self._cancel_active_motion()
                self.visualizer.set_target_cartesian(x_cart, y_cart)
                self._motion_thread = threading.Thread(
                    target=self._run_linear_velocity_path, args=(raw_pts,), daemon=True
                )
                self._motion_thread.start()
                self._log(
                    f"Linear IK Path started to ({x_cart:.1f}, {y_cart:.1f}, Z={z_mm:.1f}) [{len(raw_pts)} steps]",
                    'success',
                )
            else:
                raw_x = j1_target * s_j1
                raw_y = z_mm * s_z
                raw_z = j2_target * s_j2
                self._move_to_raw_target(raw_x, raw_y, raw_z)
                self.visualizer.set_target_cartesian(x_cart, y_cart)
                self._log(
                    f"Cartesian Target X={x_cart} Y={y_cart} Z={z_mm} -> "
                    f"J1={j1_target:.2f}° J2={j2_target:.2f}° (Scales: {s_j1:.3f}, {s_j2:.3f})",
                    'success',
                )

        except ValueError as ex:
            self._update_reach_label(False)
            self._log(f"IK Limit Error: {str(ex)}", 'error')

    def _run_linear_velocity_path(self, raw_pts):
        try:
            for rx, ry, rz in raw_pts:
                deadline = time.monotonic() + 2.0
                while not self._motion_cancel_event.is_set() and self.ros_node and time.monotonic() < deadline:
                    cp = self.state_manager.get_state()['current_pos']
                    ex = rx - cp['x']
                    ey = ry - cp['y']
                    ez = rz - cp['z']
                    if abs(ex) < 1.0 and abs(ey) < 1.0 and abs(ez) < 2.0:
                        break
                    vx = max(-60.0, min(60.0, 2.5 * ex))
                    vy = max(-40.0, min(40.0, 2.5 * ey))
                    vz = max(-350.0, min(350.0, 2.5 * ez))
                    self.ros_node.send_velocity(vx, vy, vz)
                    time.sleep(0.033)
                if self._motion_cancel_event.is_set() or not self.ros_node:
                    return
        finally:
            if self.ros_node:
                self.ros_node.send_velocity(0.0, 0.0, 0.0)

    def _send_target(self):
        if not self.ros_node:
            return
        try:
            j1 = float(self.target_panel.target_entries['J1_deg'][0].text())
            j2 = float(self.target_panel.target_entries['J2_deg'][0].text())
            hz = float(self.target_panel.target_entries['Height_mm'][0].text())
            if hz < self.MIN_HEIGHT_MM or hz > self.MAX_HEIGHT_MM:
                hz = max(self.MIN_HEIGHT_MM, min(self.MAX_HEIGHT_MM, hz))
                self._log(f"Height Z clamped to safe range [{self.MIN_HEIGHT_MM:.0f}..{self.MAX_HEIGHT_MM:.0f}] mm -> {hz:.1f} mm", 'warning')
            s_j1, s_j2, s_z = self._get_scales()
            raw_x = j1 * s_j1
            raw_y = hz * s_z
            raw_z = j2 * s_j2
            self._move_to_raw_target(raw_x, raw_y, raw_z)
            self._log(
                f"Joint Target sent: J1={j1:.1f}° J2={j2:.1f}° Height={hz:.1f}mm "
                f"(Raw: {raw_x:.1f}, {raw_y:.1f}, {raw_z:.1f})",
                'info',
            )
        except ValueError:
            self._log("Input Error: Please enter valid numeric values.", 'error')

    def _send_servos(self):
        self._flush_live_servos()

    def _send_cmd(self, cmd):
        if not self.ros_node:
            return
        if cmd == 'HOMING':
            self._homing_cmd_ts = time.time()
        self.ros_node.send_command(cmd)
        tag = 'warning' if cmd == 'HOMING' else 'info'
        self._log(f"Command: {cmd}", tag)

    def _emergency(self):
        self._homing_cmd_ts = 0.0
        self._cancel_active_motion()
        self.auto_panel.is_playing = False
        self.auto_panel.is_learning = False
        self._held_keys.clear()
        self.velocity_worker.emergency_stop()
        self._on_learning_stopped()
        self._on_playback_finished()
        if self.ros_node:
            self.ros_node.stop_all()
        self._log("EMERGENCY STOP triggered!", 'error')

    def _send_config(self):
        if not self.ros_node:
            return
        try:
            sx = float(self.config_panel.cfg_vars['Speed X'][0].text())
            ax = float(self.config_panel.cfg_vars['Accel X'][0].text())
            sy = float(self.config_panel.cfg_vars['Speed Y'][0].text())
            ay = float(self.config_panel.cfg_vars['Accel Y'][0].text())
            sz = float(self.config_panel.cfg_vars['Speed Z'][0].text())
            az = float(self.config_panel.cfg_vars['Accel Z'][0].text())
            self.ros_node.send_config(sx, ax, sy, ay, sz, az)
            self._save_persisted_settings()
            self._log(
                f"Config applied: X(spd:{sx:.0f}, acc:{ax:.0f}) "
                f"Y(spd:{sy:.0f}, acc:{ay:.0f}) Z(spd:{sz:.0f}, acc:{az:.0f})",
                'success',
            )
        except ValueError:
            self._log("Config Input Error: Please enter valid numeric values.", 'error')

    # Thread-Safe Logging System
    def _log(self, msg, tag='info'):
        self.log_signal.emit(msg, tag)

    def _log_slot(self, msg, tag):
        ts = time.strftime("%H:%M:%S")
        color_map = {
            'success': self.GREEN,
            'warning': self.ORANGE,
            'error': self.RED,
            'info': self.ACCENT,
        }
        color = color_map.get(tag, self.FG)
        html = f"<span style='color: {self.FG_DIM};'>[{ts}]</span> <span style='color: {color};'>{msg}</span>"
        self.log_panel.log_text.append(html)
        self.log_panel.log_text.moveCursor(QTextCursor.End)

    def _clear_log(self):
        self.log_panel.log_text.clear()

    # ── Automation Panel Loop Logic ──
    def _refresh_recorded_overlay(self):
        try:
            L1 = float(self.cartesian_panel.cart_entries['L1_mm'][0].text())
            L2 = float(self.cartesian_panel.cart_entries['L2_mm'][0].text())
            off1 = float(self.cartesian_panel.cart_entries['Off1_deg'][0].text())
            off2 = float(self.cartesian_panel.cart_entries['Off2_deg'][0].text())
            s_j1, s_j2, _ = self._get_scales()
            pts_xy = [
                calculate_forward_kinematics((wp['x'] / s_j1) + off1, (wp['z'] / s_j2) + off2, L1, L2)
                for wp in self.auto_panel.recorded_path
            ]
            self.visualizer.set_recorded_path(pts_xy)
        except Exception:
            pass

    @staticmethod
    def _smooth_recorded_path(path):
        if len(path) < 3:
            return path
        smoothed = [dict(path[0])]
        for i in range(1, len(path) - 1):
            p_prev, p_curr, p_next = path[i - 1], path[i], path[i + 1]
            wp = dict(p_curr)
            for k in ('x', 'y', 'z'):
                wp[k] = 0.25 * p_prev[k] + 0.5 * p_curr[k] + 0.25 * p_next[k]
            smoothed.append(wp)
        smoothed.append(dict(path[-1]))
        return smoothed

    def auto_panel_start_learn(self):
        if self.auto_panel.is_learning:
            return
        if self.auto_panel.is_playing:
            self._log("Cannot learn while trajectory playback is active.", 'error')
            return

        self.auto_panel.recorded_path.clear()
        self.visualizer.set_recorded_path([])
        self.auto_panel.is_learning = True

        self.auto_panel.start_learn_btn.setEnabled(False)
        self.auto_panel.stop_learn_btn.setEnabled(True)
        self.auto_panel.start_loop_btn.setEnabled(False)

        self.auto_panel.status_lbl.setText("Status: RECORDING")
        self.auto_panel.status_lbl.setStyleSheet(f"color: {self.GREEN}; font-weight: bold;")
        self.auto_panel.points_lbl.setText("Recorded Points: 0")
        self.auto_panel.progress_lbl.setText("Playback Progress: N/A")

        self.learning_thread = threading.Thread(target=self._learning_runner, daemon=True)
        self.learning_thread.start()

    def auto_panel_stop_learn(self):
        if not self.auto_panel.is_learning:
            return
        self.auto_panel.is_learning = False

    def _on_learning_stopped(self):
        self.auto_panel.start_learn_btn.setEnabled(True)
        self.auto_panel.stop_learn_btn.setEnabled(False)
        self.auto_panel.start_loop_btn.setEnabled(not self.auto_panel.is_playing)
        self.auto_panel.status_lbl.setText("Status: IDLE")
        self.auto_panel.status_lbl.setStyleSheet(f"color: {self.FG};")
        self._refresh_recorded_overlay()

    def _learning_runner(self):
        self._log("Learning trajectory started (20Hz smooth capture). Move robot / servos...", 'warning')
        record_servos = self.auto_panel.chk_record_servos.isChecked()
        t0 = time.monotonic()
        pending_anchor = None
        last_logged_servos = None

        def _make_wp(st_dict, rel_t):
            cp = st_dict['current_pos']
            sp = st_dict['servo_pos']
            return {
                't': rel_t,
                'x': cp['x'],
                'y': cp['y'],
                'z': cp['z'],
                's1': sp['s1'] if record_servos else 0.0,
                's2': sp['s2'] if record_servos else 0.0,
            }

        try:
            # Capture initial waypoint immediately if feedback is already live
            init_state = self.state_manager.get_state()
            if init_state['feedback_received']:
                init_wp = _make_wp(init_state, 0.0)
                self.auto_panel.recorded_path.append(init_wp)
                last_logged_servos = (init_wp['s1'], init_wp['s2'])

            while self.auto_panel.is_learning:
                state = self.state_manager.get_state()
                if state['feedback_received']:
                    wp = _make_wp(state, time.monotonic() - t0)
                    last = self.auto_panel.recorded_path[-1] if self.auto_panel.recorded_path else None
                    pos_changed = (
                        last is None
                        or abs(last['x'] - wp['x']) > 0.03
                        or abs(last['y'] - wp['y']) > 0.03
                        or abs(last['z'] - wp['z']) > 0.03
                    )
                    servo_changed = (
                        last is None
                        or (record_servos and (abs(last['s1'] - wp['s1']) >= 0.5 or abs(last['s2'] - wp['s2']) >= 0.5))
                    )
                    if pos_changed or servo_changed:
                        if pending_anchor is not None:
                            self.auto_panel.recorded_path.append(pending_anchor)
                            pending_anchor = None
                        self.auto_panel.recorded_path.append(wp)
                        cur_servos = (wp['s1'], wp['s2'])
                        if servo_changed and cur_servos != last_logged_servos:
                            last_logged_servos = cur_servos
                            self._log(
                                f"Rec Servo Pt #{len(self.auto_panel.recorded_path)}: "
                                f"Wrist={wp['s1']:.0f}° Gripper={wp['s2']:.0f}%",
                                'info',
                            )
                        elif len(self.auto_panel.recorded_path) % 10 == 1:
                            self._log(
                                f"Rec Point #{len(self.auto_panel.recorded_path)}: "
                                f"J1={wp['x']:.1f} J2={wp['z']:.1f} H={wp['y']:.1f}",
                                'info',
                            )
                    else:
                        pending_anchor = wp
                time.sleep(0.05)

            # Append final endpoint snapshot so final dwell & servo state are never lost
            end_state = self.state_manager.get_state()
            if end_state['feedback_received']:
                end_wp = _make_wp(end_state, time.monotonic() - t0)
                if not self.auto_panel.recorded_path or end_wp['t'] > self.auto_panel.recorded_path[-1]['t'] + 0.02:
                    self.auto_panel.recorded_path.append(end_wp)
        finally:
            self.auto_panel.recorded_path = self._smooth_recorded_path(self.auto_panel.recorded_path)
            self._log(f"Learning stopped. Waypoints: {len(self.auto_panel.recorded_path)}", 'success')
            self.learning_stopped_signal.emit()

    def auto_panel_start_loop(self):
        if self.auto_panel.is_playing:
            return
        if self.auto_panel.is_learning:
            self._log("Cannot replay while learning is active.", 'error')
            return
        if not self.auto_panel.recorded_path:
            self._log("No recorded path found. Learn a path first.", 'warning')
            return

        self.auto_panel.is_playing = True
        self.auto_panel.start_learn_btn.setEnabled(False)
        self.auto_panel.start_loop_btn.setEnabled(False)
        self.auto_panel.stop_loop_btn.setEnabled(True)

        self.playback_thread = threading.Thread(target=self._playback_runner, daemon=True)
        self.playback_thread.start()

    def auto_panel_stop_loop(self):
        if not self.auto_panel.is_playing:
            return
        self.auto_panel.is_playing = False
        self._log("Replay Loop termination requested.", 'warning')

    def _on_playback_progress(self, text):
        self.auto_panel.progress_lbl.setText(text)

    def _on_playback_finished(self):
        self.auto_panel.is_playing = False
        self.auto_panel.start_learn_btn.setEnabled(True)
        self.auto_panel.start_loop_btn.setEnabled(True)
        self.auto_panel.stop_loop_btn.setEnabled(False)
        self.auto_panel.progress_lbl.setText("Playback Progress: IDLE")

    @staticmethod
    def _sample_trajectory(path_pts, tau, total_dur, reverse=False):
        """Returns interpolated (rx, ry, rz, ff_vx, ff_vy, ff_vz, s1, s2, seg_idx)."""
        n = len(path_pts)
        if n == 1:
            p = path_pts[0]
            return p['x'], p['y'], p['z'], 0.0, 0.0, 0.0, p.get('s1', 0.0), p.get('s2', 0.0), 0

        t_eff = max(0.0, min(total_dur, (total_dur - tau) if reverse else tau))
        t0 = path_pts[0].get('t', 0.0)
        sign = -1.0 if reverse else 1.0

        for i in range(n - 1):
            ti = path_pts[i].get('t', i * 0.05) - t0
            tj = path_pts[i + 1].get('t', (i + 1) * 0.05) - t0
            if tj <= ti:
                tj = ti + 0.05
            if t_eff <= tj or i == n - 2:
                dt_seg = max(0.02, tj - ti)
                frac = max(0.0, min(1.0, (t_eff - ti) / dt_seg))
                p0, p1 = path_pts[i], path_pts[i + 1]
                rx = p0['x'] + (p1['x'] - p0['x']) * frac
                ry = p0['y'] + (p1['y'] - p0['y']) * frac
                rz = p0['z'] + (p1['z'] - p0['z']) * frac
                ff_vx = sign * (p1['x'] - p0['x']) / dt_seg
                ff_vy = sign * (p1['y'] - p0['y']) / dt_seg
                ff_vz = sign * (p1['z'] - p0['z']) / dt_seg
                s1 = p0.get('s1', 0.0) + (p1.get('s1', 0.0) - p0.get('s1', 0.0)) * frac
                s2 = p0.get('s2', 0.0) + (p1.get('s2', 0.0) - p0.get('s2', 0.0)) * frac
                return rx, ry, rz, ff_vx, ff_vy, ff_vz, s1, s2, i

        p = path_pts[-1]
        return p['x'], p['y'], p['z'], 0.0, 0.0, 0.0, p.get('s1', 0.0), p.get('s2', 0.0), n - 1

    def _playback_runner(self):
        try:
            path_snapshot = list(self.auto_panel.recorded_path)
            n_points = len(path_snapshot)
            if n_points == 0 or not self.ros_node:
                return

            # Normalize relative timestamps if missing or non-monotonic
            base_t = path_snapshot[0].get('t', 0.0)
            norm_path = []
            prev_t = -0.05
            for idx, pt in enumerate(path_snapshot):
                t_rel = max(prev_t + 0.02, pt.get('t', idx * 0.05) - base_t)
                prev_t = t_rel
                norm_path.append({**pt, 't': t_rel})
            total_dur = max(0.1, norm_path[-1]['t'])

            self._log("Replay sync: Moving smoothly to start point...", 'warning')
            start_pt = norm_path[0]
            replay_servos = self.auto_panel.chk_record_servos.isChecked()
            last_servos = None
            if replay_servos:
                last_servos = (round(start_pt.get('s1', 0.0)), round(start_pt.get('s2', 0.0)))
                self.ros_node.send_servos(last_servos[0], last_servos[1])
            self._move_to_raw_target(start_pt['x'], start_pt['y'], start_pt['z'])

            start_t = time.monotonic()
            while time.monotonic() - start_t < 15.0:
                if not self.auto_panel.is_playing:
                    return
                cp = self.state_manager.get_state()['current_pos']
                if (
                    abs(cp['x'] - start_pt['x']) < 1.0
                    and abs(cp['y'] - start_pt['y']) < 1.0
                    and abs(cp['z'] - start_pt['z']) < 2.0
                ):
                    break
                time.sleep(0.05)

            self._log("Smooth S-curve Velocity Replay running back-and-forth.", 'success')

            dt = 0.033  # 30 Hz smooth velocity stream
            kp = 2.2
            forward = True

            while self.auto_panel.is_playing and self.ros_node:
                tau = 0.0
                dir_label = "Forward" if forward else "Reverse"
                last_vx = last_vy = last_vz = 0.0

                while self.auto_panel.is_playing and self.ros_node and tau <= total_dur:
                    tick_start = time.monotonic()
                    spd_mult = self.auto_panel.get_playback_speed()
                    rx, ry, rz, ff_vx, ff_vy, ff_vz, s1, s2, seg_idx = self._sample_trajectory(
                        norm_path, tau, total_dur, reverse=(not forward)
                    )

                    cp = self.state_manager.get_state()['current_pos']
                    vx = max(-80.0, min(80.0, ff_vx * spd_mult + kp * (rx - cp['x'])))
                    vy = max(-60.0, min(60.0, ff_vy * spd_mult + kp * (ry - cp['y'])))
                    vz = max(-450.0, min(450.0, ff_vz * spd_mult + kp * (rz - cp['z'])))

                    self.ros_node.send_velocity(vx, vy, vz)
                    last_vx, last_vy, last_vz = vx, vy, vz

                    if replay_servos:
                        cur_servos = (round(s1), round(s2))
                        if cur_servos != last_servos:
                            self.ros_node.send_servos(cur_servos[0], cur_servos[1])
                            last_servos = cur_servos

                    curr_idx = (seg_idx + 1) if forward else (n_points - seg_idx)
                    self.playback_progress_signal.emit(
                        f"Playback Progress: {curr_idx}/{n_points} ({dir_label} {spd_mult:.2f}x)"
                    )

                    tau += dt * spd_mult
                    elapsed = time.monotonic() - tick_start
                    time.sleep(max(0.002, dt - elapsed))

                # Ensure exact endpoint servo state is applied & settled before reversing
                if self.auto_panel.is_playing and self.ros_node and replay_servos:
                    end_pt = norm_path[-1] if forward else norm_path[0]
                    end_servos = (round(end_pt.get('s1', 0.0)), round(end_pt.get('s2', 0.0)))
                    if end_servos != last_servos:
                        self.ros_node.send_servos(end_servos[0], end_servos[1])
                        last_servos = end_servos

                # Smooth turnaround deceleration ramp (9 ticks ~0.30s -> 0.0)
                for step in range(8, -1, -1):
                    if not self.auto_panel.is_playing or not self.ros_node:
                        break
                    frac = step / 9.0
                    self.ros_node.send_velocity(last_vx * frac, last_vy * frac, last_vz * frac)
                    time.sleep(dt)

                forward = not forward
        finally:
            if self.ros_node:
                self.ros_node.send_velocity(0.0, 0.0, 0.0)
            self._log("Replay Loop ended.", 'info')
            self.playback_finished_signal.emit()

    def _save_trajectory(self):
        if not self.auto_panel.recorded_path:
            self._log("No recorded waypoints to save.", 'warning')
            return
        file_path, _ = QFileDialog.getSaveFileName(
            self, "Save Trajectory", "trajectory.json", "JSON Files (*.json)"
        )
        if not file_path:
            return
        try:
            save_trajectory(file_path, self.auto_panel.recorded_path)
            self._log(f"Saved {len(self.auto_panel.recorded_path)} waypoints to {file_path}", 'success')
        except Exception as exc:
            self._log(f"Save trajectory failed: {exc}", 'error')

    def _load_trajectory(self):
        if self.auto_panel.is_learning or self.auto_panel.is_playing:
            self._log("Stop learning/playback before loading a trajectory.", 'warning')
            return
        file_path, _ = QFileDialog.getOpenFileName(
            self, "Load Trajectory", "", "JSON Files (*.json)"
        )
        if not file_path:
            return
        try:
            waypoints = load_trajectory(file_path)
            self.auto_panel.recorded_path = waypoints
            self._refresh_recorded_overlay()
            self._log(f"Loaded {len(waypoints)} waypoints from {file_path}", 'success')
        except Exception as exc:
            self._log(f"Load trajectory failed: {exc}", 'error')

    def _clear_trajectory(self):
        if self.auto_panel.is_learning or self.auto_panel.is_playing:
            self._log("Stop learning/playback before clearing trajectory.", 'warning')
            return
        self.auto_panel.recorded_path.clear()
        self.visualizer.set_recorded_path([])
        self.auto_panel.progress_lbl.setText("Playback Progress: N/A")
        self._log("Recorded trajectory cleared.", 'info')

    # Main update tick running at 30Hz
    def _update_ui(self):
        state = self.state_manager.get_state()
        now = time.time()
        connected = state['feedback_received']
        last_ts = state['last_feedback_ts']
        st = state['status']
        homing_grace = (self._homing_cmd_ts > 0.0 and (now - self._homing_cmd_ts) < self.HOMING_GRACE_SEC) or (st == 'HOMING')

        if st == 'IDLE' and state['homing_status'] in ('SUCCESS', 'FAILED'):
            self._homing_cmd_ts = 0.0
            homing_grace = False

        if last_ts > 0 and (now - last_ts) > 2.0:
            connected = False

        if connected:
            self.lbl_conn.setText("● Connected")
            self.lbl_conn.setStyleSheet(f"color: {self.GREEN}; margin-right: 15px;")
            self.pulsator.start(self.GREEN)
        elif homing_grace:
            self.lbl_conn.setText("● Homing in progress...")
            self.lbl_conn.setStyleSheet(f"color: {self.ORANGE}; margin-right: 15px;")
            self.pulsator.start(self.ORANGE)
        else:
            self.lbl_conn.setText("● Disconnected" if last_ts > 0 else "● Waiting for data...")
            self.lbl_conn.setStyleSheet(f"color: {self.RED}; margin-right: 15px;")
            self.pulsator.start(self.RED)

        color_map = {'IDLE': self.GREEN, 'MOVING': self.YELLOW, 'HOMING': self.ORANGE}
        self.lbl_robot_status.setText(f"● Status: {st}")
        self.lbl_robot_status.setStyleSheet(f"color: {color_map.get(st, self.RED)}; margin-right: 15px;")

        # Live vertical 0..200 mm soft-endstop enforcement while holding W/S
        if self.velocity_worker.jog_active and self.velocity_worker.jog_vel['y'] != 0.0:
            clamped_vy = self._clamp_vertical_vel(self.velocity_worker.jog_vel['y'])
            if clamped_vy == 0.0:
                jv = self.velocity_worker.jog_vel
                self.velocity_worker.set_jog(True, jv['x'], 0.0, jv['z'])
                if now - self._soft_limit_warn_ts > 1.5:
                    self._soft_limit_warn_ts = now
                    self._log(
                        f"Height soft-limit reached ([{self.MIN_HEIGHT_MM:.0f}..{self.MAX_HEIGHT_MM:.0f}] mm). Vertical jog stopped.",
                        'warning',
                    )

        cp = state['current_pos']
        tp = state['target_pos']
        s_j1, s_j2, s_z = self._get_scales()

        # Physical calibrated values from untouched firmware raw feedback
        j1_deg = cp['x'] / s_j1
        j2_deg = cp['z'] / s_j2
        height_mm = cp['y'] / s_z
        tj1_deg = tp['x'] / s_j1
        tj2_deg = tp['z'] / s_j2
        theight_mm = tp['y'] / s_z

        self.position_panel.pos_labels['J1 / X (deg)'].setText(f"J1 / X (deg): {j1_deg:>7.2f}")
        self.position_panel.pos_labels['J2 / Elbow (deg)'].setText(f"J2 / Elbow:   {j2_deg:>7.2f}")
        self.position_panel.pos_labels['Height Z (mm)'].setText(f"Height Z (mm):{height_mm:>7.2f}")

        self.position_panel.target_labels['J1 / X (deg)'].setText(f"T:{tj1_deg:>7.2f}")
        self.position_panel.target_labels['J2 / Elbow (deg)'].setText(f"T:{tj2_deg:>7.2f}")
        self.position_panel.target_labels['Height Z (mm)'].setText(f"T:{theight_mm:>7.2f}")

        try:
            self.position_panel.pos_bars['J1 / X (deg)'].animateTo(abs(j1_deg) % 360)
            self.position_panel.pos_bars['J2 / Elbow (deg)'].animateTo(abs(j2_deg) % 360)
            self.position_panel.pos_bars['Height Z (mm)'].animateTo(max(0.0, min(self.MAX_HEIGHT_MM, height_mm)))
        except Exception:
            pass

        try:
            L1 = float(self.cartesian_panel.cart_entries['L1_mm'][0].text())
            L2 = float(self.cartesian_panel.cart_entries['L2_mm'][0].text())
            off1 = float(self.cartesian_panel.cart_entries['Off1_deg'][0].text())
            off2 = float(self.cartesian_panel.cart_entries['Off2_deg'][0].text())

            self.visualizer.set_joint_angles(j1_deg, j2_deg)
            self.visualizer.set_target_angles(tj1_deg, tj2_deg)
            self.visualizer.set_height(height_mm, theight_mm)
            self.visualizer.set_geometry(L1, L2, off1, off2)

            cal_x = j1_deg + off1
            cal_y = j2_deg + off2
            x_curr, y_curr = calculate_forward_kinematics(cal_x, cal_y, L1, L2)
            self.position_panel.cart_lbl.setText(
                f"Cartesian: X = {x_curr:.1f} mm, Y = {y_curr:.1f} mm, Z = {height_mm:.1f} mm"
            )
        except Exception:
            pass

        if self.auto_panel.is_learning:
            self.auto_panel.status_lbl.setText("Status: RECORDING")
            self.auto_panel.status_lbl.setStyleSheet(f"color: {self.GREEN}; font-weight: bold;")
            self.auto_panel.points_lbl.setText(f"Recorded Points: {len(self.auto_panel.recorded_path)}")
        elif self.auto_panel.is_playing:
            self.auto_panel.status_lbl.setText("Status: REPLAYING")
            self.auto_panel.status_lbl.setStyleSheet(f"color: {self.ACCENT}; font-weight: bold;")
            self.auto_panel.points_lbl.setText(f"Recorded Points: {len(self.auto_panel.recorded_path)}")
        else:
            self.auto_panel.status_lbl.setText("Status: IDLE")
            self.auto_panel.status_lbl.setStyleSheet(f"color: {self.FG};")
            self.auto_panel.points_lbl.setText(f"Recorded Points: {len(self.auto_panel.recorded_path)}")

        hs = state['homing_status']
        hcolor = (
            self.GREEN if hs == 'SUCCESS' else
            self.YELLOW if hs == 'RUNNING' else
            self.RED if hs == 'FAILED' else self.FG_DIM
        )
        self.action_panel.homing_label.setText(f"Homing: {hs}")
        self.action_panel.homing_label.setStyleSheet(f"color: {hcolor};")

        en = state['motor_en']
        self.action_panel.motor_label.setText(f"Motors: {'ENABLED' if en else 'DISABLED'}")
        self.action_panel.motor_label.setStyleSheet(f"color: {self.GREEN if en else self.RED};")
        self.action_panel.lastcmd_label.setText(f"Last Cmd: {state['last_cmd']}")

    def closeEvent(self, event):
        self.timer.stop()
        self._servo_timer.stop()
        self.pulsator.stop()
        self._cancel_active_motion()
        self.auto_panel.is_learning = False
        self.auto_panel.is_playing = False
        self.velocity_worker.stop()
        self._save_persisted_settings()
        if self.ros_node is not None:
            try:
                self.ros_node.destroy_node()
            except Exception:
                pass
        super().closeEvent(event)


def ros_spin_thread(node):
    try:
        rclpy.spin(node)
    except Exception:
        pass


def main():
    rclpy.init(args=sys.argv)

    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling, True)
    QApplication.setAttribute(Qt.AA_UseHighDpiPixmaps, True)

    app = QApplication(sys.argv)
    scara_app = ScaraApp()

    node = ScaraRosNode(scara_app.state_manager)
    scara_app.set_ros_node(node)

    threading.Thread(target=ros_spin_thread, args=(node,), daemon=True).start()

    scara_app.show()
    exit_code = app.exec_()
    if rclpy.ok():
        rclpy.shutdown()
    sys.exit(exit_code)


if __name__ == "__main__":
    main()
