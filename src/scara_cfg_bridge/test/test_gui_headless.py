import os
import math
import time
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5.QtWidgets import QApplication
from scara_cfg_bridge.gui_node import ScaraApp


class FakeRosNode:
    def __init__(self):
        self.commands = []
        self.targets = []
        self.configs = []
        self.servos = []
        self.velocities = []

    def send_command(self, cmd):
        self.commands.append(cmd)

    def send_target(self, x, y, z):
        self.targets.append((x, y, z))

    def send_config(self, sx, ax, sy, ay, sz, az):
        self.configs.append((sx, ax, sy, ay, sz, az))

    def send_servos(self, a1, a2):
        self.servos.append((a1, a2))

    def send_velocity(self, vx, vy, vz):
        self.velocities.append((vx, vy, vz))

    def stop_all(self):
        self.commands.append("EMERGENCY_STOP")
        self.velocities.append((0.0, 0.0, 0.0))


def test_gui_headless_live_servos_calibration_ik_and_smooth_playback(tmp_path):
    app = QApplication.instance() or QApplication([])
    settings_file = tmp_path / "gui_settings.json"
    win = ScaraApp(settings_path=str(settings_file))
    fake_ros = FakeRosNode()
    win.set_ros_node(fake_ros)

    try:
        # 1. Live servo sliders auto-publish without clicking an Apply button
        win.servo_panel.s1_slider.setValue(35)
        win.servo_panel.s2_slider.setValue(65)
        deadline = time.monotonic() + 0.5
        while time.monotonic() < deadline and not fake_ros.servos:
            app.processEvents()
            time.sleep(0.01)
        assert fake_ros.servos[-1] == (35.0, 65.0)

        # 2. 1-click Calibrate 90 deg sets exact scale_j1 / scale_j2 and scales UI & targets
        win.state_manager.update_feedback(
            {"x": 180.0, "y": 42.0, "z": 270.0},
            {"x": 180.0, "y": 42.0, "z": 270.0},
            "IDLE",
            "CMD_VEL",
            1,
        )
        win._calibrate_axis_90('j1')
        win._calibrate_axis_90('j2')
        s_j1, s_j2, s_z = win._get_scales()
        assert math.isclose(s_j1, 2.0, abs_tol=1e-3)
        assert math.isclose(s_j2, 3.0, abs_tol=1e-3)
        assert math.isclose(s_z, 1.0, abs_tol=1e-3)

        win._update_ui()
        assert math.isclose(win.visualizer.theta1, 90.0, abs_tol=1e-2)
        assert math.isclose(win.visualizer.theta2, 90.0, abs_tol=1e-2)
        assert math.isclose(win.visualizer.height_z, 42.0, abs_tol=1e-2)

        # 3. JointSpacePanel sends scaled raw target (J1*2.0, Height*1.0, J2*3.0)
        win.target_panel.target_entries["J1_deg"][0].setText("45.0")
        win.target_panel.target_entries["J2_deg"][0].setText("60.0")
        win.target_panel.target_entries["Height_mm"][0].setText("25.0")
        win._send_target()
        assert fake_ros.targets[-1] == (90.0, 25.0, 180.0)

        # 4. Negative IK angle is rejected cleanly instead of wrapping +300 deg
        prev_count = len(fake_ros.targets)
        win.cartesian_panel.cart_entries["X_mm"][0].setText("100.0")
        win.cartesian_panel.cart_entries["Y_mm"][0].setText("-200.0")
        win.cartesian_panel.chk_linear.setChecked(False)
        win._send_cartesian_target()
        assert len(fake_ros.targets) == prev_count

        # 5. Smooth /scara/cmd_vel playback runner executes and ends at (0, 0, 0)
        win.state_manager.update_feedback(
            {"x": 10.0, "y": 5.0, "z": 20.0},
            {"x": 10.0, "y": 5.0, "z": 20.0},
            "IDLE",
            "CMD_VEL",
            1,
        )
        win.auto_panel.recorded_path = [
            {"t": 0.0, "x": 10.0, "y": 5.0, "z": 20.0, "s1": 0.0, "s2": 0.0},
            {"t": 0.1, "x": 20.0, "y": 10.0, "z": 40.0, "s1": 10.0, "s2": 50.0},
        ]
        win.auto_panel_start_loop()
        time.sleep(0.25)
        win.auto_panel_stop_loop()
        win.playback_thread.join(timeout=1.5)
        app.processEvents()
        assert len(fake_ros.velocities) >= 2
        assert fake_ros.velocities[-1] == (0.0, 0.0, 0.0)
        assert win.auto_panel.is_playing is False

        # 6. Vertical jog anti-stall cap (jog_speed=80 -> vy capped at 20.0) & 0..265mm soft endstops
        win.jog_panel.slider.setValue(800)  # 80.0
        win.state_manager.update_feedback(
            {"x": 0.0, "y": 235.0, "z": 0.0},
            {"x": 0.0, "y": 235.0, "z": 0.0},
            "IDLE",
            "CMD_VEL",
            1,
        )
        win._jog_start(0, 1, 0)
        assert win.velocity_worker.jog_vel["y"] == 20.0

        # At ceiling (265mm), upward jog is blocked, downward recovery is allowed
        win.state_manager.update_feedback(
            {"x": 0.0, "y": 265.0, "z": 0.0},
            {"x": 0.0, "y": 265.0, "z": 0.0},
            "IDLE",
            "CMD_VEL",
            1,
        )
        win._update_ui()
        assert win.velocity_worker.jog_vel["y"] == 0.0
        win._jog_start(0, -1, 0)
        assert win.velocity_worker.jog_vel["y"] == -20.0

        # At bottom (0mm), downward jog is blocked
        win.state_manager.update_feedback(
            {"x": 0.0, "y": 0.0, "z": 0.0},
            {"x": 0.0, "y": 0.0, "z": 0.0},
            "IDLE",
            "CMD_VEL",
            1,
        )
        win._update_ui()
        assert win.velocity_worker.jog_vel["y"] == 0.0

        # 7. Homing grace window prevents false Disconnected label during homing
        win._send_cmd("HOMING")
        win.state_manager.last_feedback_ts = time.time() - 5.0
        win._update_ui()
        assert "Homing" in win.lbl_conn.text()

        # 8. End-to-end Teach & Playback servo recording + replay
        win.state_manager.update_feedback(
            {"x": 10.0, "y": 10.0, "z": 10.0},
            {"x": 10.0, "y": 10.0, "z": 10.0},
            "IDLE",
            "CMD_VEL",
            1,
        )
        win._on_servo_slider_changed(s1=0, s2=0)
        win.auto_panel_start_learn()
        time.sleep(0.08)
        win.auto_panel.mini_s1_slider.setValue(40)
        win.auto_panel.mini_s2_slider.setValue(85)
        assert win.servo_panel.s1_slider.value() == 40
        assert win.servo_panel.s2_slider.value() == 85
        time.sleep(0.12)
        win.auto_panel_stop_learn()
        win.learning_thread.join(timeout=1.5)
        app.processEvents()
        assert any(wp["s1"] == 40.0 and wp["s2"] == 85.0 for wp in win.auto_panel.recorded_path)

        fake_ros.servos.clear()
        win.auto_panel_start_loop()
        time.sleep(0.35)
        win.auto_panel_stop_loop()
        win.playback_thread.join(timeout=1.5)
        app.processEvents()
        assert any(s == (40.0, 85.0) for s in fake_ros.servos)
    finally:
        win.close()
        app.processEvents()


def test_bridge_node_does_not_spam_config_during_homing():
    import rclpy
    from std_msgs.msg import String
    from scara_cfg_bridge.bridge_node import ScaraBridgeNode

    rclpy.init()
    node = ScaraBridgeNode()
    published = []
    node.config_pub = type("Pub", (), {"publish": lambda self, m: published.append(list(m.data))})()
    try:
        # During HOMING, feedback must NOT trigger /scara/config
        msg_homing = String()
        msg_homing.data = "cx:0.00|cy:0.00|cz:0.00|tx:0.00|ty:0.00|tz:0.00|st:HOMING|cmd:HOMING|en:1"
        node._feedback_cb(msg_homing)
        assert len(published) == 0

        # Once IDLE, /scara/config syncs exactly ONCE (no repeat on subsequent IDLE feedbacks)
        msg_idle = String()
        msg_idle.data = "cx:0.00|cy:0.00|cz:0.00|tx:0.00|ty:0.00|tz:0.00|st:IDLE|cmd:HOMING|en:1"
        node._feedback_cb(msg_idle)
        node._feedback_cb(msg_idle)
        node._feedback_cb(msg_idle)
        assert len(published) == 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
