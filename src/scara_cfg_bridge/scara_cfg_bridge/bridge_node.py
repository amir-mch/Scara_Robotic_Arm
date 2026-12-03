#!/usr/bin/env python3
"""
SCARA Robot — Bridge Node
Acts as a parameter bridge: exposes speed/accel as ROS2 parameters and
publishes them to /scara/config ONLY when needed (on initial IDLE connection,
reconnect, or explicit user update) — never during HOMING or MOVING.
"""
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, String

MIN_SPEED = 10.0
MAX_SPEED = 35000.0
MAX_VERTICAL_SPEED = 15000.0
MIN_ACCEL = 10.0
MAX_ACCEL = 25000.0
MAX_VERTICAL_ACCEL = 8000.0


def clamp_float(value, lo, hi):
    return max(lo, min(hi, float(value)))


class ScaraBridgeNode(Node):
    def __init__(self):
        super().__init__('scara_bridge_node')

        # Safe defaults matching hardware torque limits (Y leadscrew max 15000/8000)
        self.declare_parameter('max_speed_x', 8000.0)
        self.declare_parameter('max_accel_x', 5000.0)
        self.declare_parameter('max_speed_y', 12000.0)
        self.declare_parameter('max_accel_y', 5000.0)
        self.declare_parameter('max_speed_z', 8000.0)
        self.declare_parameter('max_accel_z', 5000.0)

        self._config_synced = False
        self._pending_config_update = False
        self._last_fb_time = 0.0
        self._robot_status = 'IDLE'

        # Publisher: sends config to ESP32 firmware
        self.config_pub = self.create_publisher(Float32MultiArray, '/scara/config', 10)

        # Subscriber: accepts live config updates from the GUI sliders
        self.config_update_sub = self.create_subscription(
            Float32MultiArray, '/scara/config_update', self._config_update_cb, 10)

        # Subscriber: monitors robot status & reconnects without spamming /scara/config
        self.feedback_sub = self.create_subscription(
            String, '/scara/robot_feedback', self._feedback_cb, 10)

        # Watchdog timer (1.0 s): detects link drop (>3s) so config re-syncs once on reconnect
        self.timer = self.create_timer(1.0, self._check_connection_sync)

        self.get_logger().info('Scara Bridge Node started — smart IDLE-only config sync active.')

    def _feedback_cb(self, msg):
        now = time.monotonic()
        self._last_fb_time = now
        try:
            parts = dict(kv.split(':', 1) for kv in msg.data.split('|'))
            self._robot_status = parts.get('st', 'IDLE')
        except Exception:
            pass

        if (not self._config_synced or self._pending_config_update) and self._robot_status == 'IDLE':
            self._publish_current_config()
            self._config_synced = True
            self._pending_config_update = False

    def _check_connection_sync(self):
        if self._last_fb_time > 0.0 and (time.monotonic() - self._last_fb_time) > 3.0:
            self._config_synced = False

    def _config_update_cb(self, msg):
        """Receive [speed_x, accel_x, speed_y, accel_y, speed_z, accel_z] from GUI and update params."""
        if len(msg.data) < 6:
            return
        sx = clamp_float(msg.data[0], MIN_SPEED, MAX_SPEED)
        ax = clamp_float(msg.data[1], MIN_ACCEL, MAX_ACCEL)
        sy = clamp_float(msg.data[2], MIN_SPEED, MAX_VERTICAL_SPEED)
        ay = clamp_float(msg.data[3], MIN_ACCEL, MAX_VERTICAL_ACCEL)
        sz = clamp_float(msg.data[4], MIN_SPEED, MAX_SPEED)
        az = clamp_float(msg.data[5], MIN_ACCEL, MAX_ACCEL)

        self.set_parameters([
            rclpy.parameter.Parameter('max_speed_x', value=sx),
            rclpy.parameter.Parameter('max_accel_x', value=ax),
            rclpy.parameter.Parameter('max_speed_y', value=sy),
            rclpy.parameter.Parameter('max_accel_y', value=ay),
            rclpy.parameter.Parameter('max_speed_z', value=sz),
            rclpy.parameter.Parameter('max_accel_z', value=az),
        ])
        self.get_logger().info(
            f'Config updated — '
            f'X(spd:{sx:.0f}, acc:{ax:.0f}) '
            f'Y(spd:{sy:.0f}, acc:{ay:.0f}) '
            f'Z(spd:{sz:.0f}, acc:{az:.0f})')
        if self._robot_status == 'HOMING':
            self._pending_config_update = True
        else:
            self._publish_current_config()
            self._config_synced = True

    def _publish_current_config(self):
        sx = clamp_float(self.get_parameter('max_speed_x').value, MIN_SPEED, MAX_SPEED)
        ax = clamp_float(self.get_parameter('max_accel_x').value, MIN_ACCEL, MAX_ACCEL)
        sy = clamp_float(self.get_parameter('max_speed_y').value, MIN_SPEED, MAX_VERTICAL_SPEED)
        ay = clamp_float(self.get_parameter('max_accel_y').value, MIN_ACCEL, MAX_VERTICAL_ACCEL)
        sz = clamp_float(self.get_parameter('max_speed_z').value, MIN_SPEED, MAX_SPEED)
        az = clamp_float(self.get_parameter('max_accel_z').value, MIN_ACCEL, MAX_ACCEL)

        msg = Float32MultiArray()
        msg.data = [sx, ax, sy, ay, sz, az]
        self.config_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ScaraBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
