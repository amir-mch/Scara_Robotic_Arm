import time
from scara_cfg_bridge.velocity_worker import VelocityStreamingWorker


class DummyRosNode:
    def __init__(self):
        self.sent = []

    def send_velocity(self, vx, vy, vz):
        self.sent.append((vx, vy, vz))


def test_velocity_worker_deceleration_reaches_exact_zero():
    node = DummyRosNode()
    worker = VelocityStreamingWorker(lambda: node)
    try:
        worker.set_jog(True, 20.0, 0.0, 0.0)
        time.sleep(0.1)
        worker.set_jog(False)
        time.sleep(0.3)
        assert len(node.sent) >= 2
        assert node.sent[-1] == (0.0, 0.0, 0.0)
    finally:
        worker.stop()


def test_velocity_worker_emergency_stop_cancels_decel_immediately():
    node = DummyRosNode()
    worker = VelocityStreamingWorker(lambda: node)
    try:
        worker.set_jog(True, 30.0, -15.0, 5.0)
        time.sleep(0.1)
        worker.emergency_stop()
        time.sleep(0.12)
        assert node.sent[-1] == (0.0, 0.0, 0.0)
        count_after = len(node.sent)
        time.sleep(0.1)
        assert len(node.sent) == count_after
    finally:
        worker.stop()
