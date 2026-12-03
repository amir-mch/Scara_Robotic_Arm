import math
import pytest

from scara_cfg_bridge.kinematics import (
    calculate_forward_kinematics,
    calculate_inverse_kinematics,
    interpolate_cartesian_path,
    is_reachable,
)


def test_fk_ik_roundtrip_elbow_up_and_down():
    L1, L2 = 200.0, 150.0
    for elbow_up in (True, False):
        for target_x, target_y in [(250.0, 0.0), (150.0, 180.0), (-120.0, 160.0), (100.0, -140.0)]:
            th1, th2 = calculate_inverse_kinematics(target_x, target_y, L1, L2, elbow_up=elbow_up)
            rx, ry = calculate_forward_kinematics(th1, th2, L1, L2)
            assert math.isclose(rx, target_x, abs_tol=1e-6)
            assert math.isclose(ry, target_y, abs_tol=1e-6)


def test_ik_boundary_and_invalid_inputs():
    with pytest.raises(ValueError):
        calculate_inverse_kinematics(351.0, 0.0, 200.0, 150.0)
    with pytest.raises(ValueError):
        calculate_inverse_kinematics(10.0, 0.0, 200.0, 150.0)
    with pytest.raises(ValueError):
        calculate_inverse_kinematics(100.0, 100.0, -200.0, 150.0)
    with pytest.raises(ValueError):
        calculate_inverse_kinematics(float("nan"), 100.0, 200.0, 150.0)
    with pytest.raises(ValueError):
        calculate_forward_kinematics(float("inf"), 0.0, 200.0, 150.0)


def test_is_reachable():
    assert is_reachable(350.0, 0.0, 200.0, 150.0)
    assert is_reachable(50.0, 0.0, 200.0, 150.0)
    assert not is_reachable(350.1, 0.0, 200.0, 150.0)
    assert not is_reachable(49.9, 0.0, 200.0, 150.0)
    assert not is_reachable(100.0, 100.0, 0.0, 150.0)


def test_interpolate_cartesian_path():
    L1, L2 = 200.0, 150.0
    waypoints = interpolate_cartesian_path(
        (200.0, 100.0, 10.0),
        (250.0, 100.0, 30.0),
        L1, L2, off1=5.0, off2=-3.0, elbow_up=True, step_mm=10.0,
    )
    assert len(waypoints) >= 5
    th1_end, th2_end, z_end = waypoints[-1]
    rx, ry = calculate_forward_kinematics(th1_end + 5.0, th2_end - 3.0, L1, L2)
    assert math.isclose(rx, 250.0, abs_tol=1e-6)
    assert math.isclose(ry, 100.0, abs_tol=1e-6)
    assert math.isclose(z_end, 30.0, abs_tol=1e-6)

    with pytest.raises(ValueError):
        interpolate_cartesian_path((-200.0, 0.0, 0.0), (200.0, 0.0, 0.0), L1, L2, step_mm=10.0)
