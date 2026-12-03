import math


def calculate_inverse_kinematics(x, y, L1, L2, elbow_up=True):
    """
    Solves 2-link planar SCARA IK analytically.
    Returns (theta1_deg, theta2_deg) or raises ValueError if unreachable or invalid.
    """
    if not all(math.isfinite(v) for v in (x, y, L1, L2)):
        raise ValueError("IK inputs must be finite numbers.")
    if L1 <= 0.0 or L2 <= 0.0:
        raise ValueError(f"Link lengths must be positive (got L1={L1}, L2={L2}).")

    d_sq = x**2 + y**2
    d = math.sqrt(d_sq)

    max_reach = L1 + L2
    min_reach = abs(L1 - L2)

    if d > max_reach:
        raise ValueError(
            f"Target ({x:.1f}, {y:.1f}) is out of reach!\n"
            f"Distance: {d:.1f} mm > Max: {max_reach:.1f} mm"
        )
    if d < min_reach:
        raise ValueError(
            f"Target ({x:.1f}, {y:.1f}) inside minimum radius!\n"
            f"Distance: {d:.1f} mm < Min: {min_reach:.1f} mm"
        )

    cos_theta2 = (d_sq - L1**2 - L2**2) / (2.0 * L1 * L2)
    cos_theta2 = max(-1.0, min(1.0, cos_theta2))

    theta2 = math.acos(cos_theta2)
    if not elbow_up:
        theta2 = -theta2

    theta1 = math.atan2(y, x) - math.atan2(
        L2 * math.sin(theta2), L1 + L2 * math.cos(theta2)
    )

    # Wrap angles to [-pi, pi] to prevent joint target jumping and ensure repeatable paths
    theta1 = (theta1 + math.pi) % (2.0 * math.pi) - math.pi
    theta2 = (theta2 + math.pi) % (2.0 * math.pi) - math.pi

    return math.degrees(theta1), math.degrees(theta2)


def calculate_forward_kinematics(theta1_deg, theta2_deg, L1, L2):
    """
    Computes Cartesian coordinates (x, y) from joint angles in degrees.
    """
    if not all(math.isfinite(v) for v in (theta1_deg, theta2_deg, L1, L2)):
        raise ValueError("FK inputs must be finite numbers.")
    if L1 <= 0.0 or L2 <= 0.0:
        raise ValueError(f"Link lengths must be positive (got L1={L1}, L2={L2}).")

    th1 = math.radians(theta1_deg)
    th2 = math.radians(theta2_deg)
    x = L1 * math.cos(th1) + L2 * math.cos(th1 + th2)
    y = L1 * math.sin(th1) + L2 * math.sin(th1 + th2)
    return x, y


def is_reachable(x, y, L1, L2):
    """Returns True if (x, y) lies within the annular workspace [|L1-L2|, L1+L2]."""
    if not all(math.isfinite(v) for v in (x, y, L1, L2)):
        return False
    if L1 <= 0.0 or L2 <= 0.0:
        return False
    d = math.hypot(x, y)
    return abs(L1 - L2) <= d <= (L1 + L2)


def interpolate_cartesian_path(
    start_xyz,
    end_xyz,
    L1,
    L2,
    off1=0.0,
    off2=0.0,
    elbow_up=True,
    step_mm=5.0,
):
    """
    Generates a sequence of (send_th1, send_th2, pz) joint targets along a
    straight Cartesian line from start_xyz to end_xyz.
    Raises ValueError if any intermediate point is unreachable or parameters are invalid.
    """
    if step_mm <= 0.0 or not math.isfinite(step_mm):
        raise ValueError("step_mm must be a positive finite number.")

    sx, sy, sz = start_xyz
    ex, ey, ez = end_xyz
    if not all(math.isfinite(v) for v in (sx, sy, sz, ex, ey, ez, off1, off2)):
        raise ValueError("Path coordinates and offsets must be finite.")

    dist_xyz = math.sqrt((ex - sx) ** 2 + (ey - sy) ** 2 + (ez - sz) ** 2)
    n_steps = max(1, int(math.ceil(dist_xyz / step_mm)))

    waypoints = []
    for i in range(1, n_steps + 1):
        t = i / float(n_steps)
        px = sx + (ex - sx) * t
        py = sy + (ey - sy) * t
        pz = sz + (ez - sz) * t
        th1_deg, th2_deg = calculate_inverse_kinematics(px, py, L1, L2, elbow_up=elbow_up)
        waypoints.append((th1_deg - off1, th2_deg - off2, pz))

    return waypoints
