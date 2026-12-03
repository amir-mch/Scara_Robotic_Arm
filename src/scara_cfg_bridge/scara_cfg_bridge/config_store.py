import json
import os
import tempfile

DEFAULT_SETTINGS_PATH = os.path.expanduser("~/.config/scara_robot/settings.json")

DEFAULT_SETTINGS = {
    "L1_mm": 200.0,
    "L2_mm": 150.0,
    "Off1_deg": 0.0,
    "Off2_deg": 0.0,
    "elbow_up": True,
    "jog_speed": 20.0,
    "scale_j1": 1.0,
    "scale_j2": 1.0,
    "scale_z": 1.0,
    "speed_x": 8000.0,
    "accel_x": 5000.0,
    "speed_y": 12000.0,
    "accel_y": 5000.0,
    "speed_z": 8000.0,
    "accel_z": 5000.0,
}


def load_settings(path=None):
    """
    Loads persisted settings from JSON and merges them over DEFAULT_SETTINGS.
    Missing or corrupt files gracefully fall back to defaults.
    Also clamps vertical leadscrew speed_y/accel_y to anti-stall safe limits.
    """
    target_path = path or DEFAULT_SETTINGS_PATH
    settings = DEFAULT_SETTINGS.copy()
    try:
        if os.path.isfile(target_path):
            with open(target_path, "r", encoding="utf-8") as f:
                data = json.load(f)
            if isinstance(data, dict):
                for key, default_val in DEFAULT_SETTINGS.items():
                    if key in data:
                        if isinstance(default_val, bool):
                            settings[key] = bool(data[key])
                        else:
                            settings[key] = float(data[key])
        settings["speed_y"] = min(15000.0, max(10.0, settings["speed_y"]))
        settings["accel_y"] = min(8000.0, max(10.0, settings["accel_y"]))
    except Exception:
        return DEFAULT_SETTINGS.copy()
    return settings


def save_settings(settings, path=None):
    """
    Atomically writes settings dictionary to JSON.
    Returns True on success, False otherwise.
    """
    target_path = path or DEFAULT_SETTINGS_PATH
    try:
        parent = os.path.dirname(os.path.abspath(target_path))
        os.makedirs(parent, exist_ok=True)
        merged = DEFAULT_SETTINGS.copy()
        for key in DEFAULT_SETTINGS:
            if key in settings:
                merged[key] = settings[key]

        fd, tmp_path = tempfile.mkstemp(dir=parent, prefix=".settings_", suffix=".tmp")
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as f:
                json.dump(merged, f, indent=2)
            os.replace(tmp_path, target_path)
        except Exception:
            if os.path.exists(tmp_path):
                os.unlink(tmp_path)
            raise
        return True
    except Exception:
        return False


def _normalize_waypoint(wp, idx=0):
    """Normalizes either a dict or a 3/5-element tuple/list into a waypoint dict."""
    if isinstance(wp, dict):
        return {
            "t": float(wp.get("t", idx * 0.05)),
            "x": float(wp["x"]),
            "y": float(wp["y"]),
            "z": float(wp["z"]),
            "s1": float(wp.get("s1", 0.0)),
            "s2": float(wp.get("s2", 0.0)),
        }
    if isinstance(wp, (list, tuple)) and len(wp) >= 3:
        return {
            "t": idx * 0.05,
            "x": float(wp[0]),
            "y": float(wp[1]),
            "z": float(wp[2]),
            "s1": float(wp[3]) if len(wp) >= 4 else 0.0,
            "s2": float(wp[4]) if len(wp) >= 5 else 0.0,
        }
    raise ValueError(f"Unsupported waypoint format: {wp!r}")


def save_trajectory(file_path, waypoints):
    """
    Saves a list of waypoints to a JSON trajectory file (version 1).
    """
    normalized = [_normalize_waypoint(wp, idx) for idx, wp in enumerate(waypoints)]
    parent = os.path.dirname(os.path.abspath(file_path))
    if parent:
        os.makedirs(parent, exist_ok=True)

    payload = {"version": 1, "waypoints": normalized}
    fd, tmp_path = tempfile.mkstemp(dir=parent or ".", prefix=".traj_", suffix=".tmp")
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            json.dump(payload, f, indent=2)
        os.replace(tmp_path, file_path)
    except Exception:
        if os.path.exists(tmp_path):
            os.unlink(tmp_path)
        raise


def load_trajectory(file_path):
    """
    Loads waypoints from a JSON trajectory file.
    Supports both versioned dict format and legacy list-of-waypoints format.
    """
    with open(file_path, "r", encoding="utf-8") as f:
        data = json.load(f)

    if isinstance(data, dict) and "waypoints" in data:
        raw = data["waypoints"]
    elif isinstance(data, list):
        raw = data
    else:
        raise ValueError("Invalid trajectory JSON structure.")

    return [_normalize_waypoint(wp, idx) for idx, wp in enumerate(raw)]
