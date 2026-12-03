import json
from scara_cfg_bridge.config_store import (
    DEFAULT_SETTINGS,
    load_settings,
    load_trajectory,
    save_settings,
    save_trajectory,
)
from scara_cfg_bridge.state_manager import ScaraState


def test_settings_persistence_roundtrip(tmp_path):
    cfg_file = tmp_path / "settings.json"
    assert load_settings(str(cfg_file)) == DEFAULT_SETTINGS

    cfg_file.write_text("{corrupt json", encoding="utf-8")
    assert load_settings(str(cfg_file)) == DEFAULT_SETTINGS

    custom = DEFAULT_SETTINGS.copy()
    custom["L1_mm"] = 225.5
    custom["Off1_deg"] = -4.2
    custom["scale_j1"] = 1.5
    custom["scale_j2"] = 5.85
    custom["elbow_up"] = False
    assert save_settings(custom, str(cfg_file)) is True

    loaded = load_settings(str(cfg_file))
    assert loaded["L1_mm"] == 225.5
    assert loaded["Off1_deg"] == -4.2
    assert loaded["scale_j1"] == 1.5
    assert loaded["scale_j2"] == 5.85
    assert loaded["elbow_up"] is False


def test_trajectory_save_and_load_formats(tmp_path):
    traj_file = tmp_path / "path.json"
    wps = [
        {"t": 0.25, "x": 10.0, "y": 20.0, "z": 35.0, "s1": 15.0, "s2": 80.0},
        (30.0, 40.0, 10.0),
    ]
    save_trajectory(str(traj_file), wps)
    loaded = load_trajectory(str(traj_file))
    assert len(loaded) == 2
    assert loaded[0] == {"t": 0.25, "x": 10.0, "y": 20.0, "z": 35.0, "s1": 15.0, "s2": 80.0}
    assert loaded[1] == {"t": 0.05, "x": 30.0, "y": 40.0, "z": 10.0, "s1": 0.0, "s2": 0.0}

    legacy_file = tmp_path / "legacy.json"
    legacy_file.write_text(json.dumps([[1.0, 2.0, 3.0]]), encoding="utf-8")
    assert load_trajectory(str(legacy_file)) == [{"t": 0.0, "x": 1.0, "y": 2.0, "z": 3.0, "s1": 0.0, "s2": 0.0}]


def test_state_manager_threadsafe_updates():
    sm = ScaraState()
    sm.update_feedback({"x": 12.0, "y": 56.0, "z": 34.0}, {"x": 15.0, "y": 60.0, "z": 30.0}, "MOVING", "TARGET_POS", 1)
    sm.update_servos(45.0, 75.0)
    sm.update_homing_status("SUCCESS")

    st = sm.get_state()
    assert st["feedback_received"] is True
    assert st["current_pos"] == {"x": 12.0, "y": 56.0, "z": 34.0}
    assert st["servo_pos"] == {"s1": 45.0, "s2": 75.0}
    assert st["homing_status"] == "SUCCESS"
