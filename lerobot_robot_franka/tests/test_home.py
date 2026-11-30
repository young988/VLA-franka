"""Verify standalone lerobot-franka-home behavior without physical hardware."""

import json

import pytest

from lerobot_robot_franka import FrankaRobot, FrankaRobotConfig, home
from lerobot_robot_franka.config_franka import FR3_DEFAULT_HOME_Q, JOINT_NAMES, MOCK_INITIAL_Q


def test_load_robot_config_reads_json_and_applies_overrides(tmp_path):
    cfg_path = tmp_path / "robot.json"
    cfg_path.write_text(
        json.dumps(
            {
                "robot": {
                    "type": "franka",
                    "robot_ip": "172.16.0.2",
                    "cameras": {"front": {"type": "intelrealsense", "serial_number_or_name": "123"}},
                }
            }
        ),
        encoding="utf-8",
    )
    cfg = home._load_robot_config(
        config_path=cfg_path,
        robot_ip="192.0.2.10",
        mock=True,
        no_gripper=True,
        extra_args=["--robot.command_timeout=3.5", f"--robot.calibration_dir={tmp_path}"],
    )
    assert cfg.robot_ip == "192.0.2.10"
    assert cfg.mock is True
    assert cfg.use_gripper is False
    assert cfg.cameras == {}
    assert cfg.command_timeout == pytest.approx(3.5)
    assert cfg.calibration_dir == tmp_path


def test_mock_home_interpolates_smoothly_and_converges(tmp_path):
    sent_actions = []
    orig_send = FrankaRobot.send_action

    def spy_send(self, action):
        sent_actions.append(dict(action))
        return orig_send(self, action)

    robot_cfg = FrankaRobotConfig(
        mock=True,
        calibration_dir=tmp_path,
        use_gripper=True,
        gripper_mode="grasp",
        gripper_binarize=True,
    )
    target = [q + (0.1 if i == 0 else 0.0) for i, q in enumerate(MOCK_INITIAL_Q)]

    monkeypatch = pytest.MonkeyPatch()
    monkeypatch.setattr(FrankaRobot, "send_action", spy_send)
    try:
        summary = home.home_franka(
            robot_cfg,
            target_q=target,
            gripper_width=0.06,
            max_velocity=0.2,
            fps=30.0,
        )
    finally:
        monkeypatch.undo()

    assert summary["status"] == "homed"
    assert summary["initial_gap_rad"] == pytest.approx(0.1)
    assert summary["final_joint_error_rad"] == pytest.approx(0.0)
    assert summary["final_q"] == pytest.approx(target)
    assert summary["gripper_target"] == pytest.approx(0.06)
    assert len(sent_actions) > 5
    # Verify monotonic smooth ramp rather than single-step jump.
    j1_steps = [a["joint_1.pos"] for a in sent_actions]
    assert j1_steps[0] < target[0]
    assert j1_steps[-1] == pytest.approx(target[0])
    assert all(b >= a for a, b in zip(j1_steps[:-1], j1_steps[1:], strict=True))


def test_home_cli_entrypoint_with_default_mock_pose(capsys):
    rc = home.main(["--mock", "--max-velocity", "0.5"])
    assert rc == 0
    payload = json.loads(capsys.readouterr().out.strip())
    assert payload["status"] == "homed"
    assert payload["target"] == pytest.approx(list(FR3_DEFAULT_HOME_Q))
    assert payload["final_q"] == pytest.approx(list(FR3_DEFAULT_HOME_Q))
    assert payload["gripper_target"] == pytest.approx(0.08)


def test_home_cli_accepts_comma_separated_joints_and_keep_gripper(capsys):
    target = [round(v, 4) for v in MOCK_INITIAL_Q]
    joints_arg = ",".join(str(v) for v in target)
    rc = home.main(["--mock", "--joints", joints_arg, "--keep-gripper"])
    assert rc == 0
    payload = json.loads(capsys.readouterr().out.strip())
    assert payload["status"] == "homed"
    assert payload["final_q"] == pytest.approx(target)
    assert payload["gripper_target"] == pytest.approx(0.08)


def test_home_rejects_excessive_initial_gap_before_moving(tmp_path, monkeypatch):
    sent = []
    monkeypatch.setattr(FrankaRobot, "send_action", lambda self, a: sent.append(a))
    robot_cfg = FrankaRobotConfig(mock=True, use_gripper=False, calibration_dir=tmp_path)
    target = [q + (0.3 if i == 0 else 0.0) for i, q in enumerate(MOCK_INITIAL_Q)]
    with pytest.raises(RuntimeError, match="exceeds max_gap"):
        home.home_franka(robot_cfg, target_q=target, max_gap_rad=0.2)
    assert not sent


def test_home_rejects_read_only_config(tmp_path):
    robot_cfg = FrankaRobotConfig(mock=True, read_only=True, calibration_dir=tmp_path)
    with pytest.raises(RuntimeError, match="read_only"):
        home.home_franka(robot_cfg)


def test_parse_joints_rejects_wrong_length():
    with pytest.raises(ValueError, match="exactly 7"):
        home._parse_joints("[0.0, 0.1]")
    assert len(JOINT_NAMES) == 7
