"""Verify standalone lerobot-uarm-init alignment behavior without physical hardware."""

from pathlib import Path

import pytest

from lerobot_teleoperator_uarm import UArmConfig, init


def test_load_configs_accepts_teleop_and_record_json_with_overrides(tmp_path):
    franka = pytest.importorskip("lerobot_robot_franka")
    configs = Path(__file__).resolve().parents[2] / "configs/teleop"
    for name in ("franka_mock.json", "franka_mock_record.json", "franka_real_record.json"):
        teleop_cfg, robot_cfg = init._load_configs(
            configs / name,
            ["--robot.robot_ip=192.0.2.9", f"--teleop.calibration_dir={tmp_path}"],
        )
        assert isinstance(teleop_cfg, UArmConfig)
        assert isinstance(robot_cfg, franka.FrankaRobotConfig)
        assert teleop_cfg.calibration_dir == tmp_path
        assert robot_cfg.robot_ip == "192.0.2.9"
        assert robot_cfg.cameras == {}


def test_mock_init_cli_aligns_franka_to_uarm_pose_slowly_and_cleans_up(tmp_path, capsys):
    franka = pytest.importorskip("lerobot_robot_franka")
    offset_target = [q + (0.05 if i == 0 else 0.0) for i, q in enumerate(franka.config_franka.MOCK_INITIAL_Q)]
    teleop_cfg = UArmConfig(
        mock=True,
        id="init_mock_leader",
        calibration_dir=tmp_path / "uarm",
        joint_offsets=offset_target,
        gripper_servo_id=7,
        gripper_closed_raw=1000,
        gripper_open_raw=2000,
        gripper_output_open=0.08,
    )
    robot_cfg = franka.FrankaRobotConfig(
        mock=True,
        id="init_mock_robot",
        calibration_dir=tmp_path / "franka",
        use_gripper=True,
        max_relative_target=0.01,
    )
    summary = init.align_franka_to_uarm(
        teleop_cfg,
        robot_cfg,
        max_velocity=0.15,
        sample_count=2,
    )
    assert summary["status"] == "aligned"
    assert summary["initial_gap_rad"] == pytest.approx(0.05)
    assert summary["final_joint_error_rad"] == pytest.approx(0.0)
    assert summary["final_q"] == pytest.approx(offset_target)
    # Startup gripper threshold keeps gripper safely open on init.
    assert summary["gripper_target"] == pytest.approx(0.08)


def test_init_cli_entrypoint_with_mock_config_file(tmp_path, capsys):
    import json

    pytest.importorskip("lerobot_robot_franka")
    configs = Path(__file__).resolve().parents[2] / "configs/teleop"
    rc = init.main(
        [
            "--config_path",
            str(configs / "franka_mock.json"),
            f"--teleop.calibration_dir={tmp_path}",
            "--samples",
            "2",
        ]
    )
    assert rc == 0
    out = capsys.readouterr().out.strip()
    assert json.loads(out)["status"] == "aligned"


def test_init_rejects_uncalibrated_real_uarm_before_connecting(tmp_path):
    franka = pytest.importorskip("lerobot_robot_franka")
    teleop_cfg = UArmConfig(
        mock=False,
        id="missing_cal",
        calibration_dir=tmp_path / "uarm",
    )
    robot_cfg = franka.FrankaRobotConfig(mock=True, use_gripper=False, calibration_dir=tmp_path / "franka")
    with pytest.raises(RuntimeError, match="not calibrated"):
        init.align_franka_to_uarm(teleop_cfg, robot_cfg)


def test_init_rejects_excessive_initial_gap_before_moving(tmp_path, monkeypatch):
    franka = pytest.importorskip("lerobot_robot_franka")
    target = [q + (0.3 if i == 0 else 0.0) for i, q in enumerate(franka.config_franka.MOCK_INITIAL_Q)]
    teleop_cfg = UArmConfig(
        mock=True,
        calibration_dir=tmp_path / "uarm",
        joint_offsets=target,
    )
    robot_cfg = franka.FrankaRobotConfig(mock=True, use_gripper=False, calibration_dir=tmp_path / "franka")
    sent = []
    monkeypatch.setattr(franka.FrankaRobot, "send_action", lambda self, a: sent.append(a))
    with pytest.raises(RuntimeError, match="exceeds max_gap"):
        init.align_franka_to_uarm(teleop_cfg, robot_cfg, max_gap_rad=0.2, sample_count=2)
    assert not sent


def test_init_rejects_moving_uarm_during_sampling(tmp_path, monkeypatch):
    franka = pytest.importorskip("lerobot_robot_franka")
    from lerobot_teleoperator_uarm import uarm as uarm_module

    calls = [0]

    def moving_action(self):
        calls[0] += 1
        return {f"joint_{i}.pos": (0.2 if calls[0] > 1 and i == 1 else q) for i, q in enumerate(franka.config_franka.MOCK_INITIAL_Q, 1)}

    monkeypatch.setattr(uarm_module.UArm, "get_action", moving_action)
    teleop_cfg = UArmConfig(mock=True, calibration_dir=tmp_path / "uarm")
    robot_cfg = franka.FrankaRobotConfig(mock=True, use_gripper=False, calibration_dir=tmp_path / "franka")
    with pytest.raises(RuntimeError, match="moved during initial sampling"):
        init.align_franka_to_uarm(teleop_cfg, robot_cfg, sample_count=3, leader_stability_rad=0.05)
