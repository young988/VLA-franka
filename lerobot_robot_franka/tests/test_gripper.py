"""Spawn-process integration tests using a disk-backed fake SDK, never hardware."""

import json
import multiprocessing as mp
import os
import signal
import time
from pathlib import Path

import pytest

from lerobot_robot_franka.gripper import GripperWorker

FAKE_SDK = """
import json
import os
import time
from pathlib import Path
from types import SimpleNamespace


class Gripper:
    def __init__(self, robot_ip):
        self.root = Path(robot_ip)
        self.mode = (self.root / "mode").read_text()
        self.width = 0.08
        self.max_width = 0.0 if self.mode == "unhomed" else 0.08
        self.is_grasped = False
        self.log("connect")
        if self.mode == "connect_error":
            raise RuntimeError("fake connection failure")

    def log(self, operation, **values):
        record = {"operation": operation, "pid": os.getpid(), **values}
        with (self.root / "events.jsonl").open("a") as stream:
            stream.write(json.dumps(record) + "\\n")

    def read_once(self):
        return SimpleNamespace(width=self.width, max_width=self.max_width, is_grasped=self.is_grasped)

    def move(self, width, speed):
        self.log("move", width=width, speed=speed)
        if self.mode == "move_error":
            raise RuntimeError("fake move exception")
        if self.mode == "move_false":
            return False
        if self.mode == "hang":
            time.sleep(30)
        if self.mode == "slow":
            time.sleep(0.35)
        self.width = width
        self.is_grasped = False
        return True

    def homing(self):
        self.log("homing")
        self.width = 0.08
        self.max_width = 0.08
        return True

    def grasp(self, width, speed, force, epsilon_inner, epsilon_outer):
        self.log("grasp", width=width, force=force, speed=speed,
                 epsilon_inner=epsilon_inner, epsilon_outer=epsilon_outer)
        if self.mode == "grasp_false":
            return False
        if self.mode == "slow_grasp":
            time.sleep(0.35)
        self.width = max(width, 0.03) if self.mode == "object_contact" else width
        self.is_grasped = True
        return width - epsilon_inner < self.width < width + epsilon_outer

    def stop(self):
        self.log("stop")
        return True
"""


@pytest.fixture
def fake_gripper(tmp_path, monkeypatch):
    (tmp_path / "pylibfranka.py").write_text(FAKE_SDK)
    (tmp_path / "mode").write_text("normal")
    monkeypatch.syspath_prepend(str(tmp_path))
    workers = []

    def create(mode="normal", **kwargs):
        (tmp_path / "mode").write_text(mode)
        worker = GripperWorker(str(tmp_path), timeout=kwargs.pop("timeout", 10.0), **kwargs)
        workers.append(worker)
        return worker

    yield create, tmp_path
    for worker in workers:
        worker.disconnect()


def events(root):
    path = root / "events.jsonl"
    return [json.loads(line) for line in path.read_text().splitlines()] if path.exists() else []


def wait_for(predicate, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        result = predicate()
        if result:
            return result
        time.sleep(0.01)
    raise AssertionError("Timed out waiting for fake gripper")


def _abandon_gripper(root):
    """Simulate abrupt parent loss without multiprocessing's atexit cleanup."""
    root = Path(root)
    worker = GripperWorker(str(root), timeout=10.0)
    worker.connect()
    worker.send_target(0.04)
    (root / "worker.pid").write_text(str(worker._process.pid))
    wait_for(lambda: any(event["operation"] == "move" for event in events(root)))
    os._exit(0)


def _process_is_live(pid):
    # A reparented child can briefly remain a zombie until the system reaps it.
    stat_path = Path(f"/proc/{pid}/stat")
    try:
        return stat_path.read_text().rsplit(")", 1)[1].split()[0] != "Z"
    except FileNotFoundError:
        return False


def test_connect_only_reads_and_disconnect_reaps_process(fake_gripper):
    create, root = fake_gripper
    worker = create()
    worker.connect()
    state = worker.get_state()
    pid = worker._process.pid
    assert worker.is_connected
    assert state["width"] == 0.08
    assert state["timestamp"] <= time.monotonic()
    assert not state["stale"]
    assert [event["operation"] for event in events(root)] == ["connect"]
    worker.disconnect()
    worker.disconnect()
    assert not worker.is_connected
    assert pid not in {child.pid for child in mp.active_children()}
    assert [event["operation"] for event in events(root)] == ["connect"]


def test_move_is_nonblocking_latest_value_wins_and_state_is_measured(fake_gripper):
    create, root = fake_gripper
    worker = create("slow")
    worker.connect()
    start = time.monotonic()
    assert worker.send_target(0.06) == 0.06
    assert time.monotonic() - start < 0.1
    wait_for(lambda: any(event["operation"] == "move" for event in events(root)))
    state = worker.get_state()
    assert state["width"] == 0.08
    assert state["moving"] and state["stale"]
    original_timestamp = state["timestamp"]
    for target in (0.05, 0.04, 0.03):
        worker.send_target(target)
    assert worker.get_state()["timestamp"] == original_timestamp
    wait_for(lambda: worker.get_state()["width"] == 0.03)
    moves = [event["width"] for event in events(root) if event["operation"] == "move"]
    assert moves == [0.06, 0.03]
    assert not worker.get_state()["stale"]
    for _ in range(20):
        assert worker.send_target(0.0305) == 0.03
    time.sleep(0.08)
    assert len([event for event in events(root) if event["operation"] == "move"]) == 2


def test_streaming_grasp_keeps_contact_measurement_and_requested_target_distinct(fake_gripper):
    create, root = fake_gripper
    worker = create(
        "object_contact",
        command_mode="grasp",
        grasp_force=35.0,
        epsilon_inner=0.002,
        epsilon_outer=0.07,
    )
    worker.connect()
    assert worker.send_target(0.0) == 0.0
    wait_for(lambda: worker.get_state()["is_grasped"])
    assert worker.get_state()["width"] == 0.03
    for _ in range(20):
        assert worker.send_target(0.0) == 0.0
    time.sleep(0.08)
    grasps = [event for event in events(root) if event["operation"] == "grasp"]
    assert len(grasps) == 1
    assert grasps[0]["width"] == 0.0
    assert grasps[0]["force"] == 35.0
    assert grasps[0]["epsilon_inner"] == 0.002
    assert grasps[0]["epsilon_outer"] == 0.07
    assert worker.send_target(0.08) == 0.08
    wait_for(lambda: worker.get_state()["width"] == 0.08)
    assert not worker.get_state()["is_grasped"]
    actions = [event["operation"] for event in events(root) if event["operation"] in {"move", "grasp"}]
    assert actions == ["grasp", "move"]


def test_streaming_grasp_does_not_reissue_grasp_while_already_grasped(fake_gripper):
    create, root = fake_gripper
    worker = create(
        "object_contact",
        command_mode="grasp",
        grasp_force=20.0,
        epsilon_inner=0.09,
        epsilon_outer=0.09,
    )
    worker.connect()
    assert worker.send_target(0.02) == 0.02
    wait_for(lambda: worker.get_state()["is_grasped"])
    assert worker.get_state()["width"] == 0.03
    # Further closing targets smaller than the held object width must not re-grasp.
    assert worker.send_target(0.01) == 0.01
    assert worker.send_target(0.0) == 0.0
    time.sleep(0.1)
    assert worker.get_state()["is_grasped"]
    grasps = [event for event in events(root) if event["operation"] == "grasp"]
    assert len(grasps) == 1
    # Opening past the held object width cleanly releases via move().
    assert worker.send_target(0.08) == 0.08
    wait_for(lambda: worker.get_state()["width"] == 0.08)
    assert not worker.get_state()["is_grasped"]


def test_streaming_direction_uses_measured_width_after_previous_motion(fake_gripper):
    create, root = fake_gripper
    worker = create("slow_grasp", command_mode="grasp")
    worker.connect()
    worker.send_target(0.02)
    wait_for(lambda: any(event["operation"] == "grasp" for event in events(root)))
    assert worker.get_state()["width"] == 0.08
    # This is opening relative to the pending 0.02 m grasp, even though the
    # parent's last completed measurement still says 0.08 m.
    worker.send_target(0.06)
    wait_for(lambda: worker.get_state()["width"] == 0.06)
    actions = [event["operation"] for event in events(root) if event["operation"] in {"move", "grasp"}]
    assert actions == ["grasp", "move"]


def test_failed_streaming_grasp_propagates_and_is_not_retried(fake_gripper):
    create, root = fake_gripper
    worker = create("grasp_false", command_mode="grasp")
    worker.connect()
    worker.send_target(0.0)
    wait_for(lambda: not worker.is_connected)
    with pytest.raises(RuntimeError, match="grasp returned False"):
        worker.send_target(0.0)
    assert len([event for event in events(root) if event["operation"] == "grasp"]) == 1


def test_ignore_stream_failures_keeps_worker_alive_after_blocked_grasp_or_move(fake_gripper):
    create, root = fake_gripper
    worker = create("grasp_false", command_mode="grasp", ignore_stream_failures=True)
    worker.connect()
    worker.send_target(0.0)
    wait_for(lambda: any(event["operation"] == "grasp" for event in events(root)))
    time.sleep(0.08)
    assert worker.is_connected
    assert worker.get_state()["width"] == 0.08
    # Subsequent target still executes cleanly after a failed grasp.
    worker.send_target(0.04)
    wait_for(lambda: sum(event["operation"] == "grasp" for event in events(root)) == 2)
    assert worker.is_connected
    # Explicit blocking grasp() still reports failures even when streaming ignores them.
    with pytest.raises(RuntimeError, match="grasp returned False"):
        worker.grasp(0.0, 20.0)
    worker.disconnect()

    worker2 = create("move_error", command_mode="move", ignore_stream_failures=True)
    worker2.connect()
    worker2.send_target(0.02)
    wait_for(lambda: any(event["operation"] == "move" for event in events(root)))
    time.sleep(0.08)
    assert worker2.is_connected
    assert worker2.get_state()["width"] == 0.08
    worker2.disconnect()


def test_ignore_stream_failures_stops_and_retries_same_target_after_cooldown(fake_gripper):
    create, root = fake_gripper
    worker = create(
        "grasp_false",
        command_mode="grasp",
        ignore_stream_failures=True,
        failure_retry_cooldown=0.1,
    )
    worker.connect()
    worker.send_target(0.0)
    wait_for(lambda: any(event["operation"] == "stop" for event in events(root)))
    # Immediately repeating the failed target within cooldown does not spam the SDK.
    worker.send_target(0.0)
    time.sleep(0.04)
    assert sum(event["operation"] == "grasp" for event in events(root)) == 1
    # After cooldown expires, the same target is retried instead of staying latched.
    time.sleep(0.08)
    worker.send_target(0.0)
    wait_for(lambda: sum(event["operation"] == "grasp" for event in events(root)) == 2)
    assert worker.is_connected
    worker.disconnect()


@pytest.mark.parametrize(
    "mode,match", [("move_false", "returned False"), ("move_error", "fake move exception")]
)
def test_sdk_failures_propagate_and_do_not_retry(fake_gripper, mode, match):
    create, root = fake_gripper
    worker = create(mode)
    worker.connect()
    worker.send_target(0.02)
    wait_for(lambda: not worker.is_connected)
    with pytest.raises(RuntimeError, match=match):
        worker.get_state()
    with pytest.raises(RuntimeError, match=match):
        worker.send_target(0.02)
    assert len([event for event in events(root) if event["operation"] == "move"]) == 1


def test_connect_failure_is_reported_and_reaped(fake_gripper):
    create, _ = fake_gripper
    worker = create("connect_error")
    with pytest.raises(RuntimeError, match="fake connection failure"):
        worker.connect()
    assert not worker.is_connected
    assert worker._process is None


def test_explicit_homing_grasp_and_stop(fake_gripper):
    create, root = fake_gripper
    worker = create()
    worker.connect()
    assert worker.homing()
    assert worker.grasp(0.025, 20.0)
    assert worker.get_state()["is_grasped"]
    assert worker.get_state()["width"] == 0.025
    worker.stop()
    assert worker.is_connected
    assert [event["operation"] for event in events(root)].count("homing") == 1
    assert [event["operation"] for event in events(root)].count("grasp") == 1


def test_unhomed_hand_can_connect_and_be_explicitly_homed(fake_gripper):
    create, root = fake_gripper
    worker = create("unhomed")
    worker.connect()
    assert worker.get_state()["max_width"] == 0
    assert not any(event["operation"] in {"move", "homing", "grasp"} for event in events(root))
    with pytest.raises(RuntimeError, match="homing"):
        worker.send_target(0)
    assert worker.homing()
    assert worker.get_state()["max_width"] == 0.08


def test_disconnect_interrupts_hung_sdk_call_and_reaps_children(fake_gripper):
    create, root = fake_gripper
    worker = create("hang")
    worker.connect()
    worker.send_target(0.01)
    wait_for(lambda: any(event["operation"] == "move" for event in events(root)))
    pid = worker._process.pid
    worker.timeout = 0.3
    start = time.monotonic()
    worker.disconnect()
    assert time.monotonic() - start < 2.5
    assert pid not in {child.pid for child in mp.active_children()}
    assert not any(child.name.startswith("franka-gripper") for child in mp.active_children())


@pytest.mark.skipif(not Path("/proc").is_dir(), reason="Linux process lifecycle verification")
def test_parent_death_stops_and_exits_gripper_worker(fake_gripper):
    _, root = fake_gripper
    (root / "mode").write_text("slow")
    parent = mp.get_context("spawn").Process(target=_abandon_gripper, args=(str(root),))
    parent.start()
    pid = None
    try:
        parent.join(20.0)
        assert parent.exitcode == 0
        pid = int((root / "worker.pid").read_text())
        wait_for(lambda: any(event["operation"] == "stop" for event in events(root)))
        wait_for(lambda: not _process_is_live(pid))
        assert [event["operation"] for event in events(root)].count("move") == 1
    finally:
        if parent.is_alive():
            parent.terminate()
            parent.join(2.0)
        parent.close()
        if pid is None and (root / "worker.pid").exists():
            pid = int((root / "worker.pid").read_text())
        if pid is not None and _process_is_live(pid):
            os.kill(pid, signal.SIGTERM)


def test_targets_are_clipped_and_invalid_numbers_rejected(fake_gripper):
    create, _ = fake_gripper
    worker = create()
    worker.connect()
    assert worker.send_target(2.0) == 0.08
    assert worker.send_target(-1.0) == 0.0
    for value in (float("nan"), float("inf"), True):
        with pytest.raises(ValueError):
            worker.send_target(value)
    with pytest.raises(ValueError):
        worker.grasp(0.02, -1)
    with pytest.raises(ValueError, match="continuous grasp force"):
        worker.grasp(0.02, 71)


@pytest.mark.parametrize(
    "kwargs",
    [
        dict(speed=0.2),
        dict(max_width=0.1),
        dict(timeout=0),
        dict(command_tolerance=float("nan")),
        dict(command_mode="invalid"),
        dict(grasp_force=71),
        dict(grasp_force=0),
        dict(epsilon_inner=0),
        dict(epsilon_outer=0),
        dict(epsilon_outer=float("inf")),
        dict(epsilon_inner=float("nan")),
    ],
)
def test_configuration_validation(kwargs):
    with pytest.raises(ValueError):
        GripperWorker("never-connected.invalid", **kwargs)
