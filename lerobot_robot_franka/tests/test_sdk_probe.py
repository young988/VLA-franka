import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

_SPEC = importlib.util.spec_from_file_location(
    "franka_sdk_probe", Path(__file__).resolve().parents[1] / "examples" / "probe_async_position.py"
)
probe = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(probe)


class FakeClock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now

    def sleep(self, duration):
        assert duration >= 0
        self.now += duration


class FakeSDK:
    def __init__(self, failure=None):
        self.failure = failure
        self.calls = []
        self.states = []
        self.targets = []
        self.feedback_arguments = []
        self.initial_q = [0.1, -0.8, 0.2, -2.6, 0.3, 1.4, 0.5]
        self.RealtimeConfig = SimpleNamespace(kIgnore="ignore")
        self.AsyncPositionControlHandler = SimpleNamespace(
            Configuration=lambda **kwargs: SimpleNamespace(**kwargs),
            JointPositionTarget=lambda **kwargs: SimpleNamespace(**kwargs),
            configure=self.configure,
        )

    def Robot(self, robot_ip, realtime):
        self.calls.append("connect")
        assert robot_ip == "172.16.0.2"
        assert realtime == "ignore"
        return self

    def read_once(self):
        self.calls.append("read")
        # Later measured poses differ, so accidentally accumulating offsets or
        # rebuilding targets from fresh observations is detectable.
        drift = len(self.states) * 0.0002
        state = SimpleNamespace(
            q=[q + drift for q in self.initial_q],
            q_d=list(self.initial_q),
            dq_d=[0.0] * 7,
            robot_mode=SimpleNamespace(name="Idle"),
            current_errors=False,
            last_motion_errors=False,
            control_command_success_rate=1.0,
            time=SimpleNamespace(to_sec=lambda: 1.0),
        )
        self.states.append(state)
        return state

    def configure(self, robot, configuration):
        self.calls.append("configure")
        assert robot is self
        self.configuration = configuration
        if self.failure == "configure":
            return SimpleNamespace(handler=None, error_message="configure failed")
        return SimpleNamespace(handler=self, error_message=None)

    def get_target_feedback(self, *args):
        self.calls.append("feedback")
        self.feedback_arguments.append(args)
        return SimpleNamespace(
            status=SimpleNamespace(name="kAborted" if self.failure == "aborted" else "kExecuting"),
            error_message="feedback failed" if self.failure == "feedback" else None,
        )

    def set_joint_position_target(self, target):
        self.calls.append("send")
        self.targets.append(list(target.joint_positions))
        return SimpleNamespace(
            was_successful=self.failure != "send",
            error_message="send failed" if self.failure == "send" else None,
        )

    def stop_control(self):
        self.calls.append("handler_stop")
        if self.failure == "handler_stop":
            raise RuntimeError("handler stop failed")

    def stop(self):
        self.calls.append("robot_stop")


def run(sdk, argv=()):
    clock = FakeClock()
    events = []
    probe.run_probe(probe.parse_args(list(argv)), sdk, events.append, clock=clock, sleep=clock.sleep)
    return events


def test_readonly_does_not_configure_or_stop_robot():
    sdk = FakeSDK()
    events = run(sdk)
    assert sdk.calls == ["connect", "read"]
    assert events[-1]["event"] == "initial_state"
    assert events[-1]["state"]["q"] == sdk.initial_q


@pytest.mark.parametrize("resend_hz", [0, 50])
def test_fixed_target_is_sent_once_or_repeated_without_accumulation(resend_hz):
    sdk = FakeSDK()
    events = run(
        sdk, ["--execute", "--seconds", "0.1", "--delta-rad", "-0.002", "--resend-hz", str(resend_hz)]
    )
    expected = list(sdk.initial_q)
    expected[3] -= 0.002
    assert sdk.targets
    assert all(target == expected for target in sdk.targets)
    assert (len(sdk.targets) == 1) if resend_hz == 0 else (len(sdk.targets) >= 3)
    assert sdk.calls[-3:] == ["handler_stop", "robot_stop", "read"]
    assert events[-1]["event"] == "completed"
    assert events[-1]["measured_change_rad"] != [0.0] * 7


@pytest.mark.parametrize("feedback", ["native", "state"])
def test_feedback_uses_selected_public_overload_and_logs_state_first(feedback):
    sdk = FakeSDK()
    events = run(sdk, ["--execute", "--seconds", "0.04", "--feedback", feedback])
    assert sdk.feedback_arguments
    if feedback == "native":
        assert all(args == () for args in sdk.feedback_arguments)
    else:
        assert [args[0] for args in sdk.feedback_arguments] == sdk.states[1:-1]
    for index, event in enumerate(events):
        if event == {"event": "calling", "method": "handler.get_target_feedback"}:
            assert events[index - 1]["event"] == "sample"


@pytest.mark.parametrize(
    ("failure", "message", "stops"),
    [
        ("configure", "configure failed", ["robot_stop"]),
        ("feedback", "feedback failed", ["handler_stop", "robot_stop"]),
        ("aborted", "Native async control aborted", ["handler_stop", "robot_stop"]),
        ("send", "send failed", ["handler_stop", "robot_stop"]),
        ("handler_stop", "handler stop failed", ["handler_stop", "robot_stop"]),
    ],
)
def test_sdk_failures_attempt_stop(failure, message, stops):
    sdk = FakeSDK(failure)
    with pytest.raises(RuntimeError, match=message):
        run(sdk, ["--execute", "--seconds", "0.04"])
    assert sdk.calls[-len(stops) :] == stops


def test_cancelled_probe_does_not_send_any_target():
    sdk = FakeSDK()
    clock = FakeClock()
    probe.run_probe(
        probe.parse_args(["--execute"]),
        sdk,
        lambda event: None,
        clock=clock,
        sleep=clock.sleep,
        cancelled=lambda: True,
    )
    assert sdk.targets == []
    assert sdk.calls == []


def test_cancellation_during_initial_read_prevents_configure_and_stop():
    sdk = FakeSDK()
    clock = FakeClock()
    probe.run_probe(
        probe.parse_args(["--execute"]),
        sdk,
        lambda event: None,
        clock=clock,
        sleep=clock.sleep,
        cancelled=lambda: bool(sdk.states),
    )
    assert sdk.calls == ["connect", "read"]
    assert sdk.targets == []


def test_cancellation_during_feedback_prevents_next_send():
    sdk = FakeSDK()
    clock = FakeClock()
    cancelled = False
    original_feedback = sdk.get_target_feedback

    def feedback(*args):
        nonlocal cancelled
        if sdk.targets:
            cancelled = True
        return original_feedback(*args)

    sdk.get_target_feedback = feedback
    probe.run_probe(
        probe.parse_args(["--execute", "--resend-hz", "50"]),
        sdk,
        lambda event: None,
        clock=clock,
        sleep=clock.sleep,
        cancelled=lambda: cancelled,
    )
    assert len(sdk.targets) == 1
    assert sdk.calls[-3:] == ["handler_stop", "robot_stop", "read"]


@pytest.mark.parametrize("ignores_terminate", [False, True])
def test_supervisor_timeout_bounds_blocked_sdk_call(monkeypatch, capsys, ignores_terminate):
    stage = {"event": "calling", "method": "handler.get_target_feedback"}
    operations = []

    class FakeConnection:
        def __init__(self):
            self.pending = True
            self.closed = False

        def poll(self, timeout):
            assert timeout == 0.05
            return self.pending

        def recv(self):
            self.pending = False
            return stage

        def close(self):
            self.closed = True

    class FakeEvent:
        def __init__(self):
            self.cancelled = False

        def set(self):
            operations.append("cancel")
            self.cancelled = True

    class FakeProcess:
        def __init__(self):
            self.alive = False
            self.exitcode = None
            self.closed = False

        def start(self):
            self.alive = True

        def is_alive(self):
            return self.alive

        def join(self, timeout=None):
            # A live, blocked SDK worker must never receive an unbounded join.
            if self.alive:
                assert timeout is not None and 0 < timeout <= 1
            operations.append(("join", timeout))

        def terminate(self):
            operations.append("terminate")
            if not ignores_terminate:
                self.alive = False
                self.exitcode = -15

        def kill(self):
            operations.append("kill")
            self.alive = False
            self.exitcode = -9

        def close(self):
            assert not self.alive
            self.closed = True

    receiver, sender = FakeConnection(), FakeConnection()
    cancel = FakeEvent()
    process = FakeProcess()

    def make_process(*, target, args):
        assert target is probe._worker
        assert args[1:] == (sender, cancel)
        return process

    context = SimpleNamespace(
        Pipe=lambda duplex: (receiver, sender), Event=lambda: cancel, Process=make_process
    )
    monkeypatch.setattr(probe.mp, "get_context", lambda method: context)
    timestamps = iter([0.0, 13.0])
    monkeypatch.setattr(probe, "time", SimpleNamespace(monotonic=lambda: next(timestamps)))

    assert probe.main(["--execute", "--seconds", "2"]) == 2

    output = [json.loads(line) for line in capsys.readouterr().out.splitlines()]
    assert output[0] == stage
    assert output[-1]["event"] == "interrupted"
    assert output[-1]["reason"] == "TimeoutError"
    assert output[-1]["last_event"] == stage
    assert output[-1]["physical_stop_confirmed"] is False
    assert cancel.cancelled
    assert operations.index("cancel") < operations.index("terminate")
    assert ("kill" in operations) == ignores_terminate
    assert not process.is_alive()
    assert process.closed and receiver.closed and sender.closed


@pytest.mark.parametrize(
    "argv",
    [
        ["--joint", "0"],
        ["--joint", "8"],
        ["--delta-rad", "0"],
        ["--delta-rad", "0.011"],
        ["--delta-rad", "nan"],
        ["--seconds", "0"],
        ["--seconds", "11"],
        ["--seconds", "inf"],
        ["--resend-hz", "-1"],
        ["--resend-hz", "101"],
        ["--resend-hz", "nan"],
        ["--feedback", "invalid"],
        ["--maximum-joint-velocities", "1", "1", "1", "1", "1", "1"],
        ["--maximum-joint-velocities", "0", "1", "1", "1", "1", "1", "1"],
        ["--maximum-joint-velocities", "1", "1", "1", "1", "1", "1", "nan"],
    ],
)
def test_invalid_probe_arguments_are_rejected(argv):
    with pytest.raises(SystemExit) as exc:
        probe.parse_args(argv)
    assert exc.value.code == 2
