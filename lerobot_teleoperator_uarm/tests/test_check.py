"""Diagnostic CLI validation and resource cleanup without physical hardware."""

import json
from pathlib import Path

import pytest

from lerobot_teleoperator_uarm import check


@pytest.mark.parametrize(
    "args",
    [
        ["--duration", "0"],
        ["--duration", "nan"],
        ["--hz", "-1"],
        ["--hz", "inf"],
        ["--servo-ids", ""],
        ["--servo-ids", "1,1"],
        ["--servo-ids", "one"],
        ["--servo-ids", "-1"],
        ["--backend", "feetech", "--servo-ids", "254"],
        ["--mock", "maybe"],
        ["--read-timeout-s", "0"],
        ["--command-delay-s", "-1"],
        ["--port", ""],
    ],
)
def test_invalid_arguments_never_construct_device(monkeypatch, args):
    def unexpected_device(config):
        pytest.fail("Invalid options must not construct a device")

    monkeypatch.setattr(check, "UArm", unexpected_device)
    with pytest.raises(SystemExit) as error:
        check.main(args)
    assert error.value.code == 2


@pytest.mark.parametrize("backend,first_id", [("zhonglin", 0), ("feetech", 1)])
def test_mock_check_reports_all_ids_and_does_not_calibrate(monkeypatch, capsys, backend, first_id):
    instances = []
    original = check.UArm

    class ObservedUArm(original):
        def __init__(self, config):
            super().__init__(config)
            self.requested_calibration = None
            instances.append(self)

        def connect(self, calibrate=True):
            self.requested_calibration = calibrate
            super().connect(calibrate=calibrate)

        def calibrate(self):
            pytest.fail("Raw diagnostics must not save a neutral pose")

    monkeypatch.setattr(check, "UArm", ObservedUArm)
    assert check.main(["--mock", "true", "--backend", backend, "--duration", "0.06", "--hz", "100"]) == 0
    rows = [json.loads(line) for line in capsys.readouterr().out.splitlines()]
    samples = [row for row in rows if row["type"] == "sample"]
    assert samples
    assert all(set(row["positions"]) == {str(i) for i in range(first_id, first_id + 8)} for row in samples)
    assert all(row["unit"] == "raw_encoder_value" and row["mock"] is True for row in samples)
    assert all(row["age_s"] >= 0 and row["sequence"] >= 1 for row in samples)
    assert rows[-1]["type"] == "summary"
    assert rows[-1]["samples"] == len(samples)
    assert rows[-1]["observed_new_sweeps"] == samples[-1]["sequence"] - samples[0]["sequence"]
    device = instances[0]
    assert device.requested_calibration is False
    assert not device.config.release_torque
    assert not device.is_calibrated
    assert not device.is_connected
    assert not Path(device.config.calibration_dir).exists()


@pytest.mark.parametrize(
    "failure,expected_status", [(RuntimeError("serial unavailable"), 1), (KeyboardInterrupt(), 130)]
)
def test_connection_failure_or_interrupt_always_disconnects(monkeypatch, capsys, failure, expected_status):
    instances = []

    class FailingDevice:
        def __init__(self, config):
            self.config = config
            self.disconnected = False
            instances.append(self)

        def connect(self, calibrate):
            assert calibrate is False
            raise failure

        def disconnect(self):
            self.disconnected = True

    monkeypatch.setattr(check, "UArm", FailingDevice)
    assert check.main(["--mock"]) == expected_status
    assert instances[0].disconnected
    assert not Path(instances[0].config.calibration_dir).exists()
    assert capsys.readouterr().err


def test_sample_failure_and_disconnect_failure_report_nonzero(monkeypatch, capsys):
    class FailingDevice:
        def __init__(self, config):
            pass

        def connect(self, calibrate):
            pass

        def get_raw_sample(self):
            raise TimeoutError("stale encoders")

        def disconnect(self):
            raise RuntimeError("close failed")

    monkeypatch.setattr(check, "UArm", FailingDevice)
    assert check.main(["--mock", "--duration", "0.01"]) == 1
    errors = capsys.readouterr().err
    assert "stale encoders" in errors
    assert "close failed" in errors
