"""Deterministic encoders and serial ports; tests never open physical hardware."""

from collections import deque
from typing import Any

import pytest

from lerobot_teleoperator_uarm import UArm, UArmConfig


@pytest.fixture(autouse=True)
def isolate_dataset_cache(monkeypatch, tmp_path):
    import datasets.config

    monkeypatch.setattr(datasets.config, "HF_DATASETS_CACHE", tmp_path / "hf_datasets_cache")


class FakeReader:
    def __init__(self, config: UArmConfig) -> None:
        center = 1500 if config.backend == "zhonglin" else 2048
        self.positions = dict.fromkeys(config.all_servo_ids, center)
        self.is_connected = False
        self.torque_disabled = False
        self.error: Exception | None = None

    def connect(self) -> None:
        self.is_connected = True

    def disable_torque(self) -> None:
        self.torque_disabled = True

    def read_positions(self) -> dict[int, int]:
        if self.error is not None:
            raise self.error
        return dict(self.positions)

    def close(self) -> None:
        self.is_connected = False


@pytest.fixture
def uarm_factory(monkeypatch, tmp_path):
    import lerobot_teleoperator_uarm.uarm as uarm_module

    devices = []
    selected = []
    monkeypatch.setattr(uarm_module, "make_reader", lambda config: selected[-1])

    def make(**kwargs):
        kwargs.setdefault("poll_hz", 2)
        kwargs.setdefault("smoothing_alpha", 1.0)
        kwargs.setdefault("joint_deadband_rad", 0.0)
        config = UArmConfig(calibration_dir=tmp_path, **kwargs)
        reader = FakeReader(config)
        selected.append(reader)
        device = UArm(config)
        devices.append(device)
        return device, reader

    yield make
    for device in devices:
        device.disconnect()


class FakeSerial:
    def __init__(self, **kwargs: Any) -> None:
        self.kwargs = kwargs
        self.is_open = True
        self.writes: list[bytes] = []
        self.responses: dict[int, list[bytes]] = {}
        self.buffer: deque[bytes] = deque()

    def reset_input_buffer(self) -> None:
        self.buffer.clear()

    def write(self, data: bytes) -> int:
        self.writes.append(data)
        if data.endswith(b"PRAD!"):
            servo_id = int(data[1:4])
            self.buffer.extend(self.responses.get(servo_id, [f"#{servo_id:03d}P1500!".encode()]))
        return len(data)

    @property
    def in_waiting(self) -> int:
        return len(self.buffer[0]) if self.buffer else 0

    def read(self, length: int) -> bytes:
        if not self.buffer:
            return b""
        data = self.buffer.popleft()
        if len(data) > length:
            self.buffer.appendleft(data[length:])
        return data[:length]

    def close(self) -> None:
        self.is_open = False


@pytest.fixture
def serial_port(monkeypatch):
    from lerobot_teleoperator_uarm import readers

    port = FakeSerial()

    def make(**kwargs):
        port.kwargs = kwargs
        return port

    monkeypatch.setattr(readers.serial, "Serial", make)
    return port
