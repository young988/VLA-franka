"""Exercise keyboard state without opening a display or capturing real keys."""

import math
from types import SimpleNamespace

import pytest

from lerobot_robot_franka import keyboard_input
from lerobot_robot_franka.keyboard_input import KeyboardInput


class FakeListener:
    def __init__(self, on_press, on_release):
        self.on_press = on_press
        self.on_release = on_release
        self.alive = False
        self.stopped = False
        self.joined = False

    def start(self):
        self.alive = True

    def is_alive(self):
        return self.alive

    def stop(self):
        self.stopped = True
        self.alive = False

    def join(self, timeout):
        assert timeout == 1.0
        self.joined = True


@pytest.fixture
def keyboard(monkeypatch):
    monkeypatch.setattr(keyboard_input, "_can_capture", lambda: True)
    monkeypatch.setattr(keyboard_input, "_create_listener", FakeListener)
    with KeyboardInput() as keyboard:
        yield keyboard


@pytest.mark.parametrize(
    ("key", "component", "axis", "sign"),
    [
        ("w", "translation", 0, 1),
        ("s", "translation", 0, -1),
        ("a", "translation", 1, 1),
        ("d", "translation", 1, -1),
        ("r", "translation", 2, 1),
        ("f", "translation", 2, -1),
        ("i", "rotation", 0, 1),
        ("k", "rotation", 0, -1),
        ("j", "rotation", 1, 1),
        ("l", "rotation", 1, -1),
        ("u", "rotation", 2, 1),
        ("o", "rotation", 2, -1),
    ],
)
def test_mappings_and_release(keyboard, key, component, axis, sign):
    keyboard.on_press(SimpleNamespace(name="space"))
    keyboard.on_press(SimpleNamespace(char=key.upper()))
    command = keyboard.snapshot()
    expected = [0.0, 0.0, 0.0]
    expected[axis] = float(sign)
    assert command.enabled
    assert getattr(command, component) == tuple(expected)
    keyboard.on_release(SimpleNamespace(char=key))
    assert getattr(keyboard.snapshot(), component) == (0.0, 0.0, 0.0)


def test_space_is_required_and_release_zeros_both_groups(keyboard):
    keyboard.on_press("w")
    keyboard.on_press("i")
    command = keyboard.snapshot()
    assert not command.enabled
    assert command.translation == command.rotation == (0.0, 0.0, 0.0)
    keyboard.on_press(" ")
    assert keyboard.snapshot().translation == (1.0, 0.0, 0.0)
    keyboard.on_release("space")
    command = keyboard.snapshot()
    assert not command.enabled
    assert command.translation == command.rotation == (0.0, 0.0, 0.0)


def test_opposing_keys_cancel_and_each_group_is_normalized(keyboard):
    for key in ("space", "w", "s", "a", "r", "i", "j", "u"):
        keyboard.on_press(key)
    command = keyboard.snapshot()
    assert command.translation == pytest.approx((0.0, 1 / math.sqrt(2), 1 / math.sqrt(2)))
    assert command.rotation == pytest.approx((1 / math.sqrt(3),) * 3)
    for key in ("d", "f", "k", "l", "o"):
        keyboard.on_press(key)
    assert keyboard.snapshot().translation == keyboard.snapshot().rotation == (0.0, 0.0, 0.0)


@pytest.mark.parametrize("key,field", [("p", "stop"), ("esc", "quit")])
def test_stop_and_quit_latch(keyboard, key, field):
    keyboard.on_press("space")
    keyboard.on_press("w")
    keyboard.on_press(key)
    keyboard.on_release(key)
    keyboard.on_press("space")
    keyboard.on_press("w")
    command = keyboard.snapshot()
    assert getattr(command, field)
    assert not command.enabled
    assert command.translation == command.rotation == (0.0, 0.0, 0.0)
    assert keyboard._pressed == set()


def test_unknown_keys_are_never_retained_and_repeat_is_idempotent(keyboard):
    for key in ("private", "x", "enter", SimpleNamespace(char="z"), object(), None):
        keyboard.on_press(key)
        keyboard.on_release(key)
    assert keyboard._pressed == set()
    keyboard.on_press("space")
    for _ in range(20):
        keyboard.on_press("W")
    assert keyboard.snapshot().translation == (1.0, 0.0, 0.0)
    keyboard.on_release("w")
    assert keyboard.snapshot().translation == (0.0, 0.0, 0.0)


def test_listener_failure_closes_capture_and_raises(keyboard):
    listener = keyboard._listener
    keyboard.on_press("space")
    keyboard.on_press("w")
    listener.alive = False
    with pytest.raises(RuntimeError, match="stopped unexpectedly"):
        keyboard.snapshot()
    assert listener.stopped and listener.joined
    assert keyboard._pressed == set()
    with pytest.raises(RuntimeError, match="closed"):
        keyboard.start()


def test_context_exception_closes_listener(keyboard):
    listener = keyboard._listener
    with pytest.raises(ValueError, match="runner failure"):
        with keyboard:
            raise ValueError("runner failure")
    assert listener.stopped and listener.joined
    keyboard.close()
    with pytest.raises(RuntimeError, match="not running"):
        keyboard.snapshot()


def test_unsupported_session_never_constructs_listener(monkeypatch):
    monkeypatch.setattr(keyboard_input, "_can_capture", lambda: False)

    def unexpected_listener(*args):
        pytest.fail("Unsupported sessions must not start capture")

    monkeypatch.setattr(keyboard_input, "_create_listener", unexpected_listener)
    with pytest.raises(RuntimeError, match="X11"):
        KeyboardInput().start()


def test_listener_start_failure_cleans_up(monkeypatch):
    listener = FakeListener(None, None)

    def fail_start():
        raise OSError("display unavailable")

    listener.start = fail_start
    monkeypatch.setattr(keyboard_input, "_can_capture", lambda: True)
    monkeypatch.setattr(keyboard_input, "_create_listener", lambda *args: listener)
    with pytest.raises(RuntimeError, match="display unavailable"):
        KeyboardInput().start()
    assert listener.stopped and listener.joined


def test_snapshot_requires_start():
    with pytest.raises(RuntimeError, match="not running"):
        KeyboardInput().snapshot()
