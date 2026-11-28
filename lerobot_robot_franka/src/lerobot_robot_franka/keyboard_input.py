"""Held-key Cartesian commands for the local X11 desktop.

No robot calls happen here. Only the configured control keys are retained; all
other keyboard events are discarded. Direction vectors are dimensionless and
must be multiplied by the runner's linear/angular speeds and timestep.
"""

from __future__ import annotations

import math
import platform
import threading
from dataclasses import dataclass

_DIRECTION_KEYS = frozenset("wsadrfikjluo")
_CONTROL_KEYS = _DIRECTION_KEYS | {"space", "p", "esc"}
_ZERO = (0.0, 0.0, 0.0)


@dataclass(frozen=True)
class KeyboardCommand:
    translation: tuple[float, float, float]
    rotation: tuple[float, float, float]
    enabled: bool
    stop: bool
    quit: bool


def _can_capture() -> bool:
    # LeRobot's predicate rejects headless and Wayland sessions, even when
    # XWayland makes importing pynput appear successful.
    from lerobot.utils.keyboard_input import pynput_can_capture

    return platform.system() == "Linux" and pynput_can_capture()


def _create_listener(on_press, on_release):
    from pynput.keyboard import Listener

    return Listener(on_press=on_press, on_release=on_release)


def _control_key(key) -> str | None:
    if isinstance(key, str):
        value = key
    else:
        value = getattr(key, "char", None) or getattr(key, "name", None)
    if not isinstance(value, str):
        return None
    value = value.lower()
    if value == " ":
        value = "space"
    return value if value in _CONTROL_KEYS else None


def _direction(pressed: set[str], pairs: tuple[tuple[str, str], ...]) -> tuple[float, float, float]:
    values = tuple(float((positive in pressed) - (negative in pressed)) for positive, negative in pairs)
    norm = math.sqrt(sum(value * value for value in values))
    return tuple(value / max(1.0, norm) for value in values)


class KeyboardInput:
    """Capture held control keys until closed, stopped (P), or exited (Esc).

    Use ``with KeyboardInput() as keyboard: command = keyboard.snapshot()``.
    Space must remain held for either direction vector to be nonzero. P latches
    a stop for the lifetime of this object; releasing/repressing keys cannot
    resume it. The runner should stop and exit on either ``stop`` or ``quit``.
    Listener failure raises RuntimeError so the runner can stop the robot in its
    finally block. This listener is global to the desktop while running.
    """

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._pressed: set[str] = set()
        self._stop = False
        self._quit = False
        self._listener = None
        self._closed = False

    def start(self) -> KeyboardInput:
        if self._closed:
            raise RuntimeError("Keyboard input is closed; start a new runner to capture keys again")
        if self._listener is not None:
            return self
        try:
            if not _can_capture():
                raise RuntimeError(
                    "Franka held-key control requires pynput and a local Linux X11 desktop. "
                    "Wayland, headless SSH, and terminal-only input cannot supply reliable key releases."
                )
            self._listener = _create_listener(self.on_press, self.on_release)
            self._listener.start()
            if not self._listener.is_alive():
                raise RuntimeError("Keyboard listener failed to start on the X11 display")
        except Exception as error:
            try:
                self.close()
            except Exception:
                pass
            if isinstance(error, RuntimeError):
                raise
            raise RuntimeError(f"Could not start X11 keyboard capture: {error}") from error
        return self

    def on_press(self, key) -> None:
        """pynput callback; also accepts control-key strings for offline tests."""
        control = _control_key(key)
        if control is None:
            return
        with self._lock:
            if self._closed:
                return
            if control == "p":
                self._stop = True
                self._pressed.clear()
            elif control == "esc":
                self._quit = True
                self._pressed.clear()
            elif not self._stop and not self._quit:
                self._pressed.add(control)

    def on_release(self, key) -> None:
        control = _control_key(key)
        if control is not None:
            with self._lock:
                self._pressed.discard(control)

    def snapshot(self) -> KeyboardCommand:
        listener = self._listener
        if listener is None or self._closed:
            raise RuntimeError("Keyboard input is not running")
        if not listener.is_alive():
            try:
                self.close()
            except Exception as error:
                raise RuntimeError(f"Keyboard listener stopped unexpectedly: {error}") from error
            raise RuntimeError("Keyboard listener stopped unexpectedly; robot control must stop")
        with self._lock:
            enabled = "space" in self._pressed and not self._stop and not self._quit
            translation = _direction(self._pressed, (("w", "s"), ("a", "d"), ("r", "f")))
            rotation = _direction(self._pressed, (("i", "k"), ("j", "l"), ("u", "o")))
            return KeyboardCommand(
                translation if enabled else _ZERO,
                rotation if enabled else _ZERO,
                enabled,
                self._stop,
                self._quit,
            )

    def close(self) -> None:
        with self._lock:
            self._closed = True
            self._pressed.clear()
        listener, self._listener = self._listener, None
        if listener is not None:
            try:
                listener.stop()
            finally:
                # Bounded cleanup also exposes callback failures retained by
                # pynput; never leave shutdown waiting indefinitely for input.
                listener.join(timeout=1.0)

    def __enter__(self) -> KeyboardInput:
        return self.start()

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.close()
