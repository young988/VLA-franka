"""Bounded, process-isolated Franka Hand control.

The official gripper bindings hold the Python GIL during blocking SDK calls. A
spawned process therefore owns the connection. Streaming actions overwrite one
shared target slot; they never build an unbounded queue of finger movements.

State is measured with ``read_once``. While a blocking operation runs the last
sample remains available, with ``stale=True`` and its original monotonic
timestamp. It is deliberately never replaced with a commanded position.
"""

import logging
import math
import multiprocessing as mp
import threading
import time
from contextlib import suppress
from multiprocessing.connection import Connection
from typing import Any

logger = logging.getLogger(__name__)

_MOVE, _HOME, _GRASP, _STREAM_GRASP = 1, 2, 3, 4
_POLL_INTERVAL = 0.02


def _publish_state(
    gripper: Any,
    state: Any,
    *,
    completed: float | None = None,
    failed_sequence: float | None = None,
) -> None:
    measured = gripper.read_once()
    with state.get_lock():
        state[0] = float(measured.width)
        state[1] = float(measured.max_width)
        state[2] = float(measured.is_grasped)
        state[3] = time.monotonic()
        state[4] = 0.0  # No SDK operation is currently blocking the reader.
        if completed is not None:
            state[5] = completed
        state[6] = 1.0  # Connected and initial measured state is available.
        if failed_sequence is not None:
            state[7] = failed_sequence


def _gripper_main(
    robot_ip: str,
    speed: float,
    tolerance: float,
    ignore_stream_failures: bool,
    command: Any,
    state: Any,
    ready: Any,
    wake: Any,
    stop: Any,
    force_stop: Any,
    errors: Connection,
) -> None:
    """Child entry point; import the SDK only in the process owning the device."""
    gripper = None
    try:
        import pylibfranka

        gripper = pylibfranka.Gripper(robot_ip)
        _publish_state(gripper, state)
        ready.set()
        last_sequence = 0.0
        parent = mp.parent_process()
        # daemon=True only assists orderly Python shutdown. A killed parent
        # cannot set our stop Event, so explicitly monitor its process sentinel.
        while not stop.is_set() and (parent is None or parent.is_alive()):
            # Clear before reading the slot so a concurrently arriving command
            # cannot be hidden by clearing the notification after reading it.
            wake.clear()
            with command.get_lock():
                sequence, operation, width, force, epsilon_inner, epsilon_outer = command[:]
            if sequence > last_sequence:
                with state.get_lock():
                    measured_width = state[0]
                    is_grasped = bool(state[2])
                    state[4] = 1.0
                is_streaming = operation in (_MOVE, _STREAM_GRASP)
                if operation == _STREAM_GRASP:
                    # Choose against the measurement after the previous blocking
                    # operation, not the parent's potentially stale sample.
                    if is_grasped and width < measured_width - tolerance:
                        # Already holding an object; ignore smaller closing targets
                        # so we never re-issue grasp() on an already-grasped hand.
                        operation = 0
                    else:
                        operation = _GRASP if width < measured_width - tolerance else _MOVE
                failed = False
                try:
                    if operation == 0:
                        result = True
                        name = "grasp"
                    elif operation == _MOVE:
                        result = (
                            True if abs(width - measured_width) <= tolerance else gripper.move(width, speed)
                        )
                        name = "move"
                    elif operation == _HOME:
                        result = gripper.homing()
                        name = "homing"
                    elif operation == _GRASP:
                        result = gripper.grasp(width, speed, force, epsilon_inner, epsilon_outer)
                        name = "grasp"
                    else:
                        raise RuntimeError(f"Unknown gripper operation {operation}")
                    if not result:
                        raise RuntimeError(f"pylibfranka.Gripper.{name} returned False")
                except Exception as exc:
                    if not (is_streaming and ignore_stream_failures):
                        raise
                    failed = True
                    logger.warning(
                        "Ignoring non-fatal streaming gripper failure (target=%.4fm): %s",
                        width,
                        exc,
                    )
                    with suppress(Exception):
                        gripper.stop()
                _publish_state(
                    gripper,
                    state,
                    completed=sequence,
                    failed_sequence=sequence if failed else None,
                )
                last_sequence = sequence
            else:
                _publish_state(gripper, state)
            wake.wait(_POLL_INTERVAL)
    except BaseException as exc:
        with suppress(BrokenPipeError, EOFError, OSError):
            errors.send(f"{type(exc).__name__}: {exc}")
    finally:
        with state.get_lock():
            state[6] = 0.0
        ready.set()  # Also unblock connect if construction/read_once failed.
        if gripper is not None and (command[0] > 0 or force_stop.is_set()):
            with suppress(Exception):
                gripper.stop()
        errors.close()


def _stop_gripper(robot_ip: str) -> None:
    """Best-effort interrupt on a separate connection if the worker is blocked."""
    with suppress(Exception):
        import pylibfranka

        pylibfranka.Gripper(robot_ip).stop()


def _reap_process(process: Any, timeout: float) -> None:
    process.join(timeout)
    if process.is_alive():
        process.terminate()
        process.join(min(timeout, 0.5))
    if process.is_alive():
        process.kill()
        process.join(min(timeout, 0.5))
    if not process.is_alive():
        process.close()


class GripperWorker:
    """An optional Franka Hand connection with nonblocking width commands.

    ``homing`` and ``grasp`` are explicit blocking operations and are never
    performed by ``connect``. All widths and speeds use metres and metres/second;
    grasp force is in newtons. A failed SDK command latches a worker error until
    disconnect/reconnect so that failure cannot silently cause repeated retries.
    With ``command_mode="grasp"``, streaming closing targets use force-controlled
    grasp and opening targets use move. Accepted targets remain distinct from the
    measured object-contact width so repeated commands do not repeatedly grasp.
    """

    def __init__(
        self,
        robot_ip: str,
        speed: float = 0.05,
        max_width: float = 0.08,
        command_tolerance: float = 0.001,
        timeout: float = 5.0,
        *,
        connect_timeout: float | None = None,
        command_mode: str = "move",
        grasp_force: float = 40.0,
        epsilon_inner: float = 0.005,
        epsilon_outer: float = 0.08,
        ignore_stream_failures: bool = False,
        failure_retry_cooldown: float = 1.0,
    ) -> None:
        if not isinstance(robot_ip, str) or not robot_ip.strip():
            raise ValueError("robot_ip must be a nonempty string")
        resolved_connect_timeout = timeout if connect_timeout is None else connect_timeout
        for name, value in (
            ("speed", speed),
            ("max_width", max_width),
            ("command_tolerance", command_tolerance),
            ("timeout", timeout),
            ("connect_timeout", resolved_connect_timeout),
            ("grasp_force", grasp_force),
            ("epsilon_inner", epsilon_inner),
            ("epsilon_outer", epsilon_outer),
        ):
            if isinstance(value, bool) or not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")
        if speed > 0.1 or max_width > 0.08:
            raise ValueError("Franka Hand supports speed <= 0.1 m/s and width <= 0.08 m")
        if command_mode not in ("move", "grasp"):
            raise ValueError("command_mode must be 'move' or 'grasp'")
        if grasp_force > 70:
            raise ValueError("Franka Hand continuous grasp force must be in (0, 70] N")
        self.robot_ip = robot_ip
        self.speed = float(speed)
        self.max_width = float(max_width)
        self.command_tolerance = float(command_tolerance)
        self.timeout = float(timeout)
        self.connect_timeout = float(resolved_connect_timeout)
        self.command_mode = command_mode
        self.grasp_force = float(grasp_force)
        self.epsilon_inner = float(epsilon_inner)
        self.epsilon_outer = float(epsilon_outer)
        if isinstance(failure_retry_cooldown, bool) or not math.isfinite(failure_retry_cooldown) or failure_retry_cooldown < 0:
            raise ValueError("failure_retry_cooldown must be finite and nonnegative")
        self.ignore_stream_failures = bool(ignore_stream_failures)
        self.failure_retry_cooldown = float(failure_retry_cooldown)
        self._context = mp.get_context("spawn")
        self._lock = threading.RLock()
        self._process: Any = None
        self._errors: Connection | None = None
        self._error: str | None = None
        self._sequence = 0
        self._last_target: float | None = None
        self._last_failed_sequence = 0.0
        self._failed_target: float | None = None
        self._failed_at = 0.0

    @property
    def is_connected(self) -> bool:
        return self._process is not None and self._process.is_alive() and bool(self._state[6])

    def connect(self) -> None:
        """Connect and read measured state; do not home, move, or grasp."""
        with self._lock:
            if self._process is not None:
                raise RuntimeError("Gripper worker is already connected; disconnect before reconnecting")
            self._error = None
            self._sequence = 0
            self._last_target = None
            self._last_failed_sequence = 0.0
            self._failed_target = None
            self._failed_at = 0.0
            self._command = self._context.Array("d", [0.0] * 6)
            # width, max_width, grasped, sample_time, moving, completed, connected, failed_sequence
            self._state = self._context.Array("d", [0.0] * 8)
            self._ready = self._context.Event()
            self._wake = self._context.Event()
            self._stop = self._context.Event()
            self._force_stop = self._context.Event()
            self._errors, child_errors = self._context.Pipe(duplex=False)
            self._process = self._context.Process(
                target=_gripper_main,
                args=(
                    self.robot_ip,
                    self.speed,
                    self.command_tolerance,
                    self.ignore_stream_failures,
                    self._command,
                    self._state,
                    self._ready,
                    self._wake,
                    self._stop,
                    self._force_stop,
                    child_errors,
                ),
                name="franka-gripper",
                daemon=True,
            )
            try:
                self._process.start()
                child_errors.close()
                if not self._ready.wait(self.connect_timeout):
                    raise TimeoutError(
                        f"Gripper connection did not complete within {self.connect_timeout:g}s"
                    )
                self._check_health()
                # An unhomed hand can report max_width=0; connect must still
                # succeed so the caller can read it and explicitly request homing.
                self._last_target = min(max(0.0, float(self._state[0])), self.max_width)
            except BaseException:
                child_errors.close()
                self.disconnect()
                raise

    def _check_health(self) -> None:
        if self._process is None:
            raise RuntimeError("Gripper worker is not connected")
        if self._errors is not None and self._errors.poll():
            try:
                self._error = self._errors.recv()
            except EOFError:
                pass
        if self._error is not None:
            raise RuntimeError(f"Gripper worker failed: {self._error}")
        if not self.is_connected:
            raise RuntimeError("Gripper worker disconnected unexpectedly")

    def get_state(self) -> dict[str, float | bool]:
        """Return measured state and freshness, without blocking on finger motion."""
        with self._lock:
            self._check_health()
            with self._state.get_lock():
                width, max_width, grasped, timestamp, moving, _, _, _ = self._state[:]
            age = max(0.0, time.monotonic() - timestamp)
            return {
                "width": width,
                "max_width": max_width,
                "is_grasped": bool(grasped),
                "timestamp": timestamp,
                "moving": bool(moving),
                "stale": bool(moving) or age > self.timeout,
            }

    def _clip_width(self, width: float) -> float:
        if isinstance(width, bool) or not math.isfinite(width):
            raise ValueError("Gripper target width must be finite")
        measured_max_width = float(self._state[1])
        if not math.isfinite(measured_max_width) or measured_max_width <= 0:
            raise RuntimeError("Gripper maximum width is unknown; perform explicit homing first")
        return min(max(0.0, float(width)), self.max_width, measured_max_width)

    def _submit(
        self,
        operation: int,
        width: float = 0.0,
        force: float = 0.0,
        epsilon_inner: float = 0.0,
        epsilon_outer: float = 0.0,
    ) -> int:
        self._sequence += 1
        with self._command.get_lock():
            self._command[:] = [self._sequence, operation, width, force, epsilon_inner, epsilon_outer]
        self._wake.set()
        return self._sequence

    def send_target(self, width: float, *, force: bool = False) -> float:
        """Replace the pending width target and return the accepted/clipped value.

        This does not wait for motion to finish. Repeated values within tolerance
        are deduplicated, including while the previous movement is still running,
        unless ``force=True`` (used on episode reset to guarantee an open/close
        target is queued behind an in-flight blocking grasp/move).
        Grasp mode selects grasp for closing and move for opening when executed.
        """
        with self._lock:
            self._check_health()
            accepted = self._clip_width(width)
            with self._state.get_lock():
                measured_width = float(self._state[0])
                failed_seq = float(self._state[7])
                moving = bool(self._state[4])
            if failed_seq > self._last_failed_sequence:
                self._last_failed_sequence = failed_seq
                self._failed_at = time.monotonic()
                self._failed_target = self._last_target
                if not moving:
                    self._last_target = None
            if not force:
                if (
                    self._failed_target is not None
                    and abs(accepted - self._failed_target) <= self.command_tolerance
                    and (time.monotonic() - self._failed_at) < self.failure_retry_cooldown
                ):
                    return accepted
                if self._last_target is not None and abs(accepted - self._last_target) <= self.command_tolerance:
                    return self._last_target
            elif not moving and abs(accepted - measured_width) <= self.command_tolerance:
                self._last_target = accepted
                return accepted
            self._failed_target = None
            self._last_target = accepted
            if self.command_mode == "grasp":
                self._submit(
                    _STREAM_GRASP, accepted, self.grasp_force, self.epsilon_inner, self.epsilon_outer
                )
            else:
                self._submit(_MOVE, accepted)
            return accepted

    def _wait_complete(self, sequence: int) -> bool:
        deadline = time.monotonic() + self.timeout
        while time.monotonic() < deadline:
            self._check_health()
            if self._state[5] >= sequence:
                self._last_target = float(self._state[0])
                return True
            time.sleep(_POLL_INTERVAL)
        self.disconnect()
        raise TimeoutError(f"Gripper operation did not complete within {self.timeout:g}s; disconnected")

    def homing(self) -> bool:
        """Explicitly calibrate the gripper; this moves its fingers."""
        with self._lock:
            self._check_health()
            return self._wait_complete(self._submit(_HOME))

    def grasp(
        self, width: float, force: float, epsilon_inner: float = 0.005, epsilon_outer: float = 0.005
    ) -> bool:
        """Perform one explicit force-limited grasp; failures raise RuntimeError."""
        with self._lock:
            self._check_health()
            for name, value in (
                ("force", force),
                ("epsilon_inner", epsilon_inner),
                ("epsilon_outer", epsilon_outer),
            ):
                if isinstance(value, bool) or not math.isfinite(value) or value < 0:
                    raise ValueError(f"{name} must be finite and nonnegative")
            # The current Franka Hand manual specifies continuous grasping up
            # to 70 N; the historical 140 N mechanical peak is not a hold limit.
            if not 0 < force <= 70:
                raise ValueError("Franka Hand continuous grasp force must be in (0, 70] N")
            return self._wait_complete(
                self._submit(_GRASP, self._clip_width(width), force, epsilon_inner, epsilon_outer)
            )

    def stop(self) -> None:
        """Cancel queued work, stop motion best-effort, and reopen for readout.

        Replacing the worker also discards its pending command slot. Reconnection
        only reads the device; it cannot resume an interrupted move or grasp.
        """
        with self._lock:
            if self._process is None:
                return
            self._force_stop.set()
            self.disconnect()
            self.connect()

    def disconnect(self) -> None:
        """Stop best-effort and reap all owned processes; safe to call repeatedly."""
        with self._lock:
            process = self._process
            if process is None:
                return
            self._stop.set()
            self._wake.set()
            try:
                if process.pid is not None:
                    process.join(min(self.timeout, 0.2))
                    if process.is_alive() and (self._command[0] > 0 or self._force_stop.is_set()):
                        # Python threads cannot interrupt a GIL-holding SDK move.
                        stopper = self._context.Process(
                            target=_stop_gripper,
                            args=(self.robot_ip,),
                            name="franka-gripper-stop",
                            daemon=True,
                        )
                        with suppress(Exception):
                            stopper.start()
                            _reap_process(stopper, self.timeout)
                    _reap_process(process, min(self.timeout, 0.5))
            finally:
                if self._errors is not None:
                    self._errors.close()
                self._errors = None
                self._process = None
                self._last_target = None
                self._last_failed_sequence = 0.0
                self._failed_target = None
                self._failed_at = 0.0
