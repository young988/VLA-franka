"""Exercise public pylibfranka async APIs without LeRobot, keyboard input or IK.

Default: read only. --execute sends a fixed target relative to the measured
starting pose. Each repeat sends that SAME target; offsets never accumulate.
Native calls run in a subprocess because a blocked SDK call can hold the GIL.
"""

import argparse
import json
import math
import multiprocessing as mp
import time
import traceback


def state_dict(state):
    return {
        "q": list(state.q),
        "q_d": list(state.q_d),
        "dq_d": list(state.dq_d),
        "robot_mode": state.robot_mode.name,
        "current_errors": str(state.current_errors) if bool(state.current_errors) else "",
        "last_motion_errors": str(state.last_motion_errors) if bool(state.last_motion_errors) else "",
        "control_command_success_rate": float(state.control_command_success_rate),
        "robot_time_s": state.time.to_sec(),
    }


def run_probe(args, sdk, emit, *, clock=time.monotonic, sleep=time.sleep, cancelled=lambda: False):
    """Dependency injection permits offline checks without constructing a real Robot."""

    emit({"event": "probe_config", **vars(args)})
    if cancelled():
        return

    def call(name, function, *values):
        emit({"event": "calling", "method": name})
        result = function(*values)
        emit({"event": "returned", "method": name})
        return result

    robot = call("Robot", sdk.Robot, args.robot_ip, sdk.RealtimeConfig.kIgnore)
    initial = call("Robot.read_once", robot.read_once)
    emit({"event": "initial_state", "state": state_dict(initial)})
    if not args.execute or cancelled():
        return
    if bool(initial.current_errors) or initial.robot_mode.name != "Idle":
        raise RuntimeError("The probe requires Idle with no current errors; no recovery is performed")

    target = list(initial.q)
    target[args.joint - 1] += args.delta_rad
    emit({"event": "fixed_target", "q": target, "joint": args.joint, "delta_rad": args.delta_rad})
    if cancelled():
        return
    handler = None
    try:
        kind = sdk.AsyncPositionControlHandler
        configuration = kind.Configuration(
            maximum_joint_velocities=list(args.maximum_joint_velocities), goal_tolerance=0.001
        )
        configured = call("AsyncPositionControlHandler.configure", kind.configure, robot, configuration)
        handler = configured.handler
        if configured.error_message is not None or handler is None:
            raise RuntimeError(configured.error_message or "SDK did not return a handler")
        command = kind.JointPositionTarget(joint_positions=target)
        start = clock()
        deadline = start + args.seconds
        sends = 0
        while clock() < deadline and not cancelled():
            tick = clock()
            # Flush measured/desired progress BEFORE a potentially blocking native feedback call.
            state = call("Robot.read_once", robot.read_once)
            emit(
                {"event": "sample", "elapsed_s": clock() - start, "sends": sends, "state": state_dict(state)}
            )
            if bool(state.current_errors) or state.robot_mode.name not in ("Idle", "Move"):
                raise RuntimeError(f"Robot mode={state.robot_mode.name}, errors={state.current_errors}")
            values = () if args.feedback == "native" else (state,)
            feedback = call("handler.get_target_feedback", handler.get_target_feedback, *values)
            emit({"event": "feedback", "status": feedback.status.name, "error": feedback.error_message})
            if feedback.error_message is not None or feedback.status.name == "kAborted":
                raise RuntimeError(feedback.error_message or "Native async control aborted")
            if cancelled() or clock() >= deadline:
                break
            if sends == 0 or args.resend_hz:
                result = call("handler.set_joint_position_target", handler.set_joint_position_target, command)
                emit(
                    {
                        "event": "send_result",
                        "successful": result.was_successful,
                        "error": result.error_message,
                    }
                )
                if not result.was_successful or result.error_message is not None:
                    raise RuntimeError(result.error_message or "SDK rejected target")
                sends += 1
            sleep(max(0.0, 1 / (args.resend_hz or 50) - (clock() - tick)))
    finally:
        try:
            if handler is not None:
                call("handler.stop_control", handler.stop_control)
        finally:
            # stop_control may internally swallow an exception. Request StopMove as well.
            call("Robot.stop", robot.stop)
    final = call("Robot.read_once", robot.read_once)
    emit(
        {
            "event": "completed",
            "state": state_dict(final),
            "measured_change_rad": [q - q0 for q, q0 in zip(final.q, initial.q, strict=True)],
            "desired_change_rad": [q - q0 for q, q0 in zip(final.q_d, initial.q_d, strict=True)],
        }
    )


def _worker(args, connection, cancel):
    try:
        import pylibfranka

        run_probe(args, pylibfranka, connection.send, cancelled=cancel.is_set)
    except BaseException:
        connection.send({"event": "error", "traceback": traceback.format_exc()})
        raise
    finally:
        connection.close()


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot-ip", default="172.16.0.2")
    parser.add_argument("--execute", action="store_true", help="Send the explicit fixed joint offset")
    parser.add_argument("--joint", type=int, choices=range(1, 8), default=4)
    parser.add_argument("--delta-rad", type=float, default=0.002)
    parser.add_argument("--seconds", type=float, default=2.0)
    parser.add_argument("--feedback", choices=("native", "state"), default="native")
    parser.add_argument("--resend-hz", type=float, default=0, help="0 sends once; >0 resends the SAME target")
    parser.add_argument(
        "--maximum-joint-velocities",
        type=float,
        nargs=7,
        default=[2.62, 2.62, 2.62, 2.62, 5.26, 4.18, 5.26],
        help="Explicit native maximum velocities [rad/s], matching the plugin defaults",
    )
    args = parser.parse_args(argv)
    # This diagnostic is deliberately a small, finite experiment. These are
    # probe argument bounds, not changes to the plugin's action/speed limits.
    if not math.isfinite(args.delta_rad) or not 0 < abs(args.delta_rad) <= 0.01:
        parser.error("--delta-rad must have magnitude in (0, 0.01]")
    if not math.isfinite(args.seconds) or not 0 < args.seconds <= 10:
        parser.error("--seconds must be in (0, 10]")
    if not math.isfinite(args.resend_hz) or not 0 <= args.resend_hz <= 100:
        parser.error("--resend-hz must be in [0, 100]")
    if not all(math.isfinite(v) and v > 0 for v in args.maximum_joint_velocities):
        parser.error("maximum joint velocities must be finite and positive")
    return args


def main(argv=None):
    args = parse_args(argv)
    context = mp.get_context("spawn")
    receiver, sender = context.Pipe(duplex=False)
    cancel = context.Event()
    worker = context.Process(target=_worker, args=(args, sender, cancel))
    worker.start()
    sender.close()
    deadline = time.monotonic() + args.seconds + 10
    last_event = None
    interrupted = False
    try:
        while True:
            if receiver.poll(0.05):
                try:
                    last_event = receiver.recv()
                except EOFError:
                    break
                print(json.dumps(last_event), flush=True)
            elif not worker.is_alive():
                break
            if time.monotonic() >= deadline:
                raise TimeoutError("Public SDK probe exceeded its wall-clock deadline")
    except (KeyboardInterrupt, TimeoutError) as exc:
        interrupted = True
        cancel.set()
        worker.join(timeout=1)
        print(
            json.dumps(
                {
                    "event": "interrupted",
                    "reason": type(exc).__name__,
                    "last_event": last_event,
                    "physical_stop_confirmed": False,
                    "message": (
                        "Probe interrupted; physical stop is unconfirmed. Use the robot user-stop button."
                    ),
                }
            ),
            flush=True,
        )
    finally:
        # EOF may arrive just before normal interpreter/SDK cleanup completes.
        worker.join(timeout=1)
        if worker.is_alive():
            worker.terminate()
            worker.join(timeout=1)
        if worker.is_alive():
            worker.kill()
        worker.join()
        exitcode = worker.exitcode
        worker.close()
        receiver.close()
    return 2 if interrupted else (0 if exitcode == 0 else 1)


if __name__ == "__main__":
    raise SystemExit(main())
