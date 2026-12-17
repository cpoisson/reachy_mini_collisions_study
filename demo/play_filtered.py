"""Play an S0 trajectory under A7 supervision (dry-run by default)."""

import argparse
import asyncio
from contextlib import contextmanager
import json
import math
import os
from pathlib import Path
import shlex
import signal
import sys
import time

import aiohttp
import numpy as np
from scipy.spatial.transform import Rotation

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from demo.trajectory import load
from safety import Daemon, Guard, Monitor, SafetyError, mesh_clearance
from safety.daemon import TARGET_HZ, ProtocolError
from safety.geometry import S0_MARGIN_MM, Segment, clearance_mm, number

DEFAULT_URL = "http://reachy-mini.local:8000"
DEFAULT_ABORT_MM = 5.0
# Pooled p99.9 of cleaned 50 Hz library target speeds (see README).
LIBRARY_SPEED_CAPS = (0.4039311989772677, 17.293838122470472, 5.547246650000003)  # m/s, rad/s, rad/s
HOLD_STOP = "python stop_now.py --mode hold --execute"


@contextmanager
def operator_keys(stop):
    import termios
    import tty

    if not sys.stdin.isatty():
        raise SafetyError("--execute requires an interactive TTY for the q stop key")
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    loop = asyncio.get_running_loop()

    def read_keys():
        keys = os.read(fd, 1024)
        if not keys or b"q" in keys.lower():
            stop.set()
            loop.remove_reader(fd)

    try:
        tty.setcbreak(fd)
        loop.add_reader(fd, read_keys)
        for sig in (signal.SIGINT, signal.SIGTERM):
            loop.add_signal_handler(sig, stop.set)
        yield
    finally:
        loop.remove_reader(fd)
        for sig in (signal.SIGINT, signal.SIGTERM):
            loop.remove_signal_handler(sig)
        termios.tcsetattr(fd, termios.TCSADRAIN, old)


def check_speed(a, b, seconds, speed):
    raw_yaw = b.body_yaw - a.body_yaw
    yaw = math.remainder(raw_yaw, math.tau)
    # Dataset speed statistics wrap yaw, but SDK commands interpolate it as
    # a scalar. A seam crossing would travel the long way on this path.
    if abs(raw_yaw) > math.pi:
        raise ValueError("body-yaw step crosses the wrap seam of scalar SDK interpolation")
    displacement = (np.linalg.norm(b.head[:3, 3] - a.head[:3, 3]),
                    Rotation.from_matrix(a.head[:3, :3].T @ b.head[:3, :3]).magnitude(), abs(yaw))
    for axis, delta, cap in zip(("translation", "rotation", "body-yaw"), displacement, LIBRARY_SPEED_CAPS):
        rate, limit = delta / seconds, cap * speed
        if rate > limit * (1 + 1e-9):
            raise ValueError(f"{axis} speed {rate:.6g} exceeds cap {limit:.6g} at {speed:g}×")


def check_plan(traj, clearance, speed, plan_threshold_mm):
    if clearance_mm(clearance, traj.targets[0]) < plan_threshold_mm:
        raise SafetyError("frame 0 is below the planned-path margin")
    for i, (a, b) in enumerate(zip(traj.targets, traj.targets[1:]), 1):
        try:
            check_speed(a, b, (traj.times[i] - traj.times[i - 1]) / speed, speed)
            Segment(a, b).check(clearance, plan_threshold_mm)
        except ValueError as e:
            raise SafetyError(f"trajectory rejected at frame {i}: {e}") from e


async def stream(guard, traj, speed, log):
    loop = asyncio.get_running_loop()
    start = loop.time()
    planned_last = math.ceil(traj.duration / speed * TARGET_HZ)
    previous_tick, previous_target = -1, traj.targets[0]
    while previous_tick < planned_last:
        next_tick = previous_tick + 1
        await guard.wait(start + next_tick / TARGET_HZ - loop.time())
        now = loop.time()
        tick = min(planned_last, max(next_tick, int((now - start) * TARGET_HZ)))
        t = min(traj.duration, tick * speed / TARGET_HZ)
        target = traj.at(t)
        # If the network missed a tick, check the actual chord instead of replaying stale ticks.
        check_speed(previous_target, target, 1 / TARGET_HZ, speed)
        Segment(previous_target, target).check(guard.monitor.clearance, guard.plan_threshold)
        sent = loop.time()
        result = await guard.target(target)
        ack = loop.time()
        log("tick", tick=tick, trajectory_s=t, skipped=tick - next_tick,
            scheduled=start + tick / TARGET_HZ, sent=sent, ack=ack, response=result,
            requested={"head": target.head.tolist(), "body_yaw": target.body_yaw, "antennas": target.antennas},
            latest_state_received=guard.monitor.latest.received)
        previous_tick, previous_target = tick, target
    await guard.wait(0.3)


async def run(args):
    plan_mm = number(args.plan_threshold_mm, "planned-path threshold")
    abort_mm = number(args.abort_threshold_mm, "measured abort threshold")
    if not 0 <= abort_mm <= plan_mm:
        raise ValueError("thresholds must satisfy 0 <= measured abort <= planned path")
    hold_stop = HOLD_STOP if args.url == DEFAULT_URL else f"{HOLD_STOP} --url {shlex.quote(args.url)}"
    print(f"{'EXECUTE' if args.execute else 'DRY RUN'}: {args.file} at {args.speed:g}×; "
          f"{TARGET_HZ} Hz targets; {plan_mm:g} mm planned, {abort_mm:g} mm measured abort", flush=True)
    traj = load(args.file, plan_threshold_mm=plan_mm)
    print(f"{traj.move} ({traj.kind}): {len(traj.times)} frames at {traj.rate:g} Hz; "
          f"{traj.duration / args.speed:.2f} s after checked entry", flush=True)
    async with Daemon(args.url, execute=args.execute) as daemon:
        try:
            preflight = await daemon.preflight()
        except (aiohttp.ClientError, TimeoutError, ProtocolError) as e:
            reason = f"preflight unavailable: {str(e) or type(e).__name__}"
            if args.execute:
                raise SafetyError(reason) from e
            preflight = {"ready_except_tracking_wobble": False, "problems": [reason]}
        print(json.dumps({"preflight": preflight}), flush=True)
        if args.execute and preflight["problems"]:
            raise SafetyError("preflight refused: " + "; ".join(preflight["problems"]))
        if args.execute and not sys.stdin.isatty():
            raise SafetyError("--execute requires an interactive TTY for the q stop key")
        clearance = mesh_clearance()
        check_plan(traj, clearance, args.speed, plan_mm)
        if not args.execute:
            print("Offline plan accepted; " + ("read-only preflight passed" if not preflight["problems"]
                  else "not ready to execute: " + "; ".join(preflight["problems"])), flush=True)
            return 0 if preflight["ready_except_tracking_wobble"] else 1
        stop = asyncio.Event()
        with open(args.log, "x", encoding="utf-8", buffering=1) as output, operator_keys(stop):
            def log(event, **details):
                output.write(json.dumps({"event": event, "wall_s": time.time(), **details}, allow_nan=False) + "\n")

            log("preflight", move=traj.move, kind=traj.kind, speed=args.speed,
                source_rate_hz=traj.rate, target_rate_hz=TARGET_HZ, plan_threshold_mm=plan_mm,
                abort_threshold_mm=abort_mm, **preflight)
            print(f"q or Ctrl-C: cancel/hold. Independent stop: {hold_stop}", flush=True)
            async with Monitor(daemon, clearance, abort_mm, log) as monitor:
                guard = Guard(daemon, monitor, stop, plan_threshold_mm=plan_mm)
                await guard.ready()
                current = await daemon.preflight()
                if current["problems"]:
                    raise SafetyError("preflight changed: " + "; ".join(current["problems"]))
                Segment(guard.check().measured, traj.targets[0]).check(clearance, plan_mm)
                guard.check()
                try:
                    await guard.disable_offsets()
                    log("offsets_disabled")
                    await guard.checked_goto(traj.targets[0])
                    await stream(guard, traj, args.speed, log)
                    log("completed")
                except Exception as e:
                    try:
                        recovery = await guard.abort()
                    except Exception as stop_error:
                        raise ExceptionGroup(f"playback aborted; automatic stop reported errors; first run {hold_stop}",
                                             [e, stop_error]) from None
                    print(f"ABORT: {type(e).__name__}: {e}; {recovery}. "
                          f"If another stop is needed, first run {hold_stop}.", file=sys.stderr, flush=True)
                    log("abort", error=f"{type(e).__name__}: {e}", recovery=recovery)
                    return 1
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("file", help="<move>.<kind>.json")
    ap.add_argument("--url", default=DEFAULT_URL)
    ap.add_argument("--speed", type=float, choices=(0.25, 0.5, 1.0), default=0.25)
    ap.add_argument("--plan-threshold-mm", type=float, default=S0_MARGIN_MM, help="planned clearance (default: 8 mm)")
    ap.add_argument("--abort-threshold-mm", type=float, default=DEFAULT_ABORT_MM, help="measured abort clearance (default: 5 mm)")
    ap.add_argument("--log", default="s0-play.jsonl", help="new JSONL path (execute only; never overwritten)")
    ap.add_argument("--execute", action="store_true")
    try:
        return asyncio.run(run(ap.parse_args()))
    except (ValueError, SafetyError) as e:
        print(f"REFUSED: {e}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
