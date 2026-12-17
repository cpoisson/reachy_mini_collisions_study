"""Play an S0 trajectory under A7 supervision (dry-run by default)."""

import argparse
import asyncio
from contextlib import contextmanager
import json
import math
import os
from pathlib import Path
import signal
import sys
import time

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from demo.trajectory import load
from safety import Daemon, Guard, Monitor, SafetyError, mesh_clearance
from safety.daemon import TARGET_HZ
from safety.geometry import S0_MARGIN_MM, Segment, clearance_mm

DEFAULT_URL = "http://reachy-mini.local:8000"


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


def check_plan(traj, clearance):
    if clearance_mm(clearance, traj.targets[0]) < S0_MARGIN_MM:
        raise SafetyError("frame 0 is below the S0 margin")
    for i, (a, b) in enumerate(zip(traj.targets, traj.targets[1:]), 1):
        try:
            Segment(a, b).check(clearance, S0_MARGIN_MM)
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
        Segment(previous_target, target).check(guard.monitor.clearance, guard.monitor.threshold)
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
    traj = load(args.file)
    print(f"{'EXECUTE' if args.execute else 'DRY RUN'}: {traj.move} ({traj.kind}), {len(traj.times)} frames "
          f"at {traj.rate:g} Hz; {traj.duration / args.speed:.2f} s at {args.speed:g}× after checked entry; "
          f"{TARGET_HZ} Hz targets; {S0_MARGIN_MM:g} mm margin")
    async with Daemon(args.url, execute=args.execute) as daemon:
        preflight = await daemon.preflight()
        print(json.dumps({"preflight": preflight}))
        if not args.execute:
            return 0 if preflight["ready_except_tracking_wobble"] else 1
        if preflight["problems"]:
            raise SafetyError("preflight refused: " + "; ".join(preflight["problems"]))
        if not sys.stdin.isatty():
            raise SafetyError("--execute requires an interactive TTY for the q stop key")
        clearance = mesh_clearance()
        check_plan(traj, clearance)
        stop = asyncio.Event()
        with open(args.log, "x", encoding="utf-8", buffering=1) as output, operator_keys(stop):
            def log(event, **details):
                output.write(json.dumps({"event": event, "wall_s": time.time(), **details}, allow_nan=False) + "\n")

            log("preflight", move=traj.move, kind=traj.kind, speed=args.speed,
                source_rate_hz=traj.rate, target_rate_hz=TARGET_HZ, threshold_mm=S0_MARGIN_MM, **preflight)
            print("q or Ctrl-C: cancel/hold. Keep the independent stop ready in a second terminal.", flush=True)
            async with Monitor(daemon, clearance, S0_MARGIN_MM, log) as monitor:
                guard = Guard(daemon, monitor, stop)
                await guard.ready()
                current = await daemon.preflight()
                if current["problems"]:
                    raise SafetyError("preflight changed: " + "; ".join(current["problems"]))
                Segment(guard.check().measured, traj.targets[0]).check(clearance, S0_MARGIN_MM)
                guard.check()
                try:
                    await daemon.disable_offsets()
                    log("offsets_disabled")
                    await guard.checked_goto(traj.targets[0])
                    await stream(guard, traj, args.speed, log)
                    log("completed")
                except Exception as e:
                    try:
                        recovery = await guard.abort()
                    except Exception as stop_error:
                        raise ExceptionGroup("playback aborted; automatic stop incomplete; use independent stop now",
                                             [e, stop_error]) from None
                    print(f"ABORT: {type(e).__name__}: {e}; {recovery}", file=sys.stderr, flush=True)
                    log("abort", error=f"{type(e).__name__}: {e}", recovery=recovery)
                    return 1
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("file", help="<move>.<kind>.json")
    ap.add_argument("--url", default=DEFAULT_URL)
    ap.add_argument("--speed", type=float, choices=(0.25, 0.5, 1.0), default=0.25)
    ap.add_argument("--log", default="s0-play.jsonl", help="new JSONL path (execute only; never overwritten)")
    ap.add_argument("--execute", action="store_true")
    return asyncio.run(run(ap.parse_args()))


if __name__ == "__main__":
    raise SystemExit(main())
