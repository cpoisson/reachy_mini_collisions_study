"""Independent network stop: cancel and hold the measured pose by default."""

import argparse
import asyncio
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from robot.safety import Daemon  # noqa: E402
from robot.safety.monitor import cancel_and_hold  # noqa: E402

DROP_WARNING = "the head drops onto the shell: put a hand under it first"


async def stop_now(url, mode="hold", execute=False):
    warning = f" Disabled: {DROP_WARNING}." if mode == "disabled" else ""
    if not execute:
        print(f"DRY RUN: would cancel moves and request {mode} at {url}. Add --execute.{warning}")
        return
    print(f"Stopping {url}; requesting {mode}.{warning}", file=sys.stderr, flush=True)
    async with Daemon(url, execute=True) as daemon:
        if mode == "hold":
            await cancel_and_hold(daemon)
            print("Measured hold stored; motor mode unchanged")
            return
        errors = []
        try:
            await daemon.cancel()
        except Exception as e:
            errors.append(e)
        # A failed cancellation must not prevent the independent motor stop attempt.
        try:
            await daemon.set_safe_mode(mode)
        except Exception as e:
            errors.append(e)
        if errors:
            raise ExceptionGroup("independent stop did not fully succeed", errors)
        print(f"REST moves cancelled; SDK stop sent; motor mode verified: {mode}")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--url", default="http://reachy-mini.local:8000")
    ap.add_argument("--mode", choices=("hold", "disabled", "gravity_compensation"), default="hold",
                    help=f"default: hold the measured pose; disabled: {DROP_WARNING}; "
                         "gravity_compensation requires a supported backend")
    ap.add_argument("--execute", action="store_true")
    asyncio.run(stop_now(**vars(ap.parse_args())))


if __name__ == "__main__":
    main()
