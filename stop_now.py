"""Independent network stop: cancel moves, then request the selected stop mode."""

import argparse
import asyncio
import sys

from safety import Daemon


async def stop_now(url, mode, execute):
    if not execute:
        print(f"DRY RUN: would cancel moves and request motors {mode} at {url}. Add --execute.")
        return
    print(f"Stopping {url}; requesting {mode}. Support the head; torque can be lost.", file=sys.stderr, flush=True)
    async with Daemon(url, execute=True) as daemon:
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
    ap.add_argument("--mode", choices=("disabled", "gravity_compensation"), required=True,
                    help="disabled cuts torque; gravity_compensation requires a supported backend")
    ap.add_argument("--execute", action="store_true")
    asyncio.run(stop_now(**vars(ap.parse_args())))


if __name__ == "__main__":
    main()
