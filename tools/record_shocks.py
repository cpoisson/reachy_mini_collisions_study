"""Play moves before/after the filter while recording the robot's IMU and microphone, to detect shell contacts.

Usage (operator present, no app running on the robot):
    python -m tools.record_shocks --url http://<robot-ip>:8000 dying1 lonely1 curious1

For each move it runs the live UI's "both" sequence (original, idle, filtered, idle) and records:
- IMU (accelerometer, gyroscope) from the daemon's state WebSocket, about 100 Hz, Mac wall clock;
- the robot microphone (arecord on the robot, 16 kHz stereo), robot wall clock, offset to the Mac measured by ssh.
Output: data/shocks/<time>_<move>/ with imu.jsonl, mic.wav, meta.json, plus the live UI run logs in logs/ui/.
"""
import argparse
import asyncio
import json
import subprocess
import sys
import threading
import time
from pathlib import Path

import aiohttp

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from demo.live_core import Controller  # noqa: E402

SSH = ["ssh", "-o", "BatchMode=yes", "pollen@reachy-mini.local"]


def clock_offset():
    """Robot wall clock minus Mac wall clock, in seconds (midpoint of an ssh round trip)."""
    best = None
    for _ in range(5):
        t0 = time.time()
        out = subprocess.run(SSH + ["date +%s.%N"], capture_output=True, text=True, timeout=10).stdout
        t1 = time.time()
        off = float(out.strip()) - (t0 + t1) / 2
        if best is None or (t1 - t0) < best[1]:
            best = (off, t1 - t0)
    return best


async def imu_recorder(url, path, stop):
    ws_url = url.replace("http", "ws") + "/api/state/ws/full?frequency=100&with_imu=true"
    with open(path, "w") as f:
      async with aiohttp.ClientSession() as s, s.ws_connect(ws_url) as ws:
        while not stop.is_set():
            try:
                msg = await asyncio.wait_for(ws.receive(), 0.5)
            except TimeoutError:
                continue
            if msg.type != aiohttp.WSMsgType.TEXT:
                break
            d = json.loads(msg.data)
            imu = d.get("imu")
            if imu:
                f.write(json.dumps({"t": time.time(), "acc": imu["accelerometer"], "gyr": imu["gyroscope"]}) + "\n")


def run_move(ctl, url, move, out_dir):
    out_dir.mkdir(parents=True, exist_ok=True)
    off, rtt = clock_offset()
    rec = subprocess.Popen(SSH + ["date +%s.%N; exec arecord -q -D hw:0,0 -f S16_LE -r 16000 -c 2 /tmp/shock_mic.wav"],
                           stdout=subprocess.PIPE, text=True)
    mic_start_robot = float(rec.stdout.readline())
    stop = threading.Event()
    th = threading.Thread(target=lambda: asyncio.run(imu_recorder(url, out_dir / "imu.jsonl", stop)), daemon=True)
    th.start()
    time.sleep(1.0)  # quiet baseline
    t_start = time.time()
    run = ctl.simple_start(move, "both")
    while ctl.busy:
        time.sleep(0.2)
    t_end = time.time()
    time.sleep(1.0)
    stop.set()
    th.join(3)
    subprocess.run(SSH + ["pkill -INT arecord"], timeout=10)
    rec.wait(10)
    subprocess.run(["scp", "-q", "pollen@reachy-mini.local:/tmp/shock_mic.wav", str(out_dir / "mic.wav")], check=True)
    logs = sorted((ROOT / "logs/ui").glob(f"*_{move}_*.jsonl"), key=lambda p: p.stat().st_mtime)[-2:]
    meta = {"move": move, "t_start": t_start, "t_end": t_end, "mic_start_mac": mic_start_robot - off,
            "clock_offset_s": off, "ssh_rtt_s": rtt, "result": ctl.simple_result,
            "ui_logs": [str(p.relative_to(ROOT)) for p in logs]}
    (out_dir / "meta.json").write_text(json.dumps(meta, indent=1))
    return meta


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", required=True)
    ap.add_argument("moves", nargs="+")
    a = ap.parse_args()
    ctl = Controller(a.url, announce=lambda _: None)
    for m in a.moves:
        out = ROOT / "data/shocks" / f"{time.strftime('%Y%m%d-%H%M%S')}_{m}"
        meta = run_move(ctl, a.url, m, out)
        print(m, "|", meta["result"].replace("\n", " / "), "|", out.relative_to(ROOT), flush=True)
        time.sleep(1.0)


if __name__ == "__main__":
    main()
