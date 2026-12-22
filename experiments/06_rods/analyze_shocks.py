"""Look for shell contacts in the IMU and microphone recordings made by robot/record_shocks.py.

For each recording, split into the original and filtered parts (from the live UI run logs) and compute:
- IMU: peak jerk |d acc / dt| and peak of the high-passed accelerometer magnitude (m/s^2);
- microphone: peak of the 2-7 kHz band energy over 20 ms windows, relative to the part's median (dB);
and, for each part, whether the largest transients coincide with moments of low measured clearance.
"""
import json
import sys
import wave
from pathlib import Path

import numpy as np
from scipy.signal import butter, sosfiltfilt

ROOT = Path(__file__).resolve().parents[2]


def part_windows(meta):
    parts = []
    for log in meta["ui_logs"]:
        rows = [json.loads(l) for l in open(ROOT / log)]
        ticks = [r["wall_s"] for r in rows if r.get("event") == "tick"]
        states = [(r["wall_s"], r.get("clearance_mm")) for r in rows if r.get("event") == "state" and r.get("clearance_mm") is not None]
        if not ticks:
            continue
        kind = "filtered" if log.endswith("_on.jsonl") else "original"
        parts.append({"kind": kind, "t0": ticks[0], "t1": ticks[-1], "states": states})
    return parts


def load_imu(path):
    rows = [json.loads(l) for l in open(path)]
    t = np.array([r["t"] for r in rows])
    acc = np.array([r["acc"] for r in rows])
    gyr = np.array([r["gyr"] for r in rows])
    return t, acc, gyr


def load_mic(path, start_mac):
    with wave.open(str(path)) as w:
        sr = w.getframerate()
        x = np.frombuffer(w.readframes(w.getnframes()), dtype=np.int16).reshape(-1, w.getnchannels()).astype(float)
    x = x.mean(axis=1) / 32768
    return start_mac + np.arange(len(x)) / sr, x, sr


def imu_features(t, acc, t0, t1):
    m = (t >= t0) & (t <= t1)
    if m.sum() < 10:
        return {}
    tt, a = t[m], acc[m]
    dt = np.diff(tt)
    dt[dt <= 0] = np.nan
    jerk = np.linalg.norm(np.diff(a, axis=0), axis=1) / dt
    mag = np.linalg.norm(a, axis=1)
    hp = mag - np.convolve(mag, np.ones(9) / 9, mode="same")
    k = int(np.nanargmax(jerk))
    return {"imu_jerk_max": float(np.nanmax(jerk)), "imu_jerk_p99": float(np.nanpercentile(jerk, 99)),
            "imu_hp_peak": float(np.max(np.abs(hp))), "imu_peak_t": float(tt[k + 1])}


def mic_features(tm, x, sr, t0, t1):
    m = (tm >= t0) & (tm <= t1)
    if m.sum() < sr:
        return {}
    sos = butter(4, [2000, 7000], btype="band", fs=sr, output="sos")
    y = sosfiltfilt(sos, x[m])
    win = int(0.02 * sr)
    n = len(y) // win
    e = (y[: n * win].reshape(n, win) ** 2).mean(axis=1) + 1e-12
    db = 10 * np.log10(e / np.median(e))
    k = int(np.argmax(db))
    return {"mic_hf_peak_db": float(db.max()), "mic_hf_p99_db": float(np.percentile(db, 99)),
            "mic_n_events_10db": int((db > 10).sum()), "mic_peak_t": float(tm[m][0] + (k + 0.5) * win / sr)}


def clearance_at(states, t):
    if not states:
        return None
    ts = np.array([s[0] for s in states]); cs = np.array([s[1] for s in states])
    near = np.abs(ts - t) <= 0.15
    return float(cs[near].min()) if near.any() else None


def main(dirs):
    out = []
    for d in dirs:
        d = Path(d)
        meta = json.loads((d / "meta.json").read_text())
        t, acc, gyr = load_imu(d / "imu.jsonl")
        tm, x, sr = load_mic(d / "mic.wav", meta["mic_start_mac"])
        for p in part_windows(meta):
            f = {"move": meta["move"], "part": p["kind"],
                 "min_clearance_mm": min((c for _, c in p["states"]), default=None)}
            f.update(imu_features(t, acc, p["t0"], p["t1"]))
            f.update(mic_features(tm, x, sr, p["t0"], p["t1"]))
            if "imu_peak_t" in f:
                f["clearance_at_imu_peak"] = clearance_at(p["states"], f["imu_peak_t"])
            if "mic_peak_t" in f:
                f["clearance_at_mic_peak"] = clearance_at(p["states"], f["mic_peak_t"])
            out.append(f)
    hdr = ["move", "part", "min_clearance_mm", "imu_jerk_max", "imu_jerk_p99", "imu_hp_peak", "clearance_at_imu_peak",
           "mic_hf_peak_db", "mic_hf_p99_db", "mic_n_events_10db", "clearance_at_mic_peak"]
    print(" | ".join(hdr))
    for f in out:
        print(" | ".join("" if f.get(h) is None else (f"{f[h]:.1f}" if isinstance(f[h], float) else str(f[h])) for h in hdr))
    (ROOT / "experiments/06_rods/results").mkdir(exist_ok=True)
    (ROOT / "experiments/06_rods/results/shocks.json").write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    main(sys.argv[1:] or sorted(str(p) for p in (ROOT / "data/shocks").iterdir() if (p / "meta.json").exists()))
