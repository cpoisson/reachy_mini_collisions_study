"""Play the study's moves on the robot through SafeShell, on its own shell shape (rim60) or on Pollen's fine meshes.

Runs on the robot, so that Wi-Fi delays don't reach the motion; standard library page on 127.0.0.1:7861:
    ssh -L 7861:127.0.0.1:7861 pollen@<robot> /venvs/apps_venv/bin/python shape_player.py

Targets go out as in an app: SafeShell's guard, live, at 60 Hz. "original" goes out unfiltered.
Needs the SafeShell commit named in README.md, which has both shapes, and rim60 built for the user.
"""

import json
import sys
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
import reachy_mini_safeshell as safeshell
from reachy_mini import ReachyMini
from reachy_mini.utils.interpolation import linear_pose_interpolation

DAEMON_PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 8000
MOVES = ("helpful1 lonely1 side_peekaboo dance2 dance3 headbanger_combo dying1 fear1 irritated2 scared1 "
         "side_to_side_sway waiting mini-deep-sleep curious1 yes1 cheerful1 welcoming2 amazed1 downcast1 no1 laughing2 "
         "understanding2 thoughtful2 simple_nod yeah_nod").split()
LABELS = {"original": "Original", "rim60": "SafeShell shape", "pollen-fine": "Pollen fine meshes"}
HZ, NEUTRAL, REST = 60, np.eye(4), (-0.1745, 0.1745)
stop, lock, state = threading.Event(), threading.Lock(), {"text": "Ready."}
filters = {k: safeshell.SafePoseFilter(k, rate_hz=HZ) for k in ("rim60", "pollen-fine")}


def app_running():
    with urllib.request.urlopen(f"http://127.0.0.1:{DAEMON_PORT}/api/apps/current-app-status", timeout=3) as r:
        app = json.load(r)
    return bool(app) and app.get("state") in ("starting", "running", "stopping")


def stream(send, evaluate, duration, late):
    """evaluate(t) -> head, antennas, body yaw, at HZ until ``duration``. False when stopped."""
    t0, k = time.perf_counter(), 0
    while k / HZ <= duration:
        if stop.is_set():
            return False
        send(*evaluate(k / HZ))
        k += 1
        wait = t0 + k / HZ - time.perf_counter()
        late[0] += wait < 0
        late[1] += 1
        time.sleep(max(0.0, wait))
    return True


def glide(start, end):
    """Min-jerk from start to end (head, antennas, body yaw), at most about 30 mm/s and 45 deg/s on average."""
    turn = np.arccos(np.clip((np.trace(start[0][:3, :3].T @ end[0][:3, :3]) - 1) / 2, -1, 1))
    T = max(1.0, np.linalg.norm(end[0][:3, 3] - start[0][:3, 3]) / 0.03, turn / 0.78, abs(end[2] - start[2]) / 0.78)

    def at(t):
        x = min(1.0, t / T)
        s = x ** 3 * (10 - 15 * x + 6 * x * x)
        mix = [a + s * (b - a) for a, b in zip(start[1], end[1])]
        return linear_pose_interpolation(start[0], end[0], s), mix, start[2] + s * (end[2] - start[2])
    return at, T


def play(move, versions):
    try:
        if app_running():
            state["text"] = "Refused: an app is running on the robot. Stop it in the dashboard first."
            return
        done = []
        with ReachyMini(host="127.0.0.1", port=DAEMON_PORT, connection_mode="network", media_backend="no_media") as mini:
            traj = safeshell.load(move) if move else None
            mini.stop_head_tracking()
            mini.disable_wobbling()
            for version in versions:
                guard = safeshell.guard(mini, HZ)
                guard._f = filters.get(version)  # None: unfiltered
                if guard._f is not None:
                    guard._f.reset()
                last, late = [None], [0, 0]

                def send(head, antennas, yaw):
                    guard.set_target(head, list(antennas), float(yaw), tag=move)
                    last[0] = (np.array(head), list(antennas), float(yaw))

                def here():
                    joints, antennas = mini.get_current_joint_positions()
                    return np.array(mini.get_current_head_pose()), list(antennas), float(joints[0])

                state["text"] = f"{move or 'neutral'}: {LABELS.get(version, version)}"
                ok = True
                if move:
                    ok = stream(send, *glide(here(), traj.evaluate(0.0)), [0, 0])
                    ok = ok and stream(send, traj.evaluate, traj.duration, late)
                ok = ok and stream(send, *glide(last[0] or here(), (NEUTRAL, REST, 0.0)), [0, 0])
                if not ok:
                    state["text"] = "Stopped: the head holds. Press Neutral or play a move."
                    return
                done.append(f"{LABELS.get(version, version)} ({late[0]} late of {late[1]})")
                stop.wait(1.0)
        state["text"] = f"Done: {move or 'neutral'}. " + (", then ".join(done) if move else "")
    except Exception as e:  # noqa: BLE001 - shown on the page
        state["text"] = f"Error: {e}"
    finally:
        lock.release()


PAGE = """<!doctype html><meta charset=utf-8><meta name=viewport content="width=device-width"><title>Shell shapes</title>
<style>body{font:18px system-ui;max-width:900px;margin:30px auto;padding:0 16px;background:#111;color:#eee}
button,select{font:inherit;padding:22px;margin:6px 0;border:0;border-radius:8px;background:#ea580c;color:#fff;width:100%}
select,.g{background:#444}.r{display:flex;gap:10px}#stop{background:#b91c1c;font-size:2em;font-weight:800}</style>
<h3>SafeShell shape or Pollen fine meshes</h3><select id=m>OPTIONS</select>
<div class=r><button class=g onclick="p('original')">Original</button><button onclick="p('rim60')">SafeShell shape</button>
<button onclick="p('pollen-fine')">Pollen fine meshes</button><button onclick="p('rim60,pollen-fine')">One after the other</button></div>
<button id=stop onclick="f('/stop')">STOP</button><button class=g onclick="f('/neutral')">Neutral</button><p id=s></p>
<script>const f=u=>fetch(u,{method:'POST'}),p=v=>f('/play?'+document.getElementById('m').value+'&'+v);
addEventListener('keydown',e=>{if(e.key=='Escape')f('/stop')});
setInterval(async()=>{try{s.textContent=await(await fetch('/state')).text()}catch{s.textContent='Page disconnected from the robot.'}},400)
</script>""".replace("OPTIONS", "".join(f"<option>{m}" for m in MOVES))


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *_):
        pass

    def reply(self, text, kind="text/plain"):
        self.send_response(200)
        self.send_header("Content-Type", kind + "; charset=utf-8")
        self.end_headers()
        self.wfile.write(text.encode())

    def do_GET(self):
        self.reply(state["text"]) if self.path == "/state" else self.reply(PAGE, "text/html")

    def do_POST(self):
        path, _, query = self.path.partition("?")
        if path == "/stop":
            stop.set()
        elif path in ("/play", "/neutral"):
            move, _, versions = query.partition("&")
            versions = versions.split(",") if path == "/play" else ["pollen-fine"]
            if (path == "/neutral" or (move in MOVES and set(versions) <= set(LABELS))) and lock.acquire(blocking=False):
                stop.clear()
                threading.Thread(target=play, args=(move or None, versions), daemon=True).start()
        self.reply("ok")


if __name__ == "__main__":
    print("http://127.0.0.1:7861", flush=True)
    ThreadingHTTPServer(("127.0.0.1", 7861), Handler).serve_forever()
