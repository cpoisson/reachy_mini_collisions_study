"""Play library moves on the robot through SafeShell's slow-contact rule, and note what the operator sees.

Runs on the robot, so that Wi-Fi delays don't reach the motion. Standard library page on 127.0.0.1:7861:
    ssh -L 7861:127.0.0.1:7861 pollen@<robot> 'PYTHONPATH=<package> /venvs/apps_venv/bin/python session_player.py'

live: every target goes through SafeShell's guard at 50 Hz. protect: the copy filtered ahead of time. original: the
move itself is unfiltered. Getting to the first pose and back to neutral always goes through guard. "a > b" plays b
after a short glide, live only. Each run writes what was asked, sent and measured, and the notes, in logs/.
"""

import json
import sys
import threading
import time
import urllib.parse
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np
import reachy_mini_safeshell as safeshell
from reachy_mini import ReachyMini
from reachy_mini.utils.interpolation import linear_pose_interpolation
from reachy_mini_safeshell._core.check import library_names

DAEMON = int(sys.argv[1]) if len(sys.argv) > 1 else 8000
LOGS = Path(__file__).resolve().parent / "logs"
FIRST = ["waiting", "mini-deep-sleep", "toc-toc-toc", "wake-mini-up", "headbanger_combo > waiting", "dying1 > waiting",
         "dying1", "grid_snap", "lonely1", "relief2", "side_peekaboo", "headbanger_combo", "fear1", "side_to_side_sway"]
LIB = [n.split(":", 1)[1] for n in library_names()]
MOVES = FIRST + sorted(n for n in LIB if n not in FIRST)
MODES = {"live": "SafeShell live", "protect": "SafeShell protect", "original": "Original"}
NOTES = ["no contact", "gentle contact", "contact", "heavy contact", "rod contact", "tremor", "less expressive", "perfect"]
HZ, NEUTRAL, REST = 50, np.eye(4), (-0.1745, 0.1745)
stop, lock, state = threading.Event(), threading.Lock(), {"text": "Ready.", "run": None}


def daemon(path, post=False):
    r = urllib.request.Request(f"http://127.0.0.1:{DAEMON}/api/{path}", method="POST" if post else "GET")
    with urllib.request.urlopen(r, timeout=5) as f:
        return json.load(f)


def refuse():
    """Why nothing may be played now, or None."""
    if daemon("daemon/status").get("state") != "running":
        return "The robot is off. Press Wake up first."
    try:
        app = daemon("apps/current-app-status")
    except urllib.error.HTTPError:
        app = None
    if app and app.get("state") in ("starting", "running", "stopping"):
        return "An app is running on the robot. Stop it first."
    return None


def glide(a, b):
    """Min-jerk from a to b (head, antennas, body yaw), at most about 30 mm/s and 45 deg/s on average."""
    turn = np.arccos(np.clip((np.trace(a[0][:3, :3].T @ b[0][:3, :3]) - 1) / 2, -1, 1))
    T = max(1.0, np.linalg.norm(b[0][:3, 3] - a[0][:3, 3]) / 0.03, turn / 0.78, abs(b[2] - a[2]) / 0.78)

    def at(t):
        x = min(1.0, t / T)
        s = x ** 3 * (10 - 15 * x + 6 * x * x)
        return linear_pose_interpolation(a[0], b[0], s), [p + s * (q - p) for p, q in zip(a[1], b[1])], a[2] + s * (b[2] - a[2])
    return at, T


class Run:
    def __init__(self, mini):
        self.mini, self.guard, self.last, self.rows, self.late, self.t0 = mini, safeshell.guard(mini, HZ), None, [], 0, time.perf_counter()
        if not self.guard.active:
            raise RuntimeError("SafeShell did not load: nothing is played")

    def here(self):
        joints, antennas = self.mini.get_current_joint_positions()
        return np.array(self.mini.get_current_head_pose()), list(antennas), float(joints[0])

    def send(self, phase, head, antennas, yaw, raw=False):
        if raw:
            self.mini.set_target(head=head, antennas=list(antennas), body_yaw=float(yaw))
            sent, info = (head, yaw), {}
        else:
            sent = self.guard.set_target(head, list(antennas), float(yaw))
            info = self.guard._f.last or {}
        m = self.here()
        r = lambda p: np.round(np.asarray(p, float)[:3], 5).ravel().tolist()  # noqa: E731
        self.rows.append(dict(t=round(time.perf_counter() - self.t0, 4), phase=phase, asked=r(head), asked_yaw=float(yaw),
                              sent=None if sent is None else r(sent[0]), measured=r(m[0]), measured_yaw=m[2],
                              flags=list(info.get("flags", [])), gap=info.get("target_head_mm")))
        self.last = (np.array(head), list(antennas), float(yaw))
        return sent

    def stream(self, phase, at, duration, raw=False, until=None):
        """at(t) at HZ until ``duration``, or until ``until(sent)``. False when stopped."""
        t0, k = time.perf_counter(), 0
        while k / HZ <= duration:
            if stop.is_set():
                return False
            sent = self.send(phase, *at(k / HZ), raw=raw)
            if until and until(sent):
                return True
            k += 1
            wait = t0 + k / HZ - time.perf_counter()
            self.late += wait < 0
            time.sleep(max(0.0, wait))
        return True

    def go(self, pose, settle):
        """To a pose through guard. ``settle``: then wait until guard sends that very pose (it rests on the shell slowly)."""
        if not self.stream("approach", *glide(self.here(), pose)):
            return False
        if not settle:
            return True
        there = [False]

        def close(sent):
            there[0] = sent is not None and np.linalg.norm(sent[0][:3, 3] - pose[0][:3, 3]) < 1e-3
            return there[0]
        if not self.stream("settle", lambda _: pose, 8.0, until=close):
            return False
        if not there[0]:
            raise RuntimeError("the first pose is too close to the shell to be reached slowly: not played")
        return True


def play(move, mode):
    run, name = None, time.strftime("%Y%m%d-%H%M%S") + f"_{(move or 'neutral').replace(' > ', '+')}_{mode}"
    try:
        if move and ">" in move and mode != "live":
            state["text"] = "One move after another: SafeShell live only."
            return
        if why := refuse():
            state["text"] = why
            return
        parts = [safeshell.load(m) for m in move.split(" > ")] if move else []
        if mode == "protect":
            state["text"] = f"{move}: preparing the protected copy"
            parts = [safeshell.protect(p) for p in parts]
        with ReachyMini(host="127.0.0.1", port=DAEMON, connection_mode="network", media_backend="no_media") as mini:
            mini.stop_head_tracking()
            mini.disable_wobbling()
            run = Run(mini)
            ok = True
            if parts:
                state.update(text=f"Playing {move}: {MODES[mode]}", run=name)
                ok = run.go(parts[0].evaluate(0.0), settle=mode != "live")
                for i, p in enumerate(parts):
                    if i:
                        ok = ok and run.stream("between", *glide(run.last, p.evaluate(0.0)))
                    ok = ok and run.stream(p.name, p.evaluate, p.duration, raw=mode != "live")
                late = run.late
            else:
                state["text"] = "Going to neutral"
            if ok:
                run.stream("neutral", *glide(run.here(), (NEUTRAL, REST, 0.0)))
            if stop.is_set():
                state["text"] = "Stopped: the head holds its pose. Press Neutral, or play a move."
            else:
                state["text"] = f"Done: {move}, {MODES[mode]} ({late} late ticks). What did you see?" if parts else "At neutral."
    except Exception as e:  # noqa: BLE001 - shown on the page
        state["text"] = f"Error: {e}"
    finally:
        if run and run.rows and move:
            LOGS.mkdir(exist_ok=True)
            with open(LOGS / f"{name}.jsonl", "w") as f:
                f.write(json.dumps(dict(move=move, mode=mode, version=safeshell.__version__)) + "\n")
                f.writelines(json.dumps(r) + "\n" for r in run.rows)
        lock.release()


def power(on):
    try:
        daemon("daemon/start?wake_up=true" if on else "daemon/stop?goto_sleep=true", post=True)
        state["text"] = "Waking up. Wait until the robot is still." if on else "Going to sleep."
    except Exception as e:  # noqa: BLE001
        state["text"] = f"Error: {e}"
    finally:
        lock.release()


PAGE = """<!doctype html><meta charset=utf-8><meta name=viewport content="width=device-width"><title>Slow contact</title>
<style>body{font:18px system-ui;max-width:820px;margin:20px auto;padding:0 16px;background:#111;color:#eee}
button,select,input{font:inherit;padding:18px;margin:5px 0;border:0;border-radius:8px;background:#444;color:#fff;width:100%;box-sizing:border-box}
.r{display:flex;gap:10px}.a{background:#0f766e}#stop{background:#b91c1c;font-size:1.8em;font-weight:800}#n button{padding:10px}
#n{display:grid;grid-template-columns:repeat(4,1fr);gap:8px}#s{min-height:2.6em;font-size:1.15em}</style>
<div class=r><button onclick="f('/wake')">Wake up</button><button onclick="f('/neutral')">Neutral</button><button onclick="f('/sleep')">Sleep</button></div>
<select id=m>OPTIONS</select>
<div class=r><button class=a onclick="p('live')">SafeShell live</button><button class=a onclick="p('protect')">SafeShell protect</button><button onclick="p('original')">Original</button></div>
<button id=stop onclick="f('/stop')">STOP</button><p id=s></p>
<div id=n>NOTES</div><input id=c placeholder="Comment, then Enter" onkeydown="if(event.key=='Enter'){n(this.value);this.value=''}"><p id=l></p>
<script>const $=i=>document.getElementById(i),f=u=>fetch(u,{method:'POST'}),p=v=>{$('l').textContent='';f('/play?'+encodeURIComponent($('m').value)+'&'+v)};
const n=async t=>{const r=await f('/note?'+encodeURIComponent(t));$('l').textContent=await r.text()};
addEventListener('keydown',e=>{if(e.key=='Escape')f('/stop')});
setInterval(async()=>{try{$('s').textContent=await(await fetch('/state')).text()}catch{$('s').textContent='Page disconnected from the robot.'}},400)
</script>""".replace("OPTIONS", "".join(f"<option>{m.replace('>', '&gt;')}" for m in MOVES)).replace(
    "NOTES", "".join(f"<button onclick=\"n('{x}')\">{x}</button>" for x in NOTES))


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
        answer = "ok"
        if path == "/stop":
            stop.set()
        elif path == "/note":
            if state["run"]:
                LOGS.mkdir(exist_ok=True)
                note = dict(run=state["run"], note=urllib.parse.unquote(query), at=time.strftime("%FT%T"))
                with open(LOGS / "notes.jsonl", "a") as f:
                    f.write(json.dumps(note, ensure_ascii=False) + "\n")
                answer = f"Noted: {note['note']} ({state['run'].split('_', 1)[1]})"
            else:
                answer = "Play a move first."
        else:
            move, _, mode = query.partition("&")
            move = urllib.parse.unquote(move)
            job = {"/play": (play, (move, mode)), "/neutral": (play, (None, "live")), "/wake": (power, (True,)),
                   "/sleep": (power, (False,))}.get(path)
            if job and (path != "/play" or (move in MOVES and mode in MODES)) and lock.acquire(blocking=False):
                stop.clear()
                threading.Thread(target=job[0], args=job[1], daemon=True).start()
        self.reply(answer)


if __name__ == "__main__":
    print("http://127.0.0.1:7861", flush=True)
    ThreadingHTTPServer(("127.0.0.1", 7861), Handler).serve_forever()
