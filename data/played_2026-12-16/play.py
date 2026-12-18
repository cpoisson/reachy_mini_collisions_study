import json
import time
import math
import sys
import threading
import urllib.request
import subprocess
B="http://reachy-mini.local:8000"
D="pollen-robotics/reachy-mini-emotions-library"
def req(path, data=None):
    r=urllib.request.Request(B+path, data=json.dumps(data).encode() if data is not None else None,
        headers={"Content-Type":"application/json"}, method="POST" if data is not None else "GET")
    return json.load(urllib.request.urlopen(r, timeout=5))
def neutral():
    req("/api/move/goto", {"head_pose":{"x":0,"y":0,"z":0,"roll":0,"pitch":0,"yaw":0},"antennas":[0,0],"body_yaw":0,"duration":2.0})
    time.sleep(2.5)
def log_poses(stop, out):
    while not stop.is_set():
        try:
            d=req("/api/state/full?with_target_head_pose=true&with_head_joints=true&with_target_head_joints=true")
            out.append((time.time(), d))
        except Exception: pass
        time.sleep(0.04)
def run(name, starter):
    neutral()
    t0=time.strftime("%Y-%m-%d %H:%M:%S", time.gmtime())
    out=[]; stop=threading.Event(); th=threading.Thread(target=log_poses,args=(stop,out)); th.start()
    tstart=time.time(); starter()
    time.sleep(1.0)
    while time.time()-tstart<40:
        try:
            if not req("/api/move/running") and time.time()-tstart>3: break
        except Exception: pass
        time.sleep(0.3)
    time.sleep(1.0); stop.set(); th.join()
    deg=math.degrees
    hp=[d["head_pose"] for _,d in out]; by=[d["body_yaw"] for _,d in out]
    tj=[(d.get("target_head_joints"),d.get("head_joints")) for _,d in out]
    jerr=[max(abs(a-b) for a,b in zip(t,p)) for t,p in tj if t and p]
    rel=[abs(deg(h["yaw"]-b)) for h,b in zip(hp,by)]
    s={"move":name,"samples":len(out),"dur_s":round(out[-1][0]-out[0][0],1) if out else 0,
       "z_mm":[round(min(h["z"] for h in hp)*1000,1),round(max(h["z"] for h in hp)*1000,1)],
       "roll":[round(deg(min(h["roll"] for h in hp)),1),round(deg(max(h["roll"] for h in hp)),1)],
       "pitch":[round(deg(min(h["pitch"] for h in hp)),1),round(deg(max(h["pitch"] for h in hp)),1)],
       "yaw":[round(deg(min(h["yaw"] for h in hp)),1),round(deg(max(h["yaw"] for h in hp)),1)],
       "body_yaw":[round(deg(min(by)),1),round(deg(max(by)),1)],
       "max_rel_yaw":round(max(rel),1),
       "max_joint_track_err_deg":round(deg(max(jerr)),1) if jerr else None}
    ik=subprocess.run(["ssh","-o","BatchMode=yes","pollen@reachy-mini.local",
        f"sudo -n journalctl -u reachy-mini-daemon --since '{t0}' --utc --no-pager | grep -c 'IK error'"],capture_output=True,text=True).stdout.strip()
    s["ik_errors"]=ik
    print(json.dumps(s)); sys.stdout.flush()
    json.dump([{"t":t,**d} for t,d in out], open(f"/tmp/reachy_play/{name}.json","w"))
def emo(n): return lambda: req(f"/api/move/play/recorded-move-dataset/{D}/{n}", {})
moves=sys.argv[1:]
for m in moves:
    if m=="side_peekaboo":
        def st():
            subprocess.Popen(["ssh","-o","BatchMode=yes","pollen@reachy-mini.local",
              "/venvs/apps_venv/bin/python -c \"from reachy_mini import ReachyMini; from reachy_mini_dances_library.dance_move import DanceMove; m=ReachyMini(media_backend='no_media'); m.play_move(DanceMove('side_peekaboo'))\""])
        run(m, st)
    else:
        run(m, emo(m))
neutral()
