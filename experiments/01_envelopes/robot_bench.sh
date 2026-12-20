#!/bin/sh
# CPU-only benchmark on the robot (CM4). Throwaway venv in /tmp, nice -n 19,
# no daemon/app/config access, no motion. Cleans up /tmp afterwards.
# Uses a stub `reachy_mini` package (kinematics + URDF only) to avoid installing the full SDK.
set -e
cd "$(dirname "$0")"  # experiments/01_envelopes: scripts and results/ side by side
HOST=${HOST:-pollen@reachy-mini.local}
PY=${PY:-python}
SRC=${SRC:-$($PY -c "import os, reachy_mini; print(os.path.dirname(reachy_mini.__file__))")}
STAGE=$(mktemp -d)
mkdir -p "$STAGE/rb/reachy_mini/utils" "$STAGE/rb/reachy_mini/assets" "$STAGE/rb/reachy_mini/descriptions/reachy_mini" "$STAGE/rb/results"
touch "$STAGE/rb/reachy_mini/__init__.py"
cp -r "$SRC/kinematics" "$STAGE/rb/reachy_mini/"
cp "$SRC/utils/__init__.py" "$SRC/utils/rotation.py" "$STAGE/rb/reachy_mini/utils/"
cp "$SRC/assets/kinematics_data.json" "$STAGE/rb/reachy_mini/assets/"
cp -r "$SRC/descriptions/reachy_mini/urdf" "$STAGE/rb/reachy_mini/descriptions/reachy_mini/"
cp envelope.py bench.py "$STAGE/rb/"
cp results/table_simple_z-roll-pitch-yaw_5-5-5-5.npz results/table_simple_x-z-roll-pitch-yaw_8-5-5-5-5.npz \
   results/table_simple_x-y-z-roll-pitch-yaw_8-10-5-5-5-5.npz results/proxy_simple.npz results/trajectories.npz "$STAGE/rb/results/" 2>/dev/null || true
tar -C "$STAGE" -czf "$STAGE/rb.tgz" rb
scp -q "$STAGE/rb.tgz" "$HOST:/tmp/rb.tgz"
ssh "$HOST" 'set -e; cd /tmp && tar xzf rb.tgz && rm rb.tgz && cd rb &&
  nice -n 19 python3 -m venv /tmp/rb/venv &&
  PIP_NO_CACHE_DIR=1 nice -n 19 /tmp/rb/venv/bin/pip install -q numpy reachy_mini_rust_kinematics==1.0.3 placo==0.9.14 "cmeel-urdfdom<5" "cmeel-tinyxml2<11" &&
  cat /proc/loadavg &&
  OMP_NUM_THREADS=1 PYTHONPATH=/tmp/rb nice -n 19 /tmp/rb/venv/bin/python bench.py --n 5000 --json /tmp/rb/bench_robot.json \
     --table6 results/table_simple_x-y-z-roll-pitch-yaw_8-10-5-5-5-5.npz;
  cat /proc/loadavg' || echo "remote run failed"
scp -q "$HOST:/tmp/rb/bench_robot.json" results/bench_robot.json || true
ssh "$HOST" 'rm -rf /tmp/rb /tmp/rb.tgz; ls -d /tmp/rb 2>/dev/null || echo "robot /tmp cleaned"'
rm -rf "$STAGE"
