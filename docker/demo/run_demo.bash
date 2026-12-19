#!/usr/bin/env bash
# Headless EVA-Planner demo: the repository's simulation (simulation.launch without
# rviz) on the paper's 40 x 5 m random-forest benchmark map; flight_monitor.py sends
# the goal across the forest and evaluates the flight (Table II reports flight time).
#
# Environment:
#   DEMO_DENSITIES  space-separated name:obs_num (default "d0.16:32"; the paper's sweep
#                   on 200 m2 of forest is "d0.04:8 d0.16:32 d0.28:56 d0.40:80")
#   DEMO_TRIALS     trials per density (default 1; the map is re-drawn every run)
#   DEMO_MAP_X, DEMO_MAP_Y  planner/simulation map size in m (default 40 x 10)
#   DEMO_FOREST_Y   width of the random forest (default 5: the paper's 40 x 5 m forest).
#                   With a planner map only 5 m wide the quadrotor sometimes leaves the map
#                   and the simulation diverges, so the map is 10 m wide by default.
#   DEMO_TIMEOUT    seconds of flight per trial before giving up (default 120)
#   DEMO_OUT_DIR    where per-trial JSON and launch logs go (default: a temp dir)
set -u
# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash
# shellcheck disable=SC1091
source "${WS_DIR:-/ws}/devel/setup.bash"

DEMO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DENSITIES="${DEMO_DENSITIES:-d0.16:32}"
TRIALS="${DEMO_TRIALS:-1}"
MAP_X="${DEMO_MAP_X:-40.0}"
MAP_Y="${DEMO_MAP_Y:-10.0}"
FOREST_Y="${DEMO_FOREST_Y:-5.0}"
TIMEOUT="${DEMO_TIMEOUT:-120}"
DEMO_OUT_DIR="${DEMO_OUT_DIR:-$(mktemp -d -t eva_planner_XXXXXX)}"
export DEMO_OUT_DIR ROS_HOME="${DEMO_OUT_DIR}/ros"
mkdir -p "${ROS_HOME}"
# Start 1 m inside the west edge; the map generator keeps (19, 0) free for the goal.
INIT_X="$(python3 -c "print(-${MAP_X} / 2 + 1)")"
echo "[demo] output dir: ${DEMO_OUT_DIR}; map ${MAP_X} x ${MAP_Y} m, forest width ${FOREST_Y} m; velocity limit 3 m/s (traj.yaml/planner_sim.xml)"

for dens in ${DENSITIES}; do
  IFS=: read -r name obs <<< "${dens}"
  for trial in $(seq 1 "${TRIALS}"); do
    label="${name}_t${trial}"
    echo "[demo] === trial ${label}: ${obs} cylinders ==="
    roslaunch "${DEMO_DIR}/demo_sim.launch" obs_num:="${obs}" map_size_x:="${MAP_X}" \
      map_size_y:="${MAP_Y}" forest_size_y:="${FOREST_Y}" init_x:="${INIT_X}" > "${DEMO_OUT_DIR}/${label}_launch.log" 2>&1 &
    launch_pid=$!
    roscore_wait=0
    until rostopic list > /dev/null 2>&1 || [ "${roscore_wait}" -ge 60 ]; do
      sleep 1; roscore_wait=$((roscore_wait + 1))
    done
    python3 "${DEMO_DIR}/flight_monitor.py" _label:="${label}" _timeout:="${TIMEOUT}" \
      2>&1 | grep --line-buffered '\[demo\]'
    kill -INT "${launch_pid}" 2> /dev/null
    wait "${launch_pid}" 2> /dev/null
  done
done

python3 - "${DEMO_OUT_DIR}" << 'PYEOF'
import glob
import json
import re
import sys

out = sys.argv[1]
rows = [json.load(open(f)) for f in sorted(glob.glob(out + '/*.json'))]
ansi = re.compile(r'\x1b\[[0-9;]*m')
groups = {}
for r in rows:
    with open('%s/%s_launch.log' % (out, r['label']), errors='replace') as f:
        log = ansi.sub('', f.read())
    r['mpcc_fail'] = log.count('generate new high mpcc fail')
    r['replan_obs'] = log.count('low traj is in obs')
    groups.setdefault(r['label'].rsplit('_t', 1)[0], []).append(r)
print('[demo] SUMMARY (paper Table II, 40 x 5 m random forest, 3 m/s limit, EVA flight time: '
      '0.04 obs/m2 19.28 s, 0.16: 25.02 s, 0.28: 31.04 s, 0.40: 33.01 s; SDDM 20.74/29.50/40.05/42.90 s)')
ok_all = bool(rows)


def mean(rs, key):
    vals = [r[key] for r in rs if r[key] is not None]
    return '%.2f' % (sum(vals) / len(vals)) if vals else 'n/a'


for name, rs in groups.items():
    succ = [r for r in rs if r['success']]
    ok_all = ok_all and len(succ) == len(rs)
    clear = [r['min_clearance'] for r in succ if r['min_clearance'] is not None]
    print('[demo] %-6s success %d/%d  flight_time %s s  path %s m  mean_speed %s m/s  '
          'max_speed %s m/s  speed near/far obstacles %s/%s m/s  min_clearance %s  '
          'mpcc_fail %d  safety_replans %d' % (
              name, len(succ), len(rs), mean(succ, 'flight_time'), mean(succ, 'path_length'),
              mean(succ, 'mean_speed'), mean(succ, 'max_speed'), mean(succ, 'speed_near'),
              mean(succ, 'speed_far'), '%.3f m' % min(clear) if clear else 'n/a',
              sum(r['mpcc_fail'] for r in rs), sum(r['replan_obs'] for r in rs)))
print('[demo] RESULT: %s' % ('PASS' if ok_all else 'FAIL'))
PYEOF
