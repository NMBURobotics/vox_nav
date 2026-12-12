#!/bin/bash
# Headless state-space comparison on the bundled uneven_world.pcd map:
#   map_manager_no_gps (PCD -> octomap + elevated surfels)  +  planner_server
#   with each plugin in $PLUGINS (default: ElevationPlanner SE2Planner SE3Planner),
#   5 fixed start/goal queries each (plan_client.py), then a summary table.
# PASS if ElevationPlanner solves >= 4/5 queries and >= 80% of its path poses lie 0..3.6 m above
# the terrain surface (surfels are lifted 1.8 m), i.e. the plans follow the uneven ground.
set +u
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-203}
PLUGINS=${PLUGINS:-"ElevationPlanner SE2Planner SE3Planner"}
PLANNER=${PLANNER:-PRMstar}
TIMEOUT=${PLANNER_TIMEOUT:-5.0}
OUT=${OUT:-/tmp/vox_nav_demo}
mkdir -p "$OUT"
P=/ws/demo/params.yaml

echo "[demo] starting map server on /ws/maps/uneven_world.pcd (1.84 M points)"
T0=$(date +%s)
/ws/install/vox_nav_map_server/lib/vox_nav_map_server/map_manager_no_gps --ros-args --params-file $P \
  -r __node:=vox_nav_map_server_rclcpp_node > "$OUT/map_server.log" 2>&1 &
MAP_PID=$!

for plugin in $PLUGINS; do
  echo "[demo] ===== $plugin ($PLANNER, timeout ${TIMEOUT}s) ====="
  /ws/install/vox_nav_planning/lib/vox_nav_planning/planner_server --ros-args --params-file $P \
    -r __node:=vox_nav_planner_server_rclcpp_node \
    -p planner_plugin:=$plugin -p planner_name:=$PLANNER -p planner_timeout:=$TIMEOUT \
    > "$OUT/planner_$plugin.log" 2>&1 &
  PS_PID=$!
  python3 /ws/demo/plan_client.py "$plugin" /ws/maps/uneven_world.pcd "$OUT/$plugin.json"
  kill -INT $PS_PID 2>/dev/null; sleep 2; kill -9 $PS_PID 2>/dev/null; wait $PS_PID 2>/dev/null; sleep 1
  grep -E "Recieved a valid|Path Length|No solution|Created planner|invalid start|invalid goal" "$OUT/planner_$plugin.log" | sed 's/^/[planner] /' | head -20
done
kill -INT $MAP_PID 2>/dev/null; sleep 1; kill -9 $MAP_PID 2>/dev/null
grep -iE "surfel|travers|octomap" "$OUT/map_server.log" | head -8 | sed 's/^/[map_server] /'
echo "[demo] total wall time: $(( $(date +%s) - T0 )) s"

python3 - "$OUT" $PLUGINS <<'PY'
import json, sys, os
out, plugins = sys.argv[1], sys.argv[2:]
nan = float("nan")
print("\n[demo] %-17s %6s %8s %8s %8s %10s %14s" % ("plugin", "solved", "len2d", "len3d", "z_range", "clr_median", "on_terrain[%]"))
ok = False
for p in plugins:
    f = os.path.join(out, p + ".json")
    if not os.path.exists(f):
        print("[demo] %-17s  (no results)" % p); continue
    R = json.load(open(f)); S = [r for r in R if r["solved"]]
    mean = lambda k: sum(r[k] for r in S) / len(S) if S else nan
    print("[demo] %-17s %3d/%-2d %8.1f %8.1f %8.1f %10.2f %14.1f" % (
        p, len(S), len(R), mean("len2d"), mean("len3d"),
        mean("zmax") - mean("zmin") if S else nan, mean("clr_median"), 100 * mean("frac_on_terrain")))
    if p == "ElevationPlanner":
        ok = len(S) >= 4 and mean("frac_on_terrain") >= 0.8
print("[demo] (on_terrain = share of path poses 0..3.6 m above the terrain surface; surfels are lifted 1.8 m)")
print("[demo] PASS criterion: ElevationPlanner solves >= 4/5 queries and >= 80% of its path poses are on the terrain")
print("[demo] RESULT: %s" % ("PASS" if ok else "FAIL"))
PY
