#!/usr/bin/env python3
"""Send a fixed set of start/goal queries to vox_nav's planner_server and score the paths.

The start pose is given to the planner through TF (map -> base_link), exactly as in the
upstream system; the goal through the compute_path_to_pose action. Every returned path is
checked against the bundled terrain (uneven_world.pcd): clearance = path z - terrain z.
Usage: plan_client.py <plugin_name> <pcd> <out.json>
"""
import json, math, sys, time
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TransformStamped
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from vox_nav_msgs.action import ComputePathToPose

# Start/goal z (used by SE3Planner only) = terrain + ELEV.
# (start_x, start_y, goal_x, goal_y): valley-to-hill and across-terrain queries
QUERIES = [
    (0.0, 0.0, 30.0, 30.0),
    (0.0, 0.0, -30.0, 20.0),
    (-10.0, -10.0, 20.0, -30.0),
    (10.0, 10.0, -40.0, -40.0),
    (-20.0, 30.0, 40.0, 0.0),
]
CELL = 0.5
ELEV = 1.8   # = map server node_elevation_distance (surfels are lifted by this much)
BAND = (0.0, 3.6)  # 'on terrain': above ground, at most 2x the surfel elevation


def load_terrain(pcd):
    raw = open(pcd, 'rb').read()
    hdr_end = raw.index(b'DATA binary\n') + len(b'DATA binary\n')
    n = int([l for l in raw[:hdr_end].decode().splitlines() if l.startswith('POINTS')][0].split()[1])
    pts = np.frombuffer(raw[hdr_end:hdr_end + n * 16], dtype=np.float32).reshape(-1, 4)[:, :3]
    ix = np.floor((pts[:, 0] + 50) / CELL).astype(int)
    iy = np.floor((pts[:, 1] + 50) / CELL).astype(int)
    size = int(100 / CELL) + 1
    grid = np.full((size, size), np.nan)
    ok = (ix >= 0) & (ix < size) & (iy >= 0) & (iy < size)
    order = np.argsort(pts[ok, 2])  # max z per cell: later (higher) writes win
    grid[ix[ok][order], iy[ok][order]] = pts[ok, 2][order]
    return grid


def terrain_z(grid, x, y):
    i = int(np.floor((x + 50) / CELL)); j = int(np.floor((y + 50) / CELL))
    i = min(max(i, 0), grid.shape[0] - 1); j = min(max(j, 0), grid.shape[1] - 1)
    return float(grid[i, j])


def yaw_q(yaw):
    return (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))


def main():
    plugin, pcd, out = sys.argv[1], sys.argv[2], sys.argv[3]
    grid = load_terrain(pcd)
    rclpy.init()
    node = Node('osrr_plan_client')
    tfb = StaticTransformBroadcaster(node)
    ac = ActionClient(node, ComputePathToPose, 'compute_path_to_pose')
    if not ac.wait_for_server(timeout_sec=600.0):
        print('[client] action server not available'); sys.exit(2)
    results = []
    for k, (sx, sy, gx, gy) in enumerate(QUERIES):
        yaw = math.atan2(gy - sy, gx - sx)
        sz = terrain_z(grid, sx, sy) + ELEV
        gz = terrain_z(grid, gx, gy) + ELEV
        t = TransformStamped()
        t.header.stamp = node.get_clock().now().to_msg()
        t.header.frame_id = 'map'; t.child_frame_id = 'base_link'
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = sx, sy, sz
        (t.transform.rotation.x, t.transform.rotation.y,
         t.transform.rotation.z, t.transform.rotation.w) = yaw_q(yaw)
        tfb.sendTransform(t)
        t_end = time.time() + 1.5
        while time.time() < t_end:
            rclpy.spin_once(node, timeout_sec=0.1)
        goal = ComputePathToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x, goal.pose.pose.position.y, goal.pose.pose.position.z = gx, gy, gz
        (goal.pose.pose.orientation.x, goal.pose.pose.orientation.y,
         goal.pose.pose.orientation.z, goal.pose.pose.orientation.w) = yaw_q(yaw)
        goal.planner_id = plugin
        t0 = time.time()
        fut = ac.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=30.0)
        gh = fut.result()
        res_fut = gh.get_result_async()
        # planner_server never answers a failed goal: bound the wait
        rclpy.spin_until_future_complete(node, res_fut, timeout_sec=40.0)
        dt = time.time() - t0
        rec = dict(query=k, start=[sx, sy], goal=[gx, gy], solved=False, wall_s=round(dt, 2))
        if res_fut.done() and len(res_fut.result().result.path.poses) > 0:
            P = np.array([[p.pose.position.x, p.pose.position.y, p.pose.position.z]
                          for p in res_fut.result().result.path.poses])
            clr = np.array([z - terrain_z(grid, x, y) for x, y, z in P])
            clr = clr[np.isfinite(clr)]
            end_err = float(np.hypot(P[-1, 0] - gx, P[-1, 1] - gy))
            rec.update(solved=True, poses=len(P),
                       len2d=float(np.sum(np.linalg.norm(np.diff(P[:, :2], axis=0), axis=1))),
                       len3d=float(np.sum(np.linalg.norm(np.diff(P, axis=0), axis=1))),
                       zmin=float(P[:, 2].min()), zmax=float(P[:, 2].max()),
                       clr_min=float(clr.min()), clr_mean=float(clr.mean()),
                       clr_std=float(clr.std()), clr_median=float(np.median(clr)),
                       frac_on_terrain=float(np.mean((clr >= BAND[0]) & (clr <= BAND[1]))),
                       goal_xy_err=end_err)
        else:
            if not res_fut.done():
                gh.cancel_goal_async()
        results.append(rec)
        print('[client] %s q%d %s' % (plugin, k, json.dumps(rec)), flush=True)
    json.dump(results, open(out, 'w'), indent=1)
    node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
