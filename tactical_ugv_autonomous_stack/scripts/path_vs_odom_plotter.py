#!/usr/bin/env python3
"""Records /ugv/pose (ZED-derived LegacyPose) odometry, every distinct /ugv/path (nav_msgs/Path)
and the segment-0 MPC trajectory of every new plan (/ugv/trajectory) for the lifetime of this
process, and plots actual-vs-planned x-y to a timestamped PNG under ../path_plots/.

Obstacles come from the latest /ugv/map (the 100x30x100 @ 0.2 m VoxelMap octomap_to_voxelmap
builds from the point cloud), i.e. exactly what the planners see. Each (i, k) column is collapsed
over height the same way husky_astar does it: occupied if ANY height j is occupied (code 3),
otherwise free-seen if any height is free (code 1), otherwise unknown (not drawn). Cell (i, k)
is drawn as a 0.2 m square centred at x = (i - 0.5)*0.2, y = (k + 0.5)*0.2 -- the same frame as
/ugv/pose and /ugv/path (octomap_to_voxelmap's sampling plus zed_odom_to_legacy_pose's offsets,
matching husky_astar's cellToWorldX/Y). The forced-occupied boundary ring is left out, and the
view is cropped to the path/odom/MPC extent plus PLOT_MARGIN_M so the 20 m grid doesn't zoom it out.

The PNG name is fixed at startup and the file is re-written (atomically) every SAVE_PERIOD_S
while data keeps arriving, and once more on shutdown. Saving only at exit lost every plot when
the launch was torn down uncleanly (tabs closed / SIGHUP), so the periodic save plus SIGHUP and
SIGTERM handlers make sure the PNG on disk is never more than SAVE_PERIOD_S stale.

Launched directly by bridge_nodes.launch.py as an ExecuteProcess alongside the rest of the stack.
"""

import datetime
import math
import os
import shutil
import signal

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Patch
import numpy as np

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from nav_msgs.msg import Path
from tactical_ugv_autonomous_stack.msg import LegacyPose, PlannerTrajectory, VoxelMap

OUTPUT_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'path_plots')
SAVE_PERIOD_S = 10.0
HEADING_ARROW_SPACING_M = 0.5
# /ugv/trajectory carries num_segments x horizon x state_dim floats, segment outer, with the
# header counts left at 0 (see legacy_bridge_node.cpp); segment 0 is horizon(10) x [x, y, xdot, ydot].
TRAJ_STATE_DIM = 4
TRAJ_HORIZON = 10
# /ugv/map cell codes (octomap_to_voxelmap_node.cpp) and plotting extent
MAP_FREE = 1
MAP_OCCUPIED = 3
PLOT_MARGIN_M = 1.5


class Recorder(Node):
    def __init__(self, out_path):
        super().__init__('path_vs_odom_recorder')
        self.out_path = out_path
        self.odom = []            # (x, y, psi)
        self.paths = []           # list of [(x, y), ...], one per distinct path
        self.trajs = []           # list of [(x, y), ...], segment 0 of each distinct plan
        self.map_msg = None       # latest /ugv/map (octomap is cumulative, so the latest is enough)
        self.dirty = False
        self.saved_once = False
        self.create_subscription(LegacyPose, '/ugv/pose', self.pose_cb, 10)
        self.create_subscription(Path, '/ugv/path', self.path_cb, 10)
        self.create_subscription(PlannerTrajectory, '/ugv/trajectory', self.traj_cb, 10)
        self.create_subscription(VoxelMap, '/ugv/map', self.map_cb, 1)
        self.create_timer(SAVE_PERIOD_S, self.periodic_save)
        self.get_logger().info(
            f"Recording /ugv/pose, /ugv/path, /ugv/trajectory, /ugv/map; plot saved every "
            f"{SAVE_PERIOD_S:.0f}s to {self.out_path}")

    def pose_cb(self, msg):
        self.odom.append((msg.x, msg.y, msg.psi))
        self.dirty = True

    def path_cb(self, msg):
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        if pts and (not self.paths or pts != self.paths[-1]):
            self.paths.append(pts)
            self.dirty = True

    def traj_cb(self, msg):
        n = TRAJ_HORIZON * TRAJ_STATE_DIM
        if len(msg.data) < n:
            return
        seg0 = [(msg.data[k], msg.data[k + 1]) for k in range(0, n, TRAJ_STATE_DIM)]
        # Skip all-zero placeholders and repeats of the plan already recorded
        if all(abs(x) < 1e-6 and abs(y) < 1e-6 for x, y in seg0):
            return
        if self.trajs and all(abs(a[0] - b[0]) < 1e-4 and abs(a[1] - b[1]) < 1e-4
                              for a, b in zip(seg0, self.trajs[-1])):
            return
        self.trajs.append(seg0)
        self.dirty = True

    def map_cb(self, msg):
        # Keep the raw message; it is only decoded when a plot is saved
        self.map_msg = msg
        self.dirty = True

    def periodic_save(self):
        if self.dirty:
            save_plot(self)


def map_columns(msg):
    """Collapse /ugv/map over height: returns (codes[k, i], resolution) with 0 = unknown,
    1 = seen free, 2 = occupied, or None if there is no usable map."""
    if msg is None:
        return None
    sx, sy, sz = int(msg.size_x), int(msg.size_y), int(msg.size_z)
    data = np.asarray(msg.data, dtype=np.int8)
    if sx <= 0 or sy <= 0 or sz <= 0 or data.size < sx * sy * sz:
        return None
    # byte index = k*(sy*sx) + j*sx + i  ->  [k, j, i]
    grid = data[:sx * sy * sz].reshape(sz, sy, sx)
    occupied = (grid == MAP_OCCUPIED).any(axis=1)
    free = (grid == MAP_FREE).any(axis=1)
    codes = np.zeros((sz, sx), dtype=np.int8)
    codes[free] = 1
    codes[occupied] = 2
    # Drop the forced-occupied boundary ring (i = 0 / sx-1, k = 0 / sz-1): it isn't sensor data
    codes[0, :] = codes[-1, :] = 0
    codes[:, 0] = codes[:, -1] = 0
    return codes, float(msg.resolution) or 0.2


def draw_map(ax, msg):
    cols = map_columns(msg)
    if cols is None:
        return False
    codes, res = cols
    sz, sx = codes.shape
    # Cell i spans x in [(i-1)*res, i*res]; cell k spans y in [k*res, (k+1)*res]
    extent = (-res, (sx - 1) * res, 0.0, sz * res)
    shown = np.ma.masked_equal(codes, 0)
    ax.imshow(shown, origin='lower', extent=extent, cmap=ListedColormap(['0.88', '0.25']),
              vmin=1, vmax=2, interpolation='nearest', zorder=0)
    return bool((codes > 0).any())


def set_view(ax, node):
    """Fit the view to what was driven/planned (not the whole 20 m map), with equal axes."""
    xs, ys = [], []
    for path in node.paths:
        xs += [p[0] for p in path]; ys += [p[1] for p in path]
    for traj in node.trajs:
        xs += [p[0] for p in traj]; ys += [p[1] for p in traj]
    xs += [p[0] for p in node.odom]; ys += [p[1] for p in node.odom]
    if not xs:
        ax.set_aspect('equal', adjustable='datalim')
        return
    x0, x1 = min(xs) - PLOT_MARGIN_M, max(xs) + PLOT_MARGIN_M
    y0, y1 = min(ys) - PLOT_MARGIN_M, max(ys) + PLOT_MARGIN_M
    # Square the window so equal aspect doesn't squash it
    half = max(x1 - x0, y1 - y0) / 2
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    ax.set_xlim(cx - half, cx + half)
    ax.set_ylim(cy - half, cy + half)
    ax.set_aspect('equal', adjustable='box')


def save_plot(node: Recorder) -> None:
    os.makedirs(OUTPUT_DIR, exist_ok=True)
    now = datetime.datetime.now()

    fig, ax = plt.subplots(figsize=(9, 9))

    has_map = draw_map(ax, node.map_msg)

    # Older paths faint, latest path bold
    for i, path in enumerate(node.paths):
        px, py = zip(*path)
        latest = i == len(node.paths) - 1
        ax.plot(px, py, 'o--' if latest else '--', color='tab:orange',
                alpha=1.0 if latest else 0.25, markersize=4 if latest else 0,
                label=f'Planned path (latest of {len(node.paths)})' if latest else None)

    # Segment-0 MPC trajectory of every plan
    for i, traj in enumerate(node.trajs):
        tx, ty = zip(*traj)
        ax.plot(tx, ty, '-', color='tab:purple', alpha=0.6, linewidth=1.0,
                label=f'MPC segment-0 plans ({len(node.trajs)})' if i == 0 else None)
        ax.plot(tx[0], ty[0], '.', color='tab:purple', alpha=0.6)

    if node.odom:
        ox = [p[0] for p in node.odom]
        oy = [p[1] for p in node.odom]
        ax.plot(ox, oy, '-', color='tab:blue', label='ZED odometry (actual)', linewidth=1.5)
        ax.plot(ox[0], oy[0], '^', color='tab:green', label='start', markersize=10)
        ax.plot(ox[-1], oy[-1], 's', color='tab:red', label='end', markersize=10)

        # Measured heading (psi) arrows every HEADING_ARROW_SPACING_M of travel
        ax_x, ax_y, ax_u, ax_v = [], [], [], []
        last = None
        for x, y, psi in node.odom:
            if last is None or math.hypot(x - last[0], y - last[1]) >= HEADING_ARROW_SPACING_M:
                ax_x.append(x); ax_y.append(y)
                ax_u.append(math.cos(psi)); ax_v.append(math.sin(psi))
                last = (x, y)
        ax.quiver(ax_x, ax_y, ax_u, ax_v, color='tab:green', scale=25, width=0.004,
                  label='measured heading (psi)')

    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.set_title(f'Planned path / MPC plans vs. actual ZED odometry -- {now.strftime("%Y-%m-%d %H:%M:%S")}')
    handles, _ = ax.get_legend_handles_labels()
    if has_map:
        handles += [Patch(color='0.25', label='obstacle (/ugv/map, any height)'),
                    Patch(color='0.88', label='seen free (/ugv/map)')]
    ax.legend(handles=handles, loc='best', fontsize=8)
    set_view(ax, node)
    ax.grid(True)
    fig.tight_layout()

    # Atomic write: a kill mid-savefig never leaves a truncated PNG behind
    tmp_path = node.out_path + '.tmp.png'
    fig.savefig(tmp_path, dpi=150)
    plt.close(fig)
    os.replace(tmp_path, node.out_path)
    node.dirty = False

    # Also keep a copy beside this run's Diagnostic_Logs (UGV_LOG_DIR is set by the launch file)
    log_dir = os.environ.get('UGV_LOG_DIR')
    if log_dir and os.path.isdir(log_dir):
        run_copy = os.path.join(log_dir, os.path.basename(node.out_path))
        shutil.copyfile(node.out_path, run_copy + '.tmp')
        os.replace(run_copy + '.tmp', run_copy)

    if not node.saved_once:
        node.saved_once = True
        node.get_logger().info(f"Saving path-vs-odom plot to {node.out_path}")


def main():
    rclpy.init()
    # Share the launch's run ID so the PNG name matches its Diagnostic_Logs/runs/<run_id>/ folder
    timestamp = (os.environ.get('UGV_RUN_ID')
                 or datetime.datetime.now().strftime('%Y-%m-%d_%H-%M-%S'))
    node = Recorder(os.path.join(OUTPUT_DIR, f'path_vs_odom_{timestamp}.png'))

    # SIGINT stays with rclpy (spin returns / raises below). SIGHUP (terminal tab closed) and
    # SIGTERM (launch escalation) would otherwise kill the process without running `finally`.
    def save_and_exit(signum, _frame):
        try:
            save_plot(node)
        finally:
            os._exit(0)
    signal.signal(signal.SIGHUP, save_and_exit)
    signal.signal(signal.SIGTERM, save_and_exit)

    try:
        # spin_once with a short timeout instead of rclpy.spin(): Python signal handlers only run
        # when control returns to the interpreter, and spin() can block in C until the next
        # callback (up to SAVE_PERIOD_S), delaying the SIGHUP/SIGTERM save by that long.
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        save_plot(node)
        n_odom, n_path, n_traj = len(node.odom), len(node.paths), len(node.trajs)
        print(f"Saved path-vs-odom plot ({n_odom} odom samples, {n_path} paths, {n_traj} MPC plans) "
              f"to {node.out_path}", flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
