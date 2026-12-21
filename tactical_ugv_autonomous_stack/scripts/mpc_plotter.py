#!/usr/bin/env python3
"""Records the final, complete MPC plan of every planning episode on /ugv/trajectory (ALL segments,
not just segment 0) for the lifetime of this process and plots their x-y positions coloured by time
to a timestamped PNG under ../mpc_plots/.

Why only the final plan per episode: fmpc_uncut solves an episode one segment at a time, writing
each into a shared full_trajectory buffer, while its communication thread publishes that buffer on
a timer (f_mpc_communication.cpp). Mid-episode messages therefore mix the new episode's early
segments with the previous episode's later ones. Every episode rewrites segment 0 first, so a
change in segment 0 marks a new episode, and the last message received before it is the previous
episode's complete plan. The episode still in progress at shutdown is drawn as its latest message
(normally complete, since an episode takes well under a second).

Each plan is drawn as one polyline through all of its segments (segment 0 first), coloured by when
its episode started (seconds since the first episode). Small dots mark the boundaries between
segments, and a square marks where each plan starts.

Saving works like path_vs_odom_plotter.py: the PNG name is fixed at startup, the file is
re-written atomically every SAVE_PERIOD_S while new plans arrive, and once more on Ctrl+C / SIGHUP /
SIGTERM. When the launch file sets UGV_RUN_ID / UGV_LOG_DIR, the PNG takes the run's timestamp and a
copy is also saved in that run's Diagnostic_Logs/runs/<run_id>/ folder.

Launched directly by bridge_nodes.launch.py as an ExecuteProcess alongside the rest of the stack.
"""

import datetime
import os
import shutil
import signal

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import cm, colors

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tactical_ugv_autonomous_stack.msg import PlannerTrajectory

OUTPUT_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'mpc_plots')
SAVE_PERIOD_S = 10.0
# /ugv/trajectory carries num_segments x horizon x state_dim floats, segment outer, with the header
# counts left at 0 (see legacy_bridge_node.cpp); each segment is horizon(10) x [x, y, xdot, ydot].
# The number of segments is therefore inferred from the data length.
TRAJ_STATE_DIM = 4
TRAJ_HORIZON = 10
SEG_LEN = TRAJ_HORIZON * TRAJ_STATE_DIM


def _is_zero(seg):
    return all(abs(x) < 1e-6 and abs(y) < 1e-6 for x, y in seg)


def _same(seg_a, seg_b, tol=1e-4):
    return len(seg_a) == len(seg_b) and all(
        abs(a[0] - b[0]) < tol and abs(a[1] - b[1]) < tol for a, b in zip(seg_a, seg_b))


def _same_plan(segs_a, segs_b):
    return len(segs_a) == len(segs_b) and all(_same(a, b) for a, b in zip(segs_a, segs_b))


class MpcRecorder(Node):
    def __init__(self, out_path):
        super().__init__('mpc_plotter')
        self.out_path = out_path
        # Finished episodes: (episode start t_sec, [segment, ...]), segment = [(x, y), ...]
        self.plans = []
        # Episode in progress: (episode start t_sec, latest segments received for it)
        self.pending = None
        self.dirty = False
        self.saved_once = False
        self.create_subscription(PlannerTrajectory, '/ugv/trajectory', self.traj_cb, 10)
        self.create_timer(SAVE_PERIOD_S, self.periodic_save)
        self.get_logger().info(
            f"Recording the final MPC plan of each episode on /ugv/trajectory; plot saved every "
            f"{SAVE_PERIOD_S:.0f}s to {self.out_path}")

    def traj_cb(self, msg):
        n_segs = len(msg.data) // SEG_LEN
        segments = []
        for s in range(n_segs):
            base = s * SEG_LEN
            seg = [(msg.data[base + k], msg.data[base + k + 1])
                   for k in range(0, SEG_LEN, TRAJ_STATE_DIM)]
            if _is_zero(seg):     # unused / placeholder segment
                continue
            segments.append(seg)
        if not segments:
            return
        if self.pending is None:
            self.pending = (self.get_clock().now().nanoseconds * 1e-9, segments)
            self.dirty = True
        elif not _same(self.pending[1][0], segments[0]):
            # Segment 0 changed: a new episode started, so the pending plan is final
            self.plans.append(self.pending)
            self.pending = (self.get_clock().now().nanoseconds * 1e-9, segments)
            self.dirty = True
        elif not _same_plan(self.pending[1], segments):
            # Same episode, later segments filled in: keep the latest version
            self.pending = (self.pending[0], segments)
            self.dirty = True

    def all_plans(self):
        return self.plans + ([self.pending] if self.pending else [])

    def periodic_save(self):
        if self.dirty:
            save_plot(self)


def save_plot(node: MpcRecorder) -> None:
    os.makedirs(OUTPUT_DIR, exist_ok=True)
    now = datetime.datetime.now()

    fig, ax = plt.subplots(figsize=(10, 9))

    plans = node.all_plans()
    if plans:
        t0 = plans[0][0]
        t_end = max(plans[-1][0] - t0, 1e-3)
        norm = colors.Normalize(vmin=0.0, vmax=t_end)
        cmap = plt.get_cmap('viridis')

        max_segs = 0
        for t, segments in plans:
            c = cmap(norm(t - t0))
            pts = [p for seg in segments for p in seg]
            xs, ys = zip(*pts)
            ax.plot(xs, ys, '-', color=c, alpha=0.7, linewidth=1.0)
            ax.plot(xs[0], ys[0], 's', color=c, markersize=3)
            # Segment boundaries (first point of every segment after the first)
            for seg in segments[1:]:
                ax.plot(seg[0][0], seg[0][1], '.', color=c, markersize=4, alpha=0.8)
            max_segs = max(max_segs, len(segments))

        sm = cm.ScalarMappable(norm=norm, cmap=cmap)
        sm.set_array([])
        fig.colorbar(sm, ax=ax, label='episode start, time since first episode [s]')

        # Legend proxies
        ax.plot([], [], '-', color='gray', label=f'Final MPC plan per episode ({len(plans)} episodes, '
                                                 f'up to {max_segs} segments)')
        ax.plot([], [], 's', color='gray', markersize=3, label='plan start')
        ax.plot([], [], '.', color='gray', label='segment boundary')
        ax.legend(loc='best', fontsize=8)

    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.set_title(f'Final MPC plan of each episode (all segments) -- {now.strftime("%Y-%m-%d %H:%M:%S")}')
    ax.axis('equal')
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
        node.get_logger().info(f"Saving MPC plot to {node.out_path}")


def main():
    rclpy.init()
    # Share the launch's run ID so the PNG name matches its Diagnostic_Logs/runs/<run_id>/ folder
    timestamp = (os.environ.get('UGV_RUN_ID')
                 or datetime.datetime.now().strftime('%Y-%m-%d_%H-%M-%S'))
    node = MpcRecorder(os.path.join(OUTPUT_DIR, f'mpc_{timestamp}.png'))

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
        # spin_once with a short timeout so the signal handlers above run promptly
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        save_plot(node)
        n_plans = len(node.all_plans())
        n_segs = sum(len(s) for _, s in node.all_plans())
        print(f"Saved MPC plot ({n_plans} episodes, {n_segs} segments) to {node.out_path}", flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
