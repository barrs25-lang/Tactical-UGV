"""Launches the full stack: the four comm_server-replacement bridge nodes, plus the four
legacy planner binaries they talk to.

Data flow: octomap_server voxelizes the camera's point cloud into an octree and publishes it as
octomap_binary; octomap_to_voxelmap deserializes that octree into the fixed 100x30x100 @ 0.2m
dense layout the legacy binaries hardcode and republishes it as /ugv/map (see
src/perception/octomap_to_voxelmap_node.cpp for the exact index/byte-order/cell-code contract).
goal_generation_bridge publishes /ugv/goal, which path_planner_bridge consumes and turns into
/ugv/path, which trajectory_planner_bridge consumes and turns into /ugv/trajectory (state) and
/ugv/control_sequence ([vx, delta_f] -- NOT [F_x, delta_f]; see msg/ControlSequence.msg and
f_mpc_feedback_linearization.cpp's v_k for why F_x isn't usable on this vehicle).
control_sequence_to_ackermann consumes /ugv/control_sequence and republishes it as an
AckermannDriveStamped on /drive for the separately-launched f1tenth stack's /ackermann_mux to
arbitrate (see src/perception/control_sequence_to_ackermann_node.cpp for the full safety/rate
contract -- this is the only node in this launch file that can move the physical vehicle).
constraint_generation_bridge consumes /ugv/map + /ugv/pose (same as goal_generation) and
publishes /ugv/constraints, which trajectory_planner_bridge also consumes. /ugv/pose is provided
by zed_odom_to_legacy_pose, which republishes the ZED wrapper's odometry (/zed/zed_node/odom) as
LegacyPose (see src/perception/zed_odom_to_legacy_pose_node.cpp for the field-usage audit and the
finite-differencing used to derive velocity, since this installed ZED wrapper build never
populates the odometry message's twist). Only the camera's own point-cloud/driver stack (e.g. a
ZED wrapper launch) and the f1tenth stack (VESC driver, ackermann_mux, ackermann_to_vesc_node)
are still expected to come from elsewhere -- neither is started by this file. Until octomap_server
is actually receiving a point cloud and the ZED wrapper is actually publishing odometry, the
corresponding legacy binaries will simply block waiting for that first message, exactly as they
already block waiting for a TCP connection.

octomap_server's `frame_id` (config/octomap_params.yaml) MUST be set to whatever frame the
camera's own driver/wrapper publishes as its stable, start-anchored world frame --
octomap_to_voxelmap does not track vehicle
pose itself, it relies on octomap_server having already transformed points into that frame via
tf, so that frame's origin is the vehicle's start location. Confirmed against this system's live
ZED wrapper as "odom" (it publishes a dynamic odom -> zed_camera_link tf and never publishes a
base_link frame at all -- setting frame_id to a frame that doesn't exist makes octomap_server
silently fail to transform every cloud and never insert any points, which is what happened before
this was fixed). If the camera driver changes, re-confirm this against its actual tf tree
(`ros2 run tf2_ros tf2_echo <candidate_frame> <point_cloud's own frame_id>`) rather than assuming.
`cloud_in` is remapped below to this system's actual ZED point-cloud topic.

The legacy binaries (goal_generation, path_planner, fmpc_uncut, constraint_generation) are built
by each package's own plain CMakeLists.txt under
tactical_ugv_autonomous_stack/src/<package>/build/, not by this ament_cmake package's colcon
build -- there is no ROS-standard way to locate them from an installed package's own metadata,
so their location is derived below from this launch file's own installed path instead of being
hardcoded to one developer's machine (a previous version hardcoded it, which silently broke
every ExecuteProcess below on any other machine/checkout path). Each binary busy-loops
connect() until its bridge node is listening, so start order between a bridge and its binary
doesn't matter -- but you do need to have actually built all four first (cmake .. && make in
each package's own build/ directory) or the corresponding ExecuteProcess will fail to find its
executable. constraint_generation additionally needs libatlas-base-dev, libsdpa-dev,
libmumps-seq-dev, and liblapack-dev installed before it will build and link.
"""

import datetime
import glob
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch_ros.parameter_descriptions import ParameterValue
from launch.conditions import IfCondition, LaunchConfigurationEquals, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# This file installs to <workspace>/install/tactical_ugv_autonomous_stack/share/
# tactical_ugv_autonomous_stack/launch/bridge_nodes.launch.py -- six directories up from here is
# <workspace>. The legacy binaries live under <stack_src>/<package>/build/, where <stack_src> is
# the package's own src/ directory. Where that is relative to <workspace> depends on how the repo
# was checked out, so a few layouts are tried (first match wins):
#   1. $TACTICAL_UGV_STACK_SRC, if set (explicit override, always wins)
#   2. <workspace>/tactical_ugv_autonomous_stack/src           (workspace root IS the repo root)
#   3. <workspace>/src/<repo>/tactical_ugv_autonomous_stack/src (repo cloned inside <workspace>/src)
#   4. <workspace>/src/tactical_ugv_autonomous_stack/src       (package placed directly in src)
_THIS_FILE = os.path.abspath(__file__)
_WORKSPACE_ROOT = os.path.abspath(os.path.join(_THIS_FILE, *([os.pardir] * 6)))


def _find_stack_src():
    candidates = []
    override = os.environ.get('TACTICAL_UGV_STACK_SRC')
    if override:
        candidates.append(override)
    candidates.append(os.path.join(_WORKSPACE_ROOT, 'tactical_ugv_autonomous_stack', 'src'))
    candidates += sorted(glob.glob(
        os.path.join(_WORKSPACE_ROOT, 'src', '*', 'tactical_ugv_autonomous_stack', 'src')))
    candidates.append(os.path.join(_WORKSPACE_ROOT, 'src', 'tactical_ugv_autonomous_stack', 'src'))

    for candidate in candidates:
        if os.path.isdir(os.path.join(candidate, 'trajectory_planner')):
            return candidate

    raise RuntimeError(
        "bridge_nodes.launch.py could not find the legacy binaries' source tree. Looked for a "
        "'trajectory_planner' directory in: " + ', '.join(f"'{c}'" for c in candidates) +
        f" (workspace root derived from this launch file's own path, '{_THIS_FILE}'). Set "
        "TACTICAL_UGV_STACK_SRC to the tactical_ugv_autonomous_stack/src directory, or adjust "
        "the os.pardir count above if the install layout changed."
    )


_STACK_SRC = _find_stack_src()

# _STACK_SRC always ends in '.../tactical_ugv_autonomous_stack/src' regardless of which
# candidate in _find_stack_src() matched, so its parent is always this package's root --
# used below to locate scripts/path_vs_odom_plotter.py without its own separate search logic.
_PACKAGE_ROOT = os.path.dirname(_STACK_SRC)

_SHARE_DIR = get_package_share_directory('tactical_ugv_autonomous_stack')
_OCTOMAP_PARAMS = os.path.join(_SHARE_DIR, 'config', 'octomap_params.yaml')
_OCTOMAP_RVIZ = os.path.join(_SHARE_DIR, 'config', 'octomap.rviz')


def _make_run_log_dir():
    """Creates <stack_src>/Diagnostic_Logs/runs/<timestamp>/ for this launch and points the
    Diagnostic_Logs/latest symlink at it. The legacy binaries' LOGGERs read the folder from
    UGV_LOG_DIR (falling back to the shared Diagnostic_Logs/ when run by hand), so each launch
    keeps its own logs instead of truncating the previous run's."""
    run_id = datetime.datetime.now().strftime('%Y-%m-%d_%H-%M-%S')
    logs_root = os.path.join(_STACK_SRC, 'Diagnostic_Logs')
    run_dir = os.path.join(logs_root, 'runs', run_id)
    os.makedirs(run_dir, exist_ok=True)

    latest = os.path.join(logs_root, 'latest')
    tmp_link = latest + '.tmp'
    try:
        if os.path.lexists(tmp_link):
            os.remove(tmp_link)
        os.symlink(os.path.join('runs', run_id), tmp_link)
        os.replace(tmp_link, latest)
    except OSError as e:  # convenience link only -- never block a launch over it
        print(f"[bridge_nodes.launch.py] could not update {latest}: {e}")

    # constraint_generation opens its Ellipsoid / Close_Point / RASP logs at the relative path
    # "Diagnostic_Logs/..." from its cwd (constraint_generation/build/), which doesn't exist, so
    # they silently never got written. Point that path at this run's folder (no code change).
    cg_logs = os.path.join(_STACK_SRC, 'constraint_generation', 'build', 'Diagnostic_Logs')
    try:
        if os.path.islink(cg_logs):
            os.remove(cg_logs)
        if not os.path.exists(cg_logs):
            os.symlink(run_dir, cg_logs)
        else:
            print(f"[bridge_nodes.launch.py] {cg_logs} is a real directory; leaving it as is")
    except OSError as e:
        print(f"[bridge_nodes.launch.py] could not link {cg_logs}: {e}")

    print(f"[bridge_nodes.launch.py] Diagnostic logs for this run: {run_dir}")
    return run_id, run_dir

_CHRONO_ROOT = os.environ.get('CHRONO_ROOT', '/home/chrono/chrono-dev')
# The Chrono sim binary: set by the sim Docker image (sim/chrono/), otherwise the one built in a Chrono tree
_SIM_BIN = os.environ.get('CHRONO_SIM_BIN', _CHRONO_ROOT + '/build/bin/demo_ROS_artcar_depth')


def generate_launch_description():
    run_id, run_dir = _make_run_log_dir()
    run_env = {'UGV_LOG_DIR': run_dir, 'UGV_RUN_ID': run_id}

    return LaunchDescription([
        # Odometry that zed_odom_to_legacy_pose turns into /ugv/pose. Defaults to zed_slam's
        # IMU-fused VIO odometry (/odom, start-anchored "odom" frame; zed_slam also publishes the
        # point cloud and map -> odom / map -> zed_camera_link tf). The f1tenth wheel odometry is
        # remapped to /vesc/odom in bringup_launch.py so it doesn't collide with this topic.
        DeclareLaunchArgument('odom_topic', default_value='/odom'),

        # Sim clock for octomap_server and RViz only (the sim's clouds and tf carry /clock stamps).
        # On the real vehicle pass use_sim_time:=false.
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),

        # Point cloud topic octomap_server consumes (default: the ZED wrapper's). For the Chrono
        # demo_ROS_artcar_depth simulation pass cloud_topic:=/pointcloud.
        DeclareLaunchArgument('cloud_topic', default_value='/zed/zed_node/point_cloud/cloud_registered'),

        # Chrono simulation only (demo_ROS_artcar_depth): the demo's tf tree is rooted at "world"
        # (world -> artcar_chassis -> depth_camera), while this stack's config uses "odom". This
        # publishes an identity odom -> world static transform so the two line up without touching
        # octomap_params.yaml or octomap.rviz. The car starts at the world origin, so odom == world.
        DeclareLaunchArgument('chrono_sim', default_value='false'),
        # Chrono sim only: snow:=true drives on deformable snow instead of rigid ground.
        DeclareLaunchArgument('snow', default_value='false', choices=['true', 'false']),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='odom_to_chrono_world',
            arguments=['--frame-id', 'odom', '--child-frame-id', 'world'],
            parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
            condition=IfCondition(LaunchConfiguration('chrono_sim')),
        ),
        # Chrono sim only: converts the demo's /odom/pose + /odom/twist into nav_msgs/Odometry on
        # /odom, and /drive (AckermannDriveStamped) into /input/driver_inputs (DriverInputs). See
        # sim/chrono_sim_adapters.py. Plain `python3 <script>`, like the plotters at the bottom.
        ExecuteProcess(
            cmd=['python3', _PACKAGE_ROOT + '/sim/chrono_sim_adapters.py', '--ros-args',
                 '-p', ['use_sim_time:=', LaunchConfiguration('use_sim_time')]],
            name='chrono_sim_adapters',
            output='screen',
            additional_env=run_env,
            condition=IfCondition(LaunchConfiguration('chrono_sim')),
        ),

        # When true, bypasses the autonomous goal_generation binary and instead drives
        # path_planner from a goal clicked directly in RViz ("2D Goal Pose" tool) 
        DeclareLaunchArgument('manual_goal', default_value='false'),

        # Which path planner produces /ugv/path:
        #   husky_astar -- ROS2 port of the Husky GNC 2D A* (src/path_planner/src/husky_astar_node.cpp),
        #                  reads /ugv/map, /ugv/pose, /ugv/goal directly.
        #   legacy      -- the original UAV-derived 3D LPA* binary behind path_planner_bridge.
        DeclareLaunchArgument('planner', default_value='husky_astar'),

        # Where the vehicle's odom start sits inside the legacy planning grid (metres). Without an
        # offset the start lies exactly on a grid-cell corner at the map's lower x edge, so odom
        # noise flips the path's first waypoint 0.1m behind the car into the boundary ring and
        # fmpc_uncut plans a reverse move. 1.1/0.1 centre the start in cell (6, 1) with ~1m of
        # map behind it. Passed to zed_odom_to_legacy_pose, octomap_to_voxelmap and
        # rviz_goal_to_ugv_goal -- all three must agree.
        DeclareLaunchArgument('grid_origin_offset_x_m', default_value='1.1'),
        DeclareLaunchArgument('grid_origin_offset_y_m', default_value='0.1'),

        # --- Perception: point cloud -> octree -> fixed dense VoxelMap on /ugv/map ---
        # Parameters (config/octomap_params.yaml) are the ones verified against the Gazebo sim with
        # articubot_one's octomap.launch.py: frame_id odom, 0.05m resolution, 5m range, z cropped to
        # 0.02..2.0m to keep the floor out. NOTE: octomap_to_voxelmap samples this octree on its own
        # fixed 0.2m grid (kResolution), so each 0.2m VoxelMap cell reads only the 0.05m leaf at its
        # center -- set resolution back to 0.2 here if the legacy planners need every hit counted.
        Node(
            package='octomap_server',
            executable='octomap_server_node',
            name='octomap_server',
            output='screen',
            parameters=[_OCTOMAP_PARAMS, {'use_sim_time': LaunchConfiguration('use_sim_time')}],
            remappings=[
                # MUST match whatever topic the camera driver publishes its point cloud on.
                ('cloud_in', LaunchConfiguration('cloud_topic')),
            ],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', _OCTOMAP_RVIZ],
            parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
        Node(
            package='tactical_ugv_autonomous_stack',
            executable='octomap_to_voxelmap',
            name='octomap_to_voxelmap',
            output='screen',
            parameters=[{
                'grid_origin_offset_x_m': ParameterValue(LaunchConfiguration('grid_origin_offset_x_m'), value_type=float),
                'grid_origin_offset_y_m': ParameterValue(LaunchConfiguration('grid_origin_offset_y_m'), value_type=float),
            }],
        ),
        Node(
            package='tactical_ugv_autonomous_stack',
            executable='zed_odom_to_legacy_pose',
            name='zed_odom_to_legacy_pose',
            output='screen',
            parameters=[{
                'grid_origin_offset_x_m': ParameterValue(LaunchConfiguration('grid_origin_offset_x_m'), value_type=float),
                'grid_origin_offset_y_m': ParameterValue(LaunchConfiguration('grid_origin_offset_y_m'), value_type=float),
                'odom_topic': LaunchConfiguration('odom_topic'),
            }],
        ),

        # --- Actuation: /ugv/control_sequence -> /drive for the f1tenth stack's ackermann_mux.
        # max_speed_mps is the ONLY speed bound anywhere in this pipeline (the solver has no
        # vx_max constraint). min/max_steering_angle_rad are asymmetric on purpose -- they mirror
        # the real, asymmetric VESC servo range given this vehicle's actual
        # steering_angle_to_servo_gain/offset and servo_min/servo_max (vesc.yaml, f1tenth_ws):
        # inverting that mapping gives delta_f in [-0.26337, 0.31351] rad, not a symmetric
        # ~0.29 rad window. -0.26/0.31 sit just inside those exact bounds so this node's own clamp
        # fires instead of vesc_driver_node's silent downstream clip (see
        # control_sequence_to_ackermann_node.cpp). joy_teleop.yaml's drive-steering_angle
        # scale/offset (f1tenth_ws) is set to map onto this same [-0.26, 0.31] range for the
        # joystick path. Tune max_speed_mps deliberately before running with the physical
        # drivetrain live -- there is no dedicated e-stop on this vehicle, only the joystick
        # deadman override on /teleop. ---
        Node(
            package='tactical_ugv_autonomous_stack',
            executable='control_sequence_to_ackermann',
            name='control_sequence_to_ackermann',
            output='screen',
            parameters=[{
                'control_sequence_topic': '/ugv/control_sequence',
                'drive_topic': '/drive',
                'max_speed_mps': 0.65,
                'min_steering_angle_rad': -0.43,
                'max_steering_angle_rad': 0.43,
                'command_stale_timeout_sec': 0.5,
                'publish_rate_hz': 20.0,
                'command_step_index': 0,
                'plan_dt': 0.1,
                'plan_horizon_steps': 10,
            }],
        ),

        # --- ROS2 bridge nodes (comm_server replacement) ---
        Node(
            package='tactical_ugv_autonomous_stack',
            executable='goal_generation_bridge',
            name='goal_generation_bridge',
            output='screen',
            condition=UnlessCondition(LaunchConfiguration('manual_goal')),
        ),
        # Manual-goal alternative to goal_generation/goal_generation_bridge above -- see the
        # `manual_goal` launch argument's comment near the top of this file.
        Node(
            package='tactical_ugv_autonomous_stack',
            executable='rviz_goal_to_ugv_goal',
            name='rviz_goal_to_ugv_goal',
            output='screen',
            parameters=[{
                'grid_origin_offset_x_m': ParameterValue(LaunchConfiguration('grid_origin_offset_x_m'), value_type=float),
                'grid_origin_offset_y_m': ParameterValue(LaunchConfiguration('grid_origin_offset_y_m'), value_type=float),
            }],
            condition=IfCondition(LaunchConfiguration('manual_goal')),
        ),
        Node(
            package='tactical_ugv_autonomous_stack',
            executable='path_planner_bridge',
            name='path_planner_bridge',
            output='screen',
            condition=LaunchConfigurationEquals('planner', 'legacy'),
        ),
        Node(
            package='tactical_ugv_autonomous_stack',
            executable='husky_astar',
            name='husky_astar',
            output='screen',
            parameters=[{
                'path_order': 'start_first',
                'kappa_b': 0.9,
                'wall_dist': 6.0,
            }],
            condition=LaunchConfigurationEquals('planner', 'husky_astar'),
        ),
        Node(
            package='tactical_ugv_autonomous_stack',
            executable='trajectory_planner_bridge',
            name='trajectory_planner_bridge',
            output='screen',
        ),
        Node(
            package='tactical_ugv_autonomous_stack',
            executable='constraint_generation_bridge',
            name='constraint_generation_bridge',
            output='screen',
            respawn=True,
            respawn_delay=2.0,
        ),

        # --- Legacy planner binaries, each run with cwd set to its own build/ directory so
        # its relative "Parameter_Files/..." reads resolve correctly. ---
        ExecuteProcess(
            cmd=[_SIM_BIN,
                 ['--snow=', LaunchConfiguration('snow')]],
            cwd=os.path.dirname(_SIM_BIN),
            name='Sim_Chrono',
            output='screen',
            additional_env=run_env,
            condition=IfCondition(LaunchConfiguration('chrono_sim')),
        ),
        ExecuteProcess(
            cmd=[_STACK_SRC + '/goal_generation/build/goal_generation'],
            cwd=_STACK_SRC + '/goal_generation/build',
            name='goal_generation',
            output='screen',
            additional_env=run_env,
            condition=UnlessCondition(LaunchConfiguration('manual_goal')),
        ),
        ExecuteProcess(
            cmd=[_STACK_SRC + '/path_planner/build/path_planner'],
            cwd=_STACK_SRC + '/path_planner/build',
            name='path_planner',
            output='screen',
            additional_env=run_env,
            condition=LaunchConfigurationEquals('planner', 'legacy'),
        ),
        ExecuteProcess(
            cmd=[_STACK_SRC + '/trajectory_planner/build/fmpc_uncut'],
            cwd=_STACK_SRC + '/trajectory_planner/build',
            name='fmpc_uncut',
            output='screen',
            additional_env=run_env,
        ),
        ExecuteProcess(
            cmd=[_STACK_SRC + '/constraint_generation/build/constraint_generation'],
            cwd=_STACK_SRC + '/constraint_generation/build',
            name='constraint_generation',
            output='screen',
            additional_env=run_env,
            # See the matching respawn note on constraint_generation_bridge above.
            respawn=True,
            respawn_delay=2.0,
        ),

        # --- Records /ugv/pose vs /ugv/path for the lifetime of this launch and saves a
        # timestamped actual-vs-planned PNG to path_plots/ on Ctrl+C (see
        # scripts/path_vs_odom_plotter.py -- it relies on ros2 launch delivering SIGINT to this
        # process the same as every other managed node here, so no separate exit-detection is
        # needed). Plain `python3 <script>` rather than a registered ROS executable, matching
        # how the legacy planner binaries above are run directly from source/build rather than
        # through colcon's install step. ---
        ExecuteProcess(
            cmd=['python3', _PACKAGE_ROOT + '/scripts/path_vs_odom_plotter.py'],
            name='path_vs_odom_plotter',
            output='screen',
            # PYTHONNOUSERSITE: ~/.local NumPy 2.x (needed by pyzed) breaks the apt matplotlib.
            additional_env={**run_env, 'PYTHONNOUSERSITE': '1'},
        ),

        # --- Records every MPC plan on /ugv/trajectory (all segments) and saves a timestamped
        # spatial plot, coloured by time, to mpc_plots/ on Ctrl+C (see scripts/mpc_plotter.py).
        # Same run/exit contract as path_vs_odom_plotter above. ---
        ExecuteProcess(
            cmd=['python3', _PACKAGE_ROOT + '/scripts/mpc_plotter.py'],
            name='mpc_plotter',
            output='screen',
            # PYTHONNOUSERSITE: ~/.local NumPy 2.x (needed by pyzed) breaks the apt matplotlib.
            additional_env={**run_env, 'PYTHONNOUSERSITE': '1'},
        ),
    ])
