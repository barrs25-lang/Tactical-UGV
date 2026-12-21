# Long AI-written comments: review checklist

Generated 2026-12-02. One checkbox per long comment written by AI (or AI-assisted) in the project sources, with a link to its exact lines. **96 instances in 36 files**, plus 3 outside the repo.

## How this list was made

- **Long** = a run of consecutive comment lines (`//`, `#`, or `/* */`) that is at least 4 lines or 280 characters of prose, or a single trailing comment of 140+ characters. Commented-out code and the original "File Decscription" file headers are skipped.
- **AI-written** = at least one line of the block comes from a commit after Julius's original code, or is uncommitted. `git blame -w -M -C -C -C` traces moved/copied lines back to their origin, so comments that came in with Julius's original codebase (`faf5d07`, `e0e9adc`, `cb13e98`) or the wholesale package imports (`9b7de57` auxiliary packages, `7f45a6c` constraints package) are excluded.
- **Excluded directories**: vendored third-party code (Eigen, SDPA, LAPACK), build outputs, logs and plots.
- Each entry shows where the text came from: a commit hash and date, *uncommitted*, or *untracked file*. Some blocks mix original lines with AI-added lines; they are listed because at least part was AI-written.
- Links open the file at that line range in VS Code. Line numbers shift as you edit, so within a file it is easiest to work **bottom-up** (later edits don't shift earlier line numbers). Ask Claude to regenerate this list after editing.

## In the repo

### `CMakeLists.txt` (6)

- [] [CMakeLists.txt:38-41](tactical_ugv_autonomous_stack/CMakeLists.txt#L38-L41) — 4 lines, commit 7080976 (2026-08-31)  
  _Shared bridge-node implementation (comm_server replacement logic), used by all three per-package node executab_
- [] [CMakeLists.txt:53-56](tactical_ugv_autonomous_stack/CMakeLists.txt#L53-L56) — 4 lines, commit 7080976 (2026-08-31)  
  _One node executable per legacy package, built from that package's own src/ directory (the legacy binaries them_
- [] [CMakeLists.txt:73-78](tactical_ugv_autonomous_stack/CMakeLists.txt#L73-L78) — 6 lines, commit 2c37b44 (2026-09-07)  
  _Translator node: deserializes octomap_server's octomap_binary output and republishes it as a VoxelMap on /ugv/_
- [] [CMakeLists.txt:100-104](tactical_ugv_autonomous_stack/CMakeLists.txt#L100-L104) — 5 lines, commit 257d72e (2026-09-12)  
  _Translator node: converts fmpc_uncut's planned control sequence on /ugv/control_sequence ((vx, delta_f)) into _
- [] [CMakeLists.txt:113-117](tactical_ugv_autonomous_stack/CMakeLists.txt#L113-L117) — 5 lines, uncommitted  
  _Translator node: republishes RViz's "2D Goal Pose" tool output (PoseStamped on /goal_pose) as PointStamped on _
- [] [CMakeLists.txt:124-127](tactical_ugv_autonomous_stack/CMakeLists.txt#L124-L127) — 4 lines, uncommitted  
  _ROS2 port of the Husky GNC stack's 2D A* (Husky_tactical_gnc gnc_p3/src/astar.cpp). Replaces the legacy path_p_

### `config/voxel_map_test.yaml` (1)

- [] [voxel_map_test.yaml:1-14](tactical_ugv_autonomous_stack/config/voxel_map_test.yaml#L1-L14) — 14 lines, commit 1927860 (2026-08-31)  
  _Standalone test publisher payload for /ugv/map (tactical_ugv_autonomous_stack/msg/VoxelMap). Encodes a bounded_

### `include/tactical_ugv_autonomous_stack/latest_message_box.hpp` (1)

- [] [latest_message_box.hpp:11-14](tactical_ugv_autonomous_stack/include/tactical_ugv_autonomous_stack/latest_message_box.hpp#L11-L14) — 4 lines, commit 7080976 (2026-08-31)  
  _Thread-safe single-slot mailbox: a ROS2 subscription callback (on the executor thread) calls set(); a socket-s_

### `include/tactical_ugv_autonomous_stack/legacy_bridge_node.hpp` (1)

- [] [legacy_bridge_node.hpp:4-20](tactical_ugv_autonomous_stack/include/tactical_ugv_autonomous_stack/legacy_bridge_node.hpp#L4-L20) — 17 lines, commit 7080976 (2026-08-31)  
  _LegacyBridgeNode replaces comm_server for exactly one legacy client (goal_generation, path_planner, or traject_

### `include/tactical_ugv_autonomous_stack/legacy_csv_codec.hpp` (1)

- [] [legacy_csv_codec.hpp:4-11](tactical_ugv_autonomous_stack/include/tactical_ugv_autonomous_stack/legacy_csv_codec.hpp#L4-L11) — 8 lines, commit 7080976 (2026-08-31)  
  _Encode/decode helpers for the legacy comm_server "TAG,v0,v1,...,vN!" wire framing used by the pose/goal/path/c_

### `include/tactical_ugv_autonomous_stack/legacy_socket_server.hpp` (1)

- [] [legacy_socket_server.hpp:4-10](tactical_ugv_autonomous_stack/include/tactical_ugv_autonomous_stack/legacy_socket_server.hpp#L4-L10) — 7 lines, commit 7080976 (2026-08-31)  
  _Minimal blocking TCP "server" socket that is wire-compatible with the SOCKET::init() client-connect logic in t_

### `include/tactical_ugv_autonomous_stack/socket_params.hpp` (1)

- [] [socket_params.hpp:4-21](tactical_ugv_autonomous_stack/include/tactical_ugv_autonomous_stack/socket_params.hpp#L4-L21) — 18 lines, commit 7080976 (2026-08-31)  
  _Parses the same socket_parameters_<package>.txt file format the legacy CLIENT/SERVER classes read (trajectory__

### `launch/bridge_nodes.launch.py` (8)

- [] [bridge_nodes.launch.py:65-73](tactical_ugv_autonomous_stack/launch/bridge_nodes.launch.py#L65-L73) — 9 lines, commit 38837b1 (2026-09-02), 7776601 (2026-10-03)  
  _This file installs to <workspace>/install/tactical_ugv_autonomous_stack/share/ tactical_ugv_autonomous_stack/l_
- [] [bridge_nodes.launch.py:125-131](tactical_ugv_autonomous_stack/launch/bridge_nodes.launch.py#L125-L131) — 7 lines, uncommitted  
  _When true, bypasses the autonomous goal_generation binary and instead drives path_planner from a goal clicked _
- [] [bridge_nodes.launch.py:134-137](tactical_ugv_autonomous_stack/launch/bridge_nodes.launch.py#L134-L137) — 4 lines, uncommitted  
  _Which path planner produces /ugv/path: husky_astar -- ROS2 port of the Husky GNC 2D A* (src/path_planner/src/h_
- [] [bridge_nodes.launch.py:140-145](tactical_ugv_autonomous_stack/launch/bridge_nodes.launch.py#L140-L145) — 6 lines, uncommitted  
  _Where the vehicle's odom start sits inside the legacy planning grid (metres). Without an offset the start lies_
- [] [bridge_nodes.launch.py:149-154](tactical_ugv_autonomous_stack/launch/bridge_nodes.launch.py#L149-L154) — 6 lines, commit 2c37b44 (2026-09-07), 7776601 (2026-10-03)  
  _--- Perception: point cloud -> octree -> fixed dense VoxelMap on /ugv/map --- Parameters (config/octomap_param_
- [] [bridge_nodes.launch.py:196-208](tactical_ugv_autonomous_stack/launch/bridge_nodes.launch.py#L196-L208) — 13 lines, commit 257d72e (2026-09-12) + uncommitted  
  _--- Actuation: /ugv/control_sequence -> /drive for the f1tenth stack's ackermann_mux. max_speed_mps is the ONL_
- [] [bridge_nodes.launch.py:283-288](tactical_ugv_autonomous_stack/launch/bridge_nodes.launch.py#L283-L288) — 6 lines, uncommitted  
  _constraint_generation (below) has an occasional, not-yet-root-caused crash shortly after startup (timing-sensi_
- [] [bridge_nodes.launch.py:325-331](tactical_ugv_autonomous_stack/launch/bridge_nodes.launch.py#L325-L331) — 7 lines, uncommitted  
  _--- Records /ugv/pose vs /ugv/path for the lifetime of this launch and saves a timestamped actual-vs-planned P_

### `msg/ControlSequence.msg` (1)

- [] [ControlSequence.msg:1-12](tactical_ugv_autonomous_stack/msg/ControlSequence.msg#L1-L12) — 12 lines, commit 7080976 (2026-08-31), 257d72e (2026-09-12)  
  _The planned control sequence (vx, delta_f) (body-frame forward speed in m/s, front steering angle in rad) sent_

### `msg/VoxelMap.msg` (1)

- [] [VoxelMap.msg:1-6](tactical_ugv_autonomous_stack/msg/VoxelMap.msg#L1-L6) — 6 lines, commit 7080976 (2026-08-31)  
  _Mirrors the raw binary voxel-grid blob exchanged over the legacy comm_server "map" socket: a flat char(300000)_

### `src/comm_server/src/client/include/my_client.h` (1)

- [] [my_client.h:31-48](tactical_ugv_autonomous_stack/src/comm_server/src/client/include/my_client.h#L31-L48) — 18 lines, commit 7080976 (2026-08-31)  
  _The first 12 sockets are ordered as such: // map from server					   // map to server					   // pose from serve_

### `src/comm_server/src/client/include/my_socket.h` (3)

- [] [my_socket.h:22-25](tactical_ugv_autonomous_stack/src/comm_server/src/client/include/my_socket.h#L22-L25) — 4 lines, uncommitted  
  _Diagnostic: appends a single line to a fixed, process-agnostic file so the connect/handshake sequence of every_
- [] [my_socket.h:114-118](tactical_ugv_autonomous_stack/src/comm_server/src/client/include/my_socket.h#L114-L118) — 5 lines, uncommitted  
  _MSG_NOSIGNAL: this handshake send fires right after connect() succeeds, racing the bridge's own accept()/start_
- [] [my_socket.h:201-206](tactical_ugv_autonomous_stack/src/comm_server/src/client/include/my_socket.h#L201-L206) — 6 lines, uncommitted  
  _A failed connect() returns immediately (ECONNREFUSED when nothing is listening yet), so without a delay this r_

### `src/constraint_generation/src/constraint/constraint.cpp` (9)

- [] [constraint.cpp:55-58](tactical_ugv_autonomous_stack/src/constraint_generation/src/constraint/constraint.cpp#L55-L58) — 4 lines, uncommitted  
  _Diagnostic: quit_handler calls exit(0) for every signal it catches (SIGINT, SIGPIPE, SIGSEGV, SIGTERM), so ROS_
- [] [constraint.cpp:398-401](tactical_ugv_autonomous_stack/src/constraint_generation/src/constraint/constraint.cpp#L398-L401) — 4 lines, uncommitted  
  _While loop to ensure the program does not exit -- all real work happens in the flightstack-interface/collision_
- [] [constraint.cpp:848-854](tactical_ugv_autonomous_stack/src/constraint_generation/src/constraint/constraint.cpp#L848-L854) — 7 lines, uncommitted  
  _Distance-from-center filter (same locality bound and rationale as the one added to determineCenters(): a real-_
- [] [constraint.cpp:1026-1030](tactical_ugv_autonomous_stack/src/constraint_generation/src/constraint/constraint.cpp#L1026-L1030) — 5 lines, uncommitted  
  _Distance-from-center filter: same locality bound as quadraticDiscrimination() and determineCenters() -- this e_
- [] [constraint.cpp:1934-1938](tactical_ugv_autonomous_stack/src/constraint_generation/src/constraint/constraint.cpp#L1934-L1938) — 5 lines, uncommitted  
  _omegaStar/betaBar hardcoded here (not from the shared _SDPA_params array) because Constraint_params.txt's own _
- [] [constraint.cpp:2016-2024](tactical_ugv_autonomous_stack/src/constraint_generation/src/constraint/constraint.cpp#L2016-L2024) — 9 lines, uncommitted  
  _Distance-from-xC filter: this loop previously had no locality bound at all, so determineCenters() was handing _
- [] [constraint.cpp:2098-2101](tactical_ugv_autonomous_stack/src/constraint_generation/src/constraint/constraint.cpp#L2098-L2101) — 4 lines, uncommitted  
  _--- SDP solve-result instrumentation: capture SDPA's own phase/iteration/objective programmatically (rather th_
- [] [constraint.cpp:2370-2380](tactical_ugv_autonomous_stack/src/constraint_generation/src/constraint/constraint.cpp#L2370-L2380) — 11 lines, uncommitted  
  _Only parse pose_recv_buffer once something actually arrived this cycle. With a non-blocking recv() on a TCP st_
- [] [constraint.cpp:2644-2648](tactical_ugv_autonomous_stack/src/constraint_generation/src/constraint/constraint.cpp#L2644-L2648) — 5 lines, uncommitted  
  _Non-blocking map recv() (see process_receiving call above) means this loop no longer blocks waiting for data, _

### `src/goal_generation/src/goal_generation/goal_generation.cpp` (3)

- [] [goal_generation.cpp:732-735](tactical_ugv_autonomous_stack/src/goal_generation/src/goal_generation/goal_generation.cpp#L732-L735) — 4 lines, commit 257d72e (2026-09-12)  
  _Sleep until the next of the three timers above is due, instead of spinning the CPU re-checking high_resolution_
- [] [goal_generation.cpp:769-773](tactical_ugv_autonomous_stack/src/goal_generation/src/goal_generation/goal_generation.cpp#L769-L773) — 5 lines, uncommitted  
  _Non-blocking map recv() (see process_receiving call above) means this loop no longer blocks waiting for data, _
- [] [goal_generation.cpp:1112-1116](tactical_ugv_autonomous_stack/src/goal_generation/src/goal_generation/goal_generation.cpp#L1112-L1116) — 5 lines, commit 257d72e (2026-09-12)  
  _If we have run off the end of the file without finding the marker, this parameter is missing from System_param_

### `src/goal_generation/src/goal_generation_bridge_node.cpp` (1)

- [] [goal_generation_bridge_node.cpp:1-5](tactical_ugv_autonomous_stack/src/goal_generation/src/goal_generation_bridge_node.cpp#L1-L5) — 5 lines, commit 7080976 (2026-08-31)  
  _Replaces comm_server for the legacy goal_generation binary: exposes its map/pose inputs and goal output as ROS_

### `src/legacy_bridge_node.cpp` (3)

- [] [legacy_bridge_node.cpp:13-18](tactical_ugv_autonomous_stack/src/legacy_bridge_node.cpp#L13-L18) — 6 lines, commit 7080976 (2026-08-31)  
  _Legacy fixed buffer sizes -- both the legacy CLIENT and the original comm_server hardcode these exact sizes on_
- [] [legacy_bridge_node.cpp:52-55](tactical_ugv_autonomous_stack/src/legacy_bridge_node.cpp#L52-L55) — 4 lines, commit 7080976 (2026-08-31)  
  _The "*_to_server" threads may be blocked inside a blocking accept()/recv() syscall with no portable, low-effor_
- [] [legacy_bridge_node.cpp:468-471](tactical_ugv_autonomous_stack/src/legacy_bridge_node.cpp#L468-L471) — 4 lines, commit 7776601 (2026-10-03)  
  _LPA* builds its cells from (pose(1), pose(0)) (LPAstar.cpp xstart/ystart) and writes the path out in that cell_

### `src/path_planner/src/LPAstar/LPAstar.cpp` (4)

- [] [LPAstar.cpp:1857-1864](tactical_ugv_autonomous_stack/src/path_planner/src/LPAstar/LPAstar.cpp#L1857-L1864) — 8 lines, commit 257d72e (2026-09-12)  
  _Always link the 6 axis-aligned directions if the target voxel itself is free. These moves can never "cut a cor_
- [] [LPAstar.cpp:3184-3187](tactical_ugv_autonomous_stack/src/path_planner/src/LPAstar/LPAstar.cpp#L3184-L3187) — 4 lines, uncommitted  
  _Only log on a state change (entering/leaving the clamped condition), not on every pose update (~pose_freq Hz) _
- [] [LPAstar.cpp:3430-3437](tactical_ugv_autonomous_stack/src/path_planner/src/LPAstar/LPAstar.cpp#L3430-L3437) — 8 lines, uncommitted  
  _counter > 0 above already confirms a real goal was parsed, so this used to additionally reject the goal whenev_
- [] [LPAstar.cpp:3565-3569](tactical_ugv_autonomous_stack/src/path_planner/src/LPAstar/LPAstar.cpp#L3565-L3569) — 5 lines, uncommitted  
  _Non-blocking map recv() (see process_receiving call above) means this loop no longer blocks waiting for data, _

### `src/path_planner/src/husky_astar_node.cpp` (1)

- [] [husky_astar_node.cpp:1-33](tactical_ugv_autonomous_stack/src/path_planner/src/husky_astar_node.cpp#L1-L33) — 33 lines, untracked file  
  _ROS2 port of the Husky GNC stack's 2D A* path planner (Husky_tactical_gnc, gnc_p3/src/astar.cpp), used in plac_

### `src/path_planner/src/path_planner_bridge_node.cpp` (1)

- [] [path_planner_bridge_node.cpp:1-5](tactical_ugv_autonomous_stack/src/path_planner/src/path_planner_bridge_node.cpp#L1-L5) — 5 lines, commit 7080976 (2026-08-31)  
  _Replaces comm_server for the legacy path_planner binary: exposes its map/pose/goal inputs and path output as R_

### `src/perception/control_sequence_to_ackermann_node.cpp` (2)

- [] [control_sequence_to_ackermann_node.cpp:1-38](tactical_ugv_autonomous_stack/src/perception/control_sequence_to_ackermann_node.cpp#L1-L38) — 38 lines, commit 2da27e1 (2026-09-12) + uncommitted  
  _Translates fmpc_uncut's planned control sequence (/ugv/control_sequence, (vx, delta_f) per horizon step -- see_
- [] [control_sequence_to_ackermann_node.cpp:143-147](tactical_ugv_autonomous_stack/src/perception/control_sequence_to_ackermann_node.cpp#L143-L147) — 5 lines, uncommitted  
  _Play the plan over time: step k advances every plan_dt since the plan arrived, starting at command_step_index,_

### `src/perception/octomap_to_voxelmap_node.cpp` (2)

- [] [octomap_to_voxelmap_node.cpp:1-32](tactical_ugv_autonomous_stack/src/perception/octomap_to_voxelmap_node.cpp#L1-L32) — 32 lines, commit 2c37b44 (2026-09-07), 2da27e1 (2026-09-12), 7776601 (2026-10-03)  
  _Translates octomap_server's octomap_binary output into the fixed dense VoxelMap layout the legacy planner bina_
- [] [octomap_to_voxelmap_node.cpp:144-159](tactical_ugv_autonomous_stack/src/perception/octomap_to_voxelmap_node.cpp#L144-L159) — 16 lines, uncommitted  
  _i/k (horizontal) sample points are offset back by one full cell -- see the matching +kResolution shift in zed__

### `src/perception/rviz_goal_to_ugv_goal_node.cpp` (2)

- [] [rviz_goal_to_ugv_goal_node.cpp:1-12](tactical_ugv_autonomous_stack/src/perception/rviz_goal_to_ugv_goal_node.cpp#L1-L12) — 12 lines, untracked file  
  _Lets a user click a goal directly in RViz instead of relying on the autonomous goal_generation binary. Subscri_
- [] [rviz_goal_to_ugv_goal_node.cpp:72-76](tactical_ugv_autonomous_stack/src/perception/rviz_goal_to_ugv_goal_node.cpp#L72-L76) — 5 lines, untracked file  
  _The legacy planning grid only spans (0, 100*res) on both horizontal axes in the shifted grid frame (the start _

### `src/perception/zed_odom_to_legacy_pose_node.cpp` (3)

- [] [zed_odom_to_legacy_pose_node.cpp:1-23](tactical_ugv_autonomous_stack/src/perception/zed_odom_to_legacy_pose_node.cpp#L1-L23) — 23 lines, commit 2da27e1 (2026-09-12)  
  _Translates the ZED wrapper's odometry into the LegacyPose the four legacy-bridge nodes expect on /ugv/pose (se_
- [] [zed_odom_to_legacy_pose_node.cpp:71-94](tactical_ugv_autonomous_stack/src/perception/zed_odom_to_legacy_pose_node.cpp#L71-L94) — 24 lines, uncommitted  
  _y/z get a +0.2m (one legacy MAP_RESOLUTION cell, see path_planner/include/LPAstar.h) offset here, matching the_
- [] [zed_odom_to_legacy_pose_node.cpp:127-130](tactical_ugv_autonomous_stack/src/perception/zed_odom_to_legacy_pose_node.cpp#L127-L130) — 4 lines, uncommitted  
  _Heading sanity check: a car's heading follows its direction of travel, so while moving (> 0.3 m/s) psi should _

### `src/trajectory_planner/build/Parameter_Files/MPC_params.txt` (3)

- [] [MPC_params.txt:1-11](tactical_ugv_autonomous_stack/src/trajectory_planner/build/Parameter_Files/MPC_params.txt#L1-L11) — 11 lines, uncommitted  
  _Parameter File for Eigen-FMPC Note: comment lines MUST begin with "//" Note: values in matrices MUST be separa_
- [] [MPC_params.txt:97-102](tactical_ugv_autonomous_stack/src/trajectory_planner/build/Parameter_Files/MPC_params.txt#L97-L102) — 6 lines, commit 7080976 (2026-08-31) + uncommitted  
  _Cruise-speed schedule (desired_speed() in f_mpc_trajectory.cpp), from clearance d between the segment goal and_
- [] [MPC_params.txt:146-149](tactical_ugv_autonomous_stack/src/trajectory_planner/build/Parameter_Files/MPC_params.txt#L146-L149) — 4 lines, uncommitted  
  _end_direction_blend: paper mu_18 (Eq. 3.47b), in (0,1). Direction of the end-of-segment velocity at the stride_

### `src/trajectory_planner/build/Parameter_Files/System_params.txt` (2)

- [] [System_params.txt:1-7](tactical_ugv_autonomous_stack/src/trajectory_planner/build/Parameter_Files/System_params.txt#L1-L7) — 7 lines, commit 7080976 (2026-08-31)  
  _Parameter File for Eigen-FMPC Model System Note: comment lines MUST begin with "//" Note: values in matrices M_
- [] [System_params.txt:110-114](tactical_ugv_autonomous_stack/src/trajectory_planner/build/Parameter_Files/System_params.txt#L110-L114) — 5 lines, commit 257d72e (2026-09-12)  
  _Half of camera horizontal FOV (degrees) -- used by goal_generation to gate whether a goal is within the vehicl_

### `src/trajectory_planner/include/f_mpc_uncut.h` (1)

- [] [f_mpc_uncut.h:102-105](tactical_ugv_autonomous_stack/src/trajectory_planner/include/f_mpc_uncut.h#L102-L105) — 4 lines, commit 7080976 (2026-08-31)  
  _Current and previous 3D position (x,y,z), tracked independently of the planar QP state chi = (x,y,xdot,ydot) (_

### `src/trajectory_planner/include/structures.h` (4)

- [] [structures.h:40](tactical_ugv_autonomous_stack/src/trajectory_planner/include/structures.h#L40) — trailing comment, commit 7080976 (2026-08-31)  
  _F matrix for hard constraints on position/velocity and collision avoidance (dynamic x n) (think of each row in…_
- [] [structures.h:41](tactical_ugv_autonomous_stack/src/trajectory_planner/include/structures.h#L41) — trailing comment, commit 7080976 (2026-08-31)  
  _f vector for hard constraints on position/velocity and collision avoidance (think of this as the offset for th…_
- [] [structures.h:52](tactical_ugv_autonomous_stack/src/trajectory_planner/include/structures.h#L52) — trailing comment, commit 7080976 (2026-08-31)  
  _F matrix for soft constraints on position/velocity and collision avoidance (dynamic x n) (think of each row in…_
- [] [structures.h:53](tactical_ugv_autonomous_stack/src/trajectory_planner/include/structures.h#L53) — trailing comment, commit 7080976 (2026-08-31)  
  _f vector for soft constraints on position/velocity and collision avoidance (think of this as the offset for th…_

### `src/trajectory_planner/src/f_mpc_uncut/dnudz.cpp` (1)

- [] [dnudz.cpp:52](tactical_ugv_autonomous_stack/src/trajectory_planner/src/f_mpc_uncut/dnudz.cpp#L52) — trailing comment, uncommitted  
  _this is the Hessian of the cost function which includes the log-barrier function and KS function (only the blo…_

### `src/trajectory_planner/src/f_mpc_uncut/f_mpc_communication.cpp` (2)

- [] [f_mpc_communication.cpp:419-423](tactical_ugv_autonomous_stack/src/trajectory_planner/src/f_mpc_uncut/f_mpc_communication.cpp#L419-L423) — 5 lines, uncommitted  
  _localPath is owned by the planner thread, which copies plannedPath into it under path_lock at the start of eac_
- [] [f_mpc_communication.cpp:694-700](tactical_ugv_autonomous_stack/src/trajectory_planner/src/f_mpc_uncut/f_mpc_communication.cpp#L694-L700) — 7 lines, uncommitted  
  _Non-blocking recv() on every channel above means this loop no longer blocks waiting for data, so without a yie_

### `src/trajectory_planner/src/f_mpc_uncut/f_mpc_feedback_linearization.cpp` (7)

- [] [f_mpc_feedback_linearization.cpp:19-24](tactical_ugv_autonomous_stack/src/trajectory_planner/src/f_mpc_uncut/f_mpc_feedback_linearization.cpp#L19-L24) — 6 lines, commit 7080976 (2026-08-31)  
  _Member function of F_MPC_UNCUT object get_Ginv_pos_k: computes the inverse decoupling matrix G_pos^{-1}(psi) (_
- [] [f_mpc_feedback_linearization.cpp:45-51](tactical_ugv_autonomous_stack/src/trajectory_planner/src/f_mpc_uncut/f_mpc_feedback_linearization.cpp#L45-L51) — 7 lines, commit 7080976 (2026-08-31)  
  _Member function of F_MPC_UNCUT object get_f_pos_k: computes the non-linear drift vector f_pos(chi, psi, dpsi) _
- [] [f_mpc_feedback_linearization.cpp:81-88](tactical_ugv_autonomous_stack/src/trajectory_planner/src/f_mpc_uncut/f_mpc_feedback_linearization.cpp#L81-L88) — 8 lines, commit 7080976 (2026-08-31)  
  _Member function of F_MPC_UNCUT object compute_force_steering_for_lambda_k_and_g_barrier: computes the physical_
- [] [f_mpc_feedback_linearization.cpp:97-101](tactical_ugv_autonomous_stack/src/trajectory_planner/src/f_mpc_uncut/f_mpc_feedback_linearization.cpp#L97-L101) — 5 lines, uncommitted  
  _Yaw rate is still treated as a measured/exogenous quantity in f_pos(.). Heading psi, however, is propagated al_
- [] [f_mpc_feedback_linearization.cpp:125-128](tactical_ugv_autonomous_stack/src/trajectory_planner/src/f_mpc_uncut/f_mpc_feedback_linearization.cpp#L125-L128) — 4 lines, uncommitted  
  _Target linear accelerations. eig_A/eig_B are the DISCRETE-time double-integrator matrices, so eig_A*chi + eig__
- [] [f_mpc_feedback_linearization.cpp:164-167](tactical_ugv_autonomous_stack/src/trajectory_planner/src/f_mpc_uncut/f_mpc_feedback_linearization.cpp#L164-L167) — 4 lines, uncommitted  
  _Low speed: the tire-slip model (placeholder cornering stiffness, vx regularized to vx_regularization_eps) turn_
- [] [f_mpc_feedback_linearization.cpp:182-185](tactical_ugv_autonomous_stack/src/trajectory_planner/src/f_mpc_uncut/f_mpc_feedback_linearization.cpp#L182-L185) — 4 lines, commit 257d72e (2026-09-12)  
  _Repurpose the previously-unused v_k member (already sized 2 x T, never written to anywhere else in the codebas_

### `src/trajectory_planner/src/f_mpc_uncut/f_mpc_model.cpp` (1)

- [] [f_mpc_model.cpp:653-656](tactical_ugv_autonomous_stack/src/trajectory_planner/src/f_mpc_uncut/f_mpc_model.cpp#L653-L656) — 4 lines, uncommitted  
  _a_brake (optional, appended later): deceleration used to ramp the goal velocity reference to zero at the final_

### `src/trajectory_planner/src/f_mpc_uncut/f_mpc_solver.cpp` (7)

- [] [f_mpc_solver.cpp:108-114](tactical_ugv_autonomous_stack/src/trajectory_planner/src/f_mpc_uncut/f_mpc_solver.cpp#L108-L114) — 7 lines, uncommitted  
  _Terminal (Mayer) weight starts undiscounted every update; update_and_discount_weighting_matrices applies the s_
- [] [f_mpc_solver.cpp:202-205](tactical_ugv_autonomous_stack/src/trajectory_planner/src/f_mpc_uncut/f_mpc_solver.cpp#L202-L205) — 4 lines, commit 7776601 (2026-10-03)  
  _Member function of F_MPC_UNCUT object update_and_discount_weighting_matrices: updates the tilde_R matrix in th_
- [] [f_mpc_solver.cpp:267-270](tactical_ugv_autonomous_stack/src/trajectory_planner/src/f_mpc_uncut/f_mpc_solver.cpp#L267-L270) — 4 lines, uncommitted  
  _If the goal stride does not exceed the length of the path Corridor along the segment: from the segment's start_
- [] [f_mpc_solver.cpp:385-387](tactical_ugv_autonomous_stack/src/trajectory_planner/src/f_mpc_uncut/f_mpc_solver.cpp#L385-L387) — 3 lines, uncommitted  
  _Hard per-axis speed bound /xdot/,/ydot/ <= v_cap on the (otherwise big-M) velocity rows of the boundary condit_
- [] [f_mpc_solver.cpp:638-640](tactical_ugv_autonomous_stack/src/trajectory_planner/src/f_mpc_uncut/f_mpc_solver.cpp#L638-L640) — 3 lines, uncommitted  
  _Centre of the step-0 position soft box (+-bc_epsilon): the position the dynamics actually predict for step 0, _
- [] [f_mpc_solver.cpp:1011-1014](tactical_ugv_autonomous_stack/src/trajectory_planner/src/f_mpc_uncut/f_mpc_solver.cpp#L1011-L1014) — 4 lines, uncommitted  
  _Diagnostic: remembers the most recently observed hard-constraint violation (state or control) across passes of_
- [] [f_mpc_solver.cpp:1178-1189](tactical_ugv_autonomous_stack/src/trajectory_planner/src/f_mpc_uncut/f_mpc_solver.cpp#L1178-L1189) — 12 lines, commit 257d72e (2026-09-12)  
  _NOTE: this block used to divide s by mpc_params.beta here, on the claim that "the preceding loop multiplies s _

### `src/trajectory_planner/src/f_mpc_uncut/f_mpc_trajectory.cpp` (8)

- [] [f_mpc_trajectory.cpp:213-223](tactical_ugv_autonomous_stack/src/trajectory_planner/src/f_mpc_uncut/f_mpc_trajectory.cpp#L213-L223) — 11 lines, uncommitted  
  _Member function of F_MPC_UNCUT set_goal_velocity_reference: sets the velocity part of bomt.X_goal for the curr_
- [] [f_mpc_trajectory.cpp:328-332](tactical_ugv_autonomous_stack/src/trajectory_planner/src/f_mpc_uncut/f_mpc_trajectory.cpp#L328-L332) — 5 lines, uncommitted  
  _Member function of F_MPC_UNCUT log_plan_episode: one EPISODE record per planning episode in Dgnstc_TRAJECTORY__
- [] [f_mpc_trajectory.cpp:353-358](tactical_ugv_autonomous_stack/src/trajectory_planner/src/f_mpc_uncut/f_mpc_trajectory.cpp#L353-L358) — 6 lines, uncommitted  
  _Member function of F_MPC_UNCUT log_plan_attempt: one ATTEMPT record per fmpcsolve call: segment, goal index/po_
- [] [f_mpc_trajectory.cpp:572-578](tactical_ugv_autonomous_stack/src/trajectory_planner/src/f_mpc_uncut/f_mpc_trajectory.cpp#L572-L578) — 7 lines, uncommitted  
  _Skip leading waypoints that are close to AND behind the vehicle. The path's first waypoint is the centre of th_
- [] [f_mpc_trajectory.cpp:608-612](tactical_ugv_autonomous_stack/src/trajectory_planner/src/f_mpc_uncut/f_mpc_trajectory.cpp#L608-L612) — 5 lines, uncommitted  
  _Search for the first point of the a* output that's one stride away from the current position Also, find the cl_
- [] [f_mpc_trajectory.cpp:1311-1314](tactical_ugv_autonomous_stack/src/trajectory_planner/src/f_mpc_uncut/f_mpc_trajectory.cpp#L1311-L1314) — 4 lines, uncommitted  
  _Always rebuild segment 0's weights and stage target for the new episode. Previously this only ran while !first_
- [] [f_mpc_trajectory.cpp:1673-1676](tactical_ugv_autonomous_stack/src/trajectory_planner/src/f_mpc_uncut/f_mpc_trajectory.cpp#L1673-L1676) — 4 lines, commit 257d72e (2026-09-12)  
  _full_policy carries what actually gets published on /ugv/control_sequence. v_k (populated just above by comput_
- [] [f_mpc_trajectory.cpp:1815-1819](tactical_ugv_autonomous_stack/src/trajectory_planner/src/f_mpc_uncut/f_mpc_trajectory.cpp#L1815-L1819) — 5 lines, uncommitted  
  _Re-acquire trajectory_lock for the rest of this plan's bookkeeping/logging below -- unlike the segment loop ab_

### `src/trajectory_planner/src/f_mpc_uncut/gfgphp.cpp` (1)

- [] [gfgphp.cpp:200](tactical_ugv_autonomous_stack/src/trajectory_planner/src/f_mpc_uncut/gfgphp.cpp#L200) — trailing comment, uncommitted  
  _corresponds to e_i+ in eq19 of Richards. Bound of the same (row, step) as FxtildeX.data()(j); previously data(…_

### `src/trajectory_planner/src/f_mpc_uncut/rdrp.cpp` (1)

- [] [rdrp.cpp:37-39](tactical_ugv_autonomous_stack/src/trajectory_planner/src/f_mpc_uncut/rdrp.cpp#L37-L39) — 3 lines, uncommitted  
  _Dynamics start from the segment's own initial state (X_start): the vehicle for segment 0, the previous segment_

### `src/trajectory_planner/src/trajectory_planner_bridge_node.cpp` (1)

- [] [trajectory_planner_bridge_node.cpp:1-5](tactical_ugv_autonomous_stack/src/trajectory_planner/src/trajectory_planner_bridge_node.cpp#L1-L5) — 5 lines, commit 7080976 (2026-08-31)  
  _Replaces comm_server for the legacy trajectory_planner binary: exposes its map/pose/path/ constraints inputs a_

## Outside the repo (written this session)

These are not under `Tactical-UGV/`, so the links use absolute paths.

- [] [record_run.sh:2-24](/home/orin/record_run.sh#L2-L24) — 23 lines, file header (usage, outputs, replay steps)  
  _record_run.sh -- record a Tactical UGV run for side-by-side replay (camera feed + RViz)…_
- [] [record_run.sh:107](/home/orin/record_run.sh#L107) — trailing note on SVO compression mode  
  _compression_mode 5 = LOSSLESS (CPU). Modes 1-4 (H264/H265) need NVENC, which the Orin Nano lacks._
- [] [common_stereo.yaml:89-92](/home/orin/zed_trial/src/zed-ros2-wrapper/zed_wrapper/config/common_stereo.yaml#L89-L92) — 2 long trailing comments on `area_memory` / `reset_odom_with_loop_closure`  
  _disabled for the Tactical UGV: false loop closures in the small, repetitive arena teleported the pose…_
