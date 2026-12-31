# Chrono simulation of the tactical UGV stack

A [Project Chrono](https://projectchrono.org) simulation of a small car (ARTcar) with a forward depth camera, driven by
this repository's autonomy stack over ROS 2. Everything runs in one Docker container.

> **Not yet tested:** this image has not been built from scratch on a clean machine. The simulation itself has been run
> in a different container. Please report build problems.

## What you need

- Linux (x86_64) with a desktop session, and an NVIDIA RTX GPU (Windows and WSL not supported)
- An NVIDIA driver recent enough for OptiX 9.0 (570 or newer)
- Docker with Compose, and the
  [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html)
- Tens of GB of free disk space, and patience: the first build compiles Chrono and its dependencies
- The **OptiX 9.0.0 SDK installer** for Linux, downloaded from
  [NVIDIA](https://developer.nvidia.com/designworks/optix/downloads/legacy). NVIDIA's licence does not allow it to be
  stored here; building the image accepts that licence.

## Build

```bash
git clone -b Sim https://github.com/barrs25-lang/Tactical-UGV.git
cd Tactical-UGV/sim/chrono
cp ~/Downloads/NVIDIA-OptiX-SDK-9.0.0-linux64-x86_64.sh .

export USER_UID=$(id -u) USER_GID=$(id -g)    # so files written to the repository belong to you
docker compose build
```

Settings (environment variables): `NINJA_JOBS` (default 2; raise it if you have plenty of RAM) and `CUDA_ARCH`
(default 75, for RTX 20 series and newer).

## Start the container and build the stack

```bash
xhost +local:docker        # on the host, if windows do not open
docker compose up -d
docker compose exec sim bash
```

Inside the container, the first time and after changing the stack:

```bash
./setup.sh --skip-apt
source install/setup.bash
```

Use a fresh clone: build folders made on another machine or path make CMake fail.

## Run

```bash
ros2 launch tactical_ugv_autonomous_stack bridge_nodes.launch.py chrono_sim:=true
```

| To | Do |
|---|---|
| Drive on deformable snow | add `snow:=true` to the launch command |
| Record a run | put `CHRONO_RECORD=1` in front of the launch command |
| Replay a recording | `$CHRONO_SIM_BIN --replay=<log folder>/sim_recording.bin` |

The simulation window shows the planner's goal (red), path (green) and the controller's current target (blue).

A recorded run writes these to its log folder (`tactical_ugv_autonomous_stack/src/Diagnostic_Logs/runs/<time>/`):

- `sim_recording.bin`: the run, for replay. In the replay window the mouse moves the camera; F follows the car, Space
  pauses, R restarts, Left/Right jump 2 s, Up/Down change the speed.
- `sim_dynamics.csv`: every 20 ms, the commands, vehicle motion and each wheel's spin, slip, force and sinkage.
- `sim_run_info.json`: the terrain and vehicle settings of the run.

`rviz/artcar_rviz.launch.py` is an optional RViz view for driving the simulation by hand, without the stack.

## Changing the simulation

The source is `demo/demo_ROS_artcar_depth.cpp`. Rebuild it without rebuilding the image (the copy goes away if the
container is recreated):

```bash
cd ~/Tactical-UGV/sim/chrono/demo
cmake -S . -B ~/sim/dev -G Ninja -DChrono_DIR=$HOME/packages/chrono/lib/cmake/Chrono \
    -Dvsg_DIR=$HOME/packages/vsg/lib/cmake/vsg -DvsgImGui_DIR=$HOME/packages/vsg/lib/cmake/vsgImGui \
    -DvsgXchange_DIR=$HOME/packages/vsg/lib/cmake/vsgXchange -DCMAKE_BUILD_TYPE=Release
ninja -C ~/sim/dev
export CHRONO_SIM_BIN=~/sim/dev/demo_ROS_artcar_depth
```

To keep the change in the image, run `docker compose build` again.

## How it fits together

- The image builds Chrono 10.0.0 (commit `9faf13dd8f`) from GitHub, with `patches/vsg.patch` so that it compiles with
  the VulkanSceneGraph version used.
- The launch file starts the binary named by `CHRONO_SIM_BIN`.
- `tactical_ugv_autonomous_stack/sim/chrono_sim_adapters.py` converts between the simulation's ROS messages and the
  stack's.
