# Robot Programming and Control

### Team Contributions

The implementations of the other project team members are available in their respective branches:

- [D J Shivani](https://github.com/all-coder/2026BTP/tree/Shivani)
- [Tanvi Velmala](https://github.com/all-coder/2026BTP/tree/tvelmala)

## Project Overview

Python tools for kinematic modelling, MDH parameter identification, joint control, and trajectory generation for the six-axis Doosan M1013. The project uses the included Doosan ROS 2 Jazzy stack for virtual-controller operation, RViz, Gazebo, and physical-robot communication.

## Implemented Features

- Symbolic forward kinematics using Craig’s modified Denavit–Hartenberg (MDH) convention.
- Least-squares identification of five geometric parameters from joint states and TF positions.
- Position-only Jacobian IK and full-pose analytical Pieper IK.
- LSPB, cubic B-spline, and quintic joint trajectories; Cartesian lines, circles, arcs, and helices.
- RViz end-effector traces and an interactive coordinate grid.
- ROS joint-feedback recording, reception-rate analysis, and desired/actual trajectory comparison.

## Repository Structure

Condensed tree of tracked, non-ignored paths; reference collections and validation internals are collapsed.

```text
2026BTP/
├── LICENSE
├── README.md
├── literature/                         # Research papers and robotics references
├── materials/
│   ├── assets/                        # Model illustrations and MDH frame generator
│   ├── commands.txt
│   ├── m1013_mdh.md
│   ├── manuals/
│   ├── notes/
│   ├── presentation/
│   ├── screencasts/
│   ├── textbooks/
│   └── usage.txt
├── scripts/
│   ├── cbuild.bash
│   ├── init.bash
│   ├── start_gazebo.bash
│   ├── start_rviz.bash
│   └── start_rviz_real.bash
└── src/
    ├── config.yaml
    ├── inverse_kinematics/
    │   ├── jacobian_ik.py
    │   └── pieper_ik.py
    ├── m1013/
    │   ├── m1013_cartesian_circle.py
    │   ├── m1013_cartesian_helix.py
    │   ├── m1013_cartesian_line.py
    │   ├── m1013_inverse_kinematics.py
    │   ├── m1013_mdh.py
    │   ├── m1013_mdh_parameter_identification.py
    │   ├── m1013_ros_throughput.py
    │   └── m1013_trajectory.py
    ├── trajectory_planning/
    │   ├── cubic_bspline.py
    │   ├── lspb.py
    │   └── quintic.py
    ├── trajectory_validation/          # Analysis, limits, polynomials, plots, policy template
    └── utils/
        ├── config.py
        ├── joint_controller.py
        ├── m1013_joint_interface.py
        ├── mdh.py
        ├── plot_trajectory_verification.py
        └── visual_point_grid.py
```

## Prerequisites and Dependencies

- Ubuntu with ROS 2 Jazzy at `/opt/ros/jazzy`, Python 3, colcon, CMake, and a C++ compiler.
- MoveIt 2, ros2_control/controllers, RViz, TF2, ROS message/service packages, and interactive markers.
- NumPy, SymPy, SciPy, Matplotlib, and PyYAML for the Python tools.
- Docker Engine and the Doosan emulator for virtual-controller operation; `ros_gz` and `gz_ros2_control` for Gazebo.
- For physical operation, an M1013 controller and the network configuration used by the launch script.

## Installation and Environment Setup

Run shell helpers from the repository root. They source the workspace overlay at `~/main/btp/2026BTP/install/setup.bash`.

### Docker and virtual emulator

Install Docker’s repository key, package source, and Engine:

```bash
sudo apt update
sudo apt install ca-certificates curl
sudo install -m 0755 -d /etc/apt/keyrings
sudo curl -fsSL https://download.docker.com/linux/ubuntu/gpg -o /etc/apt/keyrings/docker.asc
sudo chmod a+r /etc/apt/keyrings/docker.asc

## Add the repository to Apt sources:
sudo tee /etc/apt/sources.list.d/docker.sources <<EOF
Types: deb
URIs: https://download.docker.com/linux/ubuntu
Suites: $(. /etc/os-release && echo "${UBUNTU_CODENAME:-$VERSION_CODENAME}")
Components: stable
Architectures: $(dpkg --print-architecture)
Signed-By: /etc/apt/keyrings/docker.asc
EOF

sudo apt update

sudo apt install docker-ce docker-ce-cli containerd.io docker-buildx-plugin docker-compose-plugin
```

Configure user access and check the daemon:

```bash
sudo usermod -aG docker $USER
newgrp docker

## To check if docker as admin privileges (same as user) ; run
docker ps
```

```bash
sudo systemctl status docker
```

Virtual bringup uses `doosanrobot/dsr_emulator:3.0.1`. From `src/doosan-robot2/`, the bundled vendor instructions provide this installer command:

```bash
sudo ./install_emulator.sh
```

### CycloneDDS and ROS environment

```bash
sudo apt install ros-jazzy-rmw-cyclonedds-cpp

source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 daemon stop
```

Check the middleware with:

```bash
ros2 run demo_nodes_cpp talker
```

After building, source `scripts/init.bash` in each execution terminal. It loads ROS, the existing workspace overlay, and CycloneDDS:

```bash
source scripts/init.bash
```

## Building the Workspace

From the repository root, the build helper sources ROS, skips the three listed packages, and selects controller generation 3 with `-DDRCF_VER=3`:

```bash
bash scripts/cbuild.bash
```

The symlink-install build alternative is:

```bash
source /opt/ros/jazzy/setup.bash

colcon build --symlink-install \
  --packages-skip \
  kuka_arm \
  gazebo_grasp_plugin \
  kr210_claw_moveit
```

## Launching the Robot

Keep the selected bringup running while using the Python tools from another sourced terminal. Motion examples operate on the connected controller and move the physical robot in real mode.

### Virtual controller and RViz

`scripts/start_rviz.bash` sources the environment and launches MoveIt, RViz, and the virtual M1013 controller at `127.0.0.1`. It starts the trajectory controller used by the Python examples:

```bash
bash scripts/start_rviz.bash
```

The basic RViz launch is also available:

```bash
ros2 launch dsr_bringup2 dsr_bringup2_rviz.launch.py \
  mode:=virtual \
  model:=m1013 \
  color:=white \
  gui:=true
```

This basic launch uses namespace `dsr01` and starts the vendor controller and joint-state broadcaster. The helper above starts the MoveIt trajectory-controller workflow.

### Gazebo simulation

`scripts/start_gazebo.bash` sources the environment and launches the virtual controller with Gazebo, host `127.0.0.1`, port `12346`, namespace `dsr01`, and placement `x:=0 y:=0`:

```bash
bash scripts/start_gazebo.bash
```

The Gazebo bridge forwards driver joint positions to the simulator’s position controller. This launch uses namespaced interfaces; the Python motion examples below use the MoveIt launch’s root-level endpoints.

### Physical robot

`scripts/start_rviz_real.bash` sources the environment and launches MoveIt/RViz with `mode:=real model:=m1013 host:=192.168.137.100`:

```bash
bash scripts/start_rviz_real.bash
```
<!-- 
### Restarting an interrupted virtual session

This recovery sequence stops the listed processes, removes emulator containers, resets discovery, and restarts RViz:

```bash
pkill -f ros2_control_node || true
pkill -f move_group || true
pkill -f rviz2 || true

docker ps -a --format 'table {{.ID}}\t{{.Names}}\t{{.Status}}'

# Remove any stale Doosan emulator
docker ps -aq --filter "name=emulator" | xargs -r docker rm -f

# Reset ROS discovery
ros2 daemon stop
sleep 2

source /opt/ros/jazzy/setup.bash
source ~/main/btp/2026BTP/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

bash scripts/start_rviz.bash
``` -->

## Usage

Commands beginning with `m1013/` or `utils/` run from `src/`. Commands beginning with `src/`, and the module-form planning example, run from the repository root. Keep the command-specific `PYTHONPATH` assignments shown below.

Joint targets and roll/pitch/yaw use degrees; Cartesian positions and dimensions use metres; durations and `--dt` use seconds. Internal joint samples and ROS trajectory fields use radians. Cartesian geometry uses the identified MDH base and flange.

### Joint control

`utils/joint_controller.py` publishes six absolute joint targets to `/dsr_moveit_controller/joint_trajectory`, waits for the requested duration, and prints the final TF transformation. `--target` follows joint 1 through joint 6; `--duration` sets the target time:

```bash
python3 utils/joint_controller.py --target 48.53 -83.537 88.813 -0.0 -5.276 -48.53 --duration 5
python3 utils/joint_controller.py --target 10 20 5 10 5 5 --duration 5
```

The vendor `MoveJoint` service example uses `pos` in degrees, `vel` in degrees/s, `acc` in degrees/s², absolute mode `0`, and asynchronous `sync_type: 1`. It commands motion:

```bash
source /opt/ros/jazzy/setup.bash
source ~/main/btp/2026BTP/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

ros2 service call \
/dsr_controller2/motion/move_joint \
dsr_msgs2/srv/MoveJoint \
"{pos: [15.0,-20.0,25.0,10.0,-15.0,20.0], vel: 20.0, acc: 20.0, time: 0.0, radius: 0.0, mode: 0, blend_type: 0, sync_type: 1}"
```

### Forward and inverse kinematics

`m1013_mdh.py` builds the symbolic base-to-flange transform using `utils/mdh.py` and writes its LaTeX representation to `materials/m1013_mdh.md`. It supplies the FK model used by identification, IK, and trajectory generation; no standalone execution example is recorded.

`m1013_inverse_kinematics.py` solves a target from the current joint state and commands the solution. Jacobian IK constrains position only:

```bash
PYTHONPATH=$PWD:$PYTHONPATH python3 m1013/m1013_inverse_kinematics.py \
    --solver jacobian_ik \
    --position 0.5 0.2 0.6 \
    --duration 5
```

Pieper IK constrains the full pose. `--position` supplies XYZ; `--pose` supplies roll, pitch, and yaw using `Rz(yaw) Ry(pitch) Rx(roll)`:

```bash
PYTHONPATH=$PWD:$PYTHONPATH python3 m1013/m1013_inverse_kinematics.py \
  --position -0.211707 -0.570443 0.97223 \
  --pose -53.181 15.352 69.635 \
  --solver pieper_ik
```

Without `--pose`, Pieper IK preserves the current FK orientation:

```bash
PYTHONPATH=$PWD:$PYTHONPATH  python3 m1013/m1013_inverse_kinematics.py \
  --position 0.067291 -0.014102 1.293288 \
  --solver pieper_ik
```

`--verify` commands one random joint pose, computes FK from the reported joints, solves that pose with the selected IK solver, and prints the comparison:

```bash
PYTHONPATH=$PWD:$PYTHONPATH python3 m1013/m1013_inverse_kinematics.py \
    --verify \
    --solver jacobian_ik \
    --duration 5

PYTHONPATH=$PWD:$PYTHONPATH python3 m1013/m1013_inverse_kinematics.py \
    --verify \
    --solver pieper_ik \
    --duration 5
```

### MDH parameter identification

`m1013_mdh_parameter_identification.py` commands random joint configurations, collects joint states and TF positions, and estimates `d1`, `d2`, `a3`, `d4`, and `d6` by linear least squares. `--samples 5` collects five poses:

```bash
PYTHONPATH=$PWD:$PYTHONPATH python3 m1013/m1013_mdh_parameter_identification.py --samples 5
```

It prints rank, conditioning, residuals, and FK comparisons, and writes the collected equations to the configured Markdown output path.

### Joint-space trajectory generation

`m1013_trajectory.py` starts from reported joints, validates generated samples, and submits one `FollowJointTrajectory` goal. `--planner` selects the joint planner; `--joints` supplies the six target angles:

LSPB uses linear segments with parabolic blends:

```bash
PYTHONPATH=$PWD/src:$PYTHONPATH python3 src/m1013/m1013_trajectory.py \
  --planner lspb \
  --joints 0 45 30 -90 10 0 \
  --duration 5
```

The cubic B-spline planner uses repeated endpoint controls for zero endpoint velocity and acceleration:

```bash
PYTHONPATH=$PWD/src:$PYTHONPATH python3 src/m1013/m1013_trajectory.py \
  --planner cubic_bspline \
  --joints 0 45 30 -90 10 0 \
  --duration 5
```

`--space joint` explicitly selects joint interpolation; `--dt 0.02` requests a 20 ms sampling interval:

```bash
PYTHONPATH=$PWD:$PYTHONPATH python3 m1013/m1013_trajectory.py \
  --planner lspb \
  --space joint \
  --joints 5 0 0 0 0 0 \
  --duration 5 \
  --dt 0.02
```

A Cartesian endpoint can also be solved with Pieper IK and reached using a joint-space trajectory:

```bash
PYTHONPATH=$PWD/src:$PYTHONPATH python3 src/m1013/m1013_trajectory.py \
  --planner lspb \
  --position -0.211707 -0.570443 0.97223 \
  --pose -53.181 15.352 69.635 \
  --duration 5
```

The recorded Cartesian-space variant uses `--space cartesian` to generate Cartesian waypoints before joint interpolation. Its assignment and `python3` are adjacent in the original example, retained here:

```bash
PYTHONPATH="$PWD:$PYTHONPATH"python3 src/m1013/m1013_trajectory.py \
  --planner lspb \
  --space cartesian \
  --position -0.211707 -0.570443 0.97223 \
  --pose -53.181 15.352 69.635 \
  --duration 5
```

The current Cartesian path uses sequential IK at compulsory waypoints, degree-five joint interpolation, and quintic timing. The quintic joint planner provides zero endpoint velocity and acceleration.

### Cartesian line, circular, and helical trajectories

These tools hold flange orientation fixed while generating positional paths. `--points N` specifies N intermediate IK waypoints plus two endpoints. `--dt` bounds the timed sample spacing, with compulsory waypoint times included. Their `--planner` choices are retained for compatibility; current Cartesian generation uses degree-five joint splines with quintic timing.

#### Straight line

`m1013_cartesian_line.py` uses the current FK position unless `--start` supplies a separate starting position. `--end` is the destination; `--duration` applies to the line. Without `--plan`, the script commands motion:

```bash
PYTHONPATH="$PWD:$PYTHONPATH" python3 m1013/m1013_cartesian_line.py \
  --planner lspb \
  --end 0.40 0.10 0.50 \
  --duration 10 \
  --dt 0.02

PYTHONPATH="$PWD:$PYTHONPATH" python3 m1013/m1013_cartesian_line.py \
  --planner cubic_bspline \
  --end 0.50 0.30 0.20 \
  --duration 10 --dt 0.02
```

Line with the quintic selection:

```bash
PYTHONPATH="$PWD:$PYTHONPATH" python3 m1013/m1013_cartesian_line.py \
  --planner quintic \
  --end 0.42 0.20 0.55 \
  --duration 60 --dt 0.02
```

With an explicit start, the script first positions the robot there if needed, then executes the line. This example requests 15 intermediate waypoints:

```bash
PYTHONPATH="$PWD:$PYTHONPATH" python3 m1013/m1013_cartesian_line.py \
  --start 0.45 0.0 0.7 \
  --end 0.5 0.1 0.7 \
  --points 15 --planner quintic \
  --duration 5.0 --dt 0.02
```

This planning-only example runs from the repository root. It reads ROS joint states, saves PNG diagnostics under `temp/trajectory_analysis_*`, and prints summaries without commanding motion:

```bash
PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}" python3 -m m1013.m1013_cartesian_line \
  --plan --planner quintic \
  --end 0.5 0.1 0.7 --duration 5 --dt 0.02
```

#### Circles and arcs

`m1013_cartesian_circle.py` generates a fixed-orientation circle or arc and separately positions the robot at its start. `--center` and `--radius` define geometry; `--plane` selects a coordinate plane; `--sweep` and `--start-angle` use degrees. Direction is viewed from the positive plane normal toward the centre. `--positioning-duration` applies to the initial joint move; `--duration` applies to the arc:

```bash
PYTHONPATH="$PWD:$PYTHONPATH" python3 m1013/m1013_cartesian_circle.py \
  --execute \
  --center 0.45 0.0 0.7 --radius 0.05 \
  --plane xy --sweep 360 --direction ccw \
  --points 63 --planner quintic \
  --duration 30.0 --dt 0.02 \
  --positioning-duration 10.0
```

Full circles in XZ and YZ:

```bash
PYTHONPATH="$PWD:$PYTHONPATH" python3 m1013/m1013_cartesian_circle.py \
  --execute --center 0.45 0.0 0.7 --radius 0.05 \
  --plane xz --sweep 360 --direction ccw \
  --duration 30 --points 63
```

```bash
PYTHONPATH="$PWD:$PYTHONPATH" python3 m1013/m1013_cartesian_circle.py \
  --execute --center 0.45 0.0 0.7 --radius 0.05 \
  --plane yz --sweep 360 --direction cw \
  --duration 30 --points 63
```

Semicircle in XY and quarter circle in XZ:

```bash
PYTHONPATH="$PWD:$PYTHONPATH" python3 m1013/m1013_cartesian_circle.py \
  --execute --center 0.45 0.0 0.7 --radius 0.05 \
  --plane xy --sweep 180 --direction ccw \
  --duration 15 --points 40
```

```bash
PYTHONPATH="$PWD:$PYTHONPATH" python3 m1013/m1013_cartesian_circle.py \
  --execute --center 0.45 0.0 0.7 --radius 0.05 \
  --plane xz --sweep 90 --direction cw \
  --duration 10 --points 30
```

For a tilted plane, `--normal` supplies its normal and `--plane-x` supplies the projected zero-angle radial direction:

```bash
PYTHONPATH="$PWD:$PYTHONPATH" python3 m1013/m1013_cartesian_circle.py \
  --execute --center 0.45 0.0 0.7 --radius 0.05 \
  --normal 1 1 1 --plane-x 1 -1 0 \
  --sweep 360 --direction ccw \
  --duration 30 --points 63
```

Omitting `--center` uses the current joint-state FK position as the circle centre, followed by positioning to the circumference:

```bash
PYTHONPATH="$PWD:$PYTHONPATH" python3 m1013/m1013_cartesian_circle.py \
  --execute --radius 0.05 \
  --plane xy --sweep 360 --direction ccw \
  --duration 30 --points 63
```

An arc starting at 90° and sweeping 120°:

```bash
PYTHONPATH="$PWD:$PYTHONPATH" python3 m1013/m1013_cartesian_circle.py \
  --execute --center 0.45 0.0 0.7 --radius 0.05 \
  --plane xy --start-angle 90 \
  --sweep 120 --direction ccw \
  --duration 15 --points 40
```

Circle and helix entry points require `--plan` or `--execute`. Planning reads joint states without commanding motion; execution performs positioning and the path.

#### Helix

`m1013_cartesian_helix.py` adds signed axial travel to circular motion while holding orientation fixed. `--center` is the axis reference, `--height` is total axial travel, and `--turns` is the revolution count. This sequence first sets the joints, then executes five turns over 0.40 m in 60 seconds:

```bash
python3 utils/joint_controller.py --target 20 20 20 20 20 20 --duration 20

PYTHONPATH="$PWD:$PYTHONPATH" python3 m1013/m1013_cartesian_helix.py \
  --execute \
  --center 0.45 0.0 0.70 \
  --radius 0.03 \
  --height 0.40 \
  --turns 5 \
  --plane xy \
  --direction ccw \
  --points 127 \
  --planner quintic \
  --duration 60 \
  --dt 0.02 \
  --positioning-duration 25
```

### Visualisation and feedback analysis

During Cartesian execution, view the red feedback-derived TF trace in RViz:

1. In **Displays**, select **Add → By display type → Marker**.
2. Set the Marker topic to `/ee_trace` and Fixed Frame to `base_link`.

The Cartesian tools also provide `--graph` for position, velocity, acceleration, and estimated jerk PNGs under `output/<timestamp>/`.

`m1013_ros_throughput.py` passively records `/joint_states`. `--duration` sets capture length; `--verbose false` prints samples after capture, while `true` prints them during capture:

```bash
PYTHONPATH="$PWD:$PYTHONPATH" python3 m1013/m1013_ros_throughput.py \
  --duration 30 --verbose false

PYTHONPATH="$PWD:$PYTHONPATH" python3 m1013/m1013_ros_throughput.py \
  --duration 30 --verbose true
```

```bash
PYTHONPATH="$PWD:$PYTHONPATH" python3 m1013/m1013_ros_throughput.py  --duration 60 --verbose true
```

It writes `joint_data.csv`, `throughput_summary.txt`, and position, velocity, interval, and reception-frequency plots under `temp/<timestamp>/`. Rates describe local ROS message reception.

Helix execution starts a passive recorder and saves planned samples, desired/actual/error action feedback, joint states, and execution events under `output/trajectory_verification/<experiment>/`. Run the plotting example from `src/`:

```bash
python3 utils/plot_trajectory_verification.py \
/home/niranjanm/main/btp/2026BTP/output/trajectory_verification/nov25_1550
```

`plot_trajectory_verification.py` writes `metrics_summary.csv` and `plots/`. Joint and timing plots use saved CSVs. Cartesian comparisons additionally use MoveIt’s `/compute_fk` service and save `cartesian_fk_tracking.csv`; actual XYZ is FK of controller-reported joints. The positional argument is the saved experiment directory.

`visual_point_grid.py` provides a clickable RViz coordinate grid and publishes selections on `/ik_grid/selected_point`. It has no execution example in `usage.txt`.

## Implementation Overview

| Source | Role |
| --- | --- |
| `utils/config.py`, `utils/mdh.py`, `m1013/m1013_mdh.py` | Load shared parameters and construct Craig MDH link transforms and symbolic FK. |
| `inverse_kinematics/jacobian_ik.py`, `pieper_ik.py` | Numerical position IK and analytical spherical-wrist pose IK, selected by `m1013_inverse_kinematics.py`. |
| `trajectory_planning/` | Robot-independent planners returning time, position, velocity, and acceleration arrays; quintic utilities also provide analytical jerk and spline timing. |
| `m1013/m1013_trajectory.py` | Target preparation, waypoint IK, joint interpolation, sample validation, action submission, and cancellation/stop handling. |
| `utils/joint_controller.py`, `m1013_joint_interface.py` | Joint-state acquisition, joint targets, and Doosan servo/stop interfaces. Current trajectory entry points use the action controller. |
| `m1013/m1013_cartesian_line.py`, `m1013_cartesian_circle.py`, `m1013_cartesian_helix.py` | Path geometry, starting-position moves, shared trajectory generation, endpoint confirmation, and TF traces. Full circles use periodic joint splines; helices use open splines. |
| `trajectory_validation/` | Nominal controller interpolation, polynomial extrema, FK/Jacobian diagnostics, and plots used by line planning. |
| `m1013/m1013_ros_throughput.py`, `utils/plot_trajectory_verification.py` | Feedback capture, timing statistics, tracking comparisons, and plots. |

The included `src/doosan-robot2/` supplies bringup/emulator management (`dsr_bringup2`), DRFL and ROS interfaces (`dsr_common2`, `dsr_msgs2`), hardware/controllers (`dsr_hardware2`, `dsr_controller2`), robot and simulator assets (`dsr_description2`, `dsr_gazebo2`), and MoveIt configurations (`dsr_moveit2`).

## Configuration

| Location | Settings |
| --- | --- |
| [src/config.yaml](src/config.yaml) | Joint order, five identified MDH lengths and table, joint limits, ros2_control caps, frames, joint-state topic, and Doosan controller name. |
| [scripts/](scripts) | ROS/overlay paths, CycloneDDS selection, build flags, launch mode, host, port, namespace, and Gazebo placement. |
| [M1013 MoveIt configuration](src/doosan-robot2/dsr_moveit2/dsr_moveit_config_m1013/config) | Joint bounds and `FollowJointTrajectory` controller mapping. |
| [Controller YAML](src/doosan-robot2/dsr_controller2/config/dsr_controller2.yaml) and [ros2_control description](src/doosan-robot2/dsr_description2/ros2_control/m1013.ros2_control.xacro) | Controller types, joints, command/state interfaces, update rate, and hardware command caps. |

`utils/config.py` loads `src/config.yaml` relative to its own location. Defaults are `joint_1` through `joint_6`, frames `base_link` and `link_6`, feedback `/joint_states`, and Doosan controller `/dsr_controller2`. Joint targets use `/dsr_moveit_controller/joint_trajectory`; trajectory execution defaults to `/dsr_moveit_controller/follow_joint_trajectory`.

Identification’s `--equations-file` defaults to `/home/niranjanm/main/btp/2026BTP/materials/m1013_mdh_parameter_identification_equations.md`. Shared Python configuration and vendor MoveIt/controller configuration are separate files.

## References and Licence

- [Doosan ROS 2 source and documentation](src/doosan-robot2/README.md).
- [Doosan manuals](materials/manuals), [Craig: Introduction to Robotics](materials/textbooks/introduction_to_robotics.pdf), and [Lynch and Park: Modern Robotics](materials/textbooks/MR.pdf).
- [Project derivations](materials/notes), [research references](literature), and [demonstration recordings](materials/screencasts).

Project code is distributed under [Apache License 2.0](LICENSE). Third-party code and reference materials retain their respective licences.
