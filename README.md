# 2026BTP: Doosan M1013 Robotics

## Project overview

An academic robotics workspace for modelling, inverse kinematics, trajectory generation, and ROS 2 execution on the six-axis Doosan M1013. The project combines Python implementations with the included Doosan ROS 2 Jazzy stack, supporting a virtual controller, RViz, Gazebo integration, and connection to a physical robot.

The instructions below are based on [materials/commands.txt](materials/commands.txt), cross-checked against the local source and configuration. Additional examples come from [materials/usage.txt](materials/usage.txt) and the included [Doosan README](src/doosan-robot2/README.md). This documentation was reviewed statically; installation, execution, reachability, and hardware behaviour were not tested during this update.

## Implemented features

- Symbolic forward kinematics using Craig's modified Denavit–Hartenberg (MDH) convention, and least-squares identification of five geometric parameters from joint states and TF positions.
- Position-only numerical Jacobian IK and full-pose analytical Pieper IK.
- Robot-independent LSPB, cubic B-spline, and quintic joint trajectory planners.
- Cartesian line, circular arc, and helix waypoint generation with joint interpolation, configured joint-limit checks, and ROS execution.
- Feedback-derived end-effector traces in RViz, an interactive coordinate grid, and optional joint graphs.
- Passive ROS joint-feedback recording, helix trajectory-feedback capture, and saved-data comparison plots and metrics.

Custom Cartesian generation does not include collision checking. Interpolating joint configurations at Cartesian waypoints does not guarantee an exact Cartesian path or constant orientation between those waypoints.

## Repository structure

This condensed tree contains tracked, non-ignored project files and directories. Documentation and media collections are collapsed; build products, recordings, caches, and temporary directories are omitted.

```text
2026BTP/
├── LICENSE
├── README.md
├── literature/                         # Robotics and research references
├── materials/
│   ├── assets/                        # Model illustrations and generation script
│   ├── commands.txt                   # Primary environment and command reference
│   ├── manuals/                       # Doosan robot and programming manuals
│   ├── notes/                         # Kinematics, dynamics, and trajectory notes
│   ├── presentation/                  # Thesis presentation PDF
│   ├── screencasts/                    # Recorded demonstrations
│   ├── textbooks/                     # Robotics textbooks
│   └── usage.txt                      # Additional, partly historical examples
├── scripts/
│   ├── cbuild.bash                    # Colcon build helper
│   ├── init.bash                      # ROS/workspace environment helper
│   ├── start_gazebo.bash              # Virtual controller and Gazebo launch
│   ├── start_rviz.bash                # Virtual MoveIt/RViz launch
│   └── start_rviz_real.bash           # Physical robot MoveIt/RViz launch
└── src/
    ├── config.yaml                    # Shared M1013 parameters and endpoints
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
    ├── trajectory_validation/
    │   ├── README.md
    │   ├── analysis.py
    │   ├── outputs.py
    │   ├── policy.example.json
    │   ├── polynomials.py
    │   ├── sources.py
    │   └── validation.py
    └── utils/
        ├── config.py
        ├── joint_controller.py
        ├── m1013_joint_interface.py
        ├── mdh.py
        ├── plot_trajectory_verification.py
        └── visual_point_grid.py
```

The local ignore rules also match the tracked Doosan source tree and the reference gitlinks under `repos/`; they are excluded from the tree above. The required Doosan dependency is described in the implementation overview below.

## Prerequisites and dependencies

- Ubuntu Linux with ROS 2 **Jazzy Desktop**, Bash, Python 3 compatible with that ROS installation, `colcon`, `rosdep`, CMake, and a C++17-capable compiler. The source assumes ROS is installed at `/opt/ros/jazzy`.
- ROS packages for MoveIt 2, ros2_control/controllers, TF, RViz, and the message/service types used below. Use the dependency installation step rather than building the vendor packages in isolation.
- Python libraries: **NumPy**, **SymPy**, **SciPy**, **Matplotlib**, and **PyYAML**. SciPy supplies the degree-five Cartesian joint interpolation; ROS Python modules such as `rclpy`, `tf2_ros`, and `interactive_markers` must be available in the same interpreter.
- **CycloneDDS**, matching the middleware selected in the repository scripts.
- **Docker Engine** for virtual-controller operation. The included installer selects `doosanrobot/dsr_emulator:3.0.1`; the launcher requests four CPU cores per emulator.
- For Gazebo: `ros_gz` and `gz_ros2_control`, as used by the included launches.
- For physical execution: an M1013 controller, a configured network connection, and a build matching the controller generation. The vendor documentation requires controller version 2.12 or later for MoveIt.

The project Python scripts have no separate package manifest or pinned dependency file; they run from the source tree using `PYTHONPATH`. The vendor SDK includes Jazzy libraries for `x86_64` and `arm64`; this alone does not establish emulator compatibility on every host.

## Installation and environment setup

### 1. Select the workspace

Use the existing checkout, or obtain it from the project remote:

```bash
git clone https://github.com/all-coder/2026BTP.git
cd 2026BTP
```

From the repository root, record its location for the remaining commands:

```bash
export BTP_ROOT="$PWD"
```

The repository root is the colcon workspace. The included Doosan source is already tracked; do not clone another copy into `src/`.

### 2. Install dependencies once

Start with ROS 2 Jazzy Desktop, `colcon`, and an initialized `rosdep` installation. With the ROS apt repositories configured, install the vendor prerequisites and middleware:

```bash
sudo apt-get update
sudo apt-get install -y libpoco-dev libyaml-cpp-dev wget \
  ros-jazzy-control-msgs ros-jazzy-realtime-tools ros-jazzy-xacro \
  ros-jazzy-joint-state-publisher-gui ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers ros-jazzy-gazebo-msgs ros-jazzy-moveit-msgs \
  dbus-x11 ros-jazzy-moveit-configs-utils ros-jazzy-moveit-ros-move-group \
  ros-jazzy-example-interfaces ros-jazzy-ros-gz ros-jazzy-gz-ros2-control
sudo apt install ros-jazzy-rmw-cyclonedds-cpp
```

Install the Python libraries imported by the project scripts into the system Python environment used by ROS:

```bash
sudo apt install python3-numpy python3-sympy python3-scipy \
  python3-matplotlib python3-yaml
```

Resolve the remaining declared ROS dependencies from the workspace root:

```bash
cd "$BTP_ROOT"
source /opt/ros/jazzy/setup.bash
rosdep install -r --from-paths src --ignore-src --rosdistro "$ROS_DISTRO" -y
```

The apt and emulator prerequisites are also described in the [included vendor instructions](src/doosan-robot2/README.md). Dependency versions are not locked by this repository.

### 3. Install Docker and the emulator once for virtual mode

If Docker Engine is already installed and usable by your login user, proceed to the emulator installation. Otherwise, the following sequence is recorded in `materials/commands.txt`:

```bash
sudo apt update
sudo apt install ca-certificates curl
sudo install -m 0755 -d /etc/apt/keyrings
sudo curl -fsSL https://download.docker.com/linux/ubuntu/gpg \
  -o /etc/apt/keyrings/docker.asc
sudo chmod a+r /etc/apt/keyrings/docker.asc

sudo tee /etc/apt/sources.list.d/docker.sources <<EOF
Types: deb
URIs: https://download.docker.com/linux/ubuntu
Suites: $(. /etc/os-release && echo "${UBUNTU_CODENAME:-$VERSION_CODENAME}")
Components: stable
Architectures: $(dpkg --print-architecture)
Signed-By: /etc/apt/keyrings/docker.asc
EOF

sudo apt update
sudo apt install docker-ce docker-ce-cli containerd.io \
  docker-buildx-plugin docker-compose-plugin
sudo usermod -aG docker "$USER"
newgrp docker
```

Docker group membership grants administrative access through Docker. `newgrp` opens a new shell; return to the repository root and set `BTP_ROOT` again if necessary. Check daemon status and user access, then run the included image installer:

```bash
sudo systemctl status docker
docker ps
cd "$BTP_ROOT/src/doosan-robot2"
sudo ./install_emulator.sh
cd "$BTP_ROOT"
```

Virtual launch starts the emulator container; it is not necessary to start a separate controller container manually. Physical-controller operation does not require the emulator.

## Build instructions

From the repository root, build the ROS packages before sourcing the workspace overlay:

```bash
cd "$BTP_ROOT"
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install \
  --packages-skip kuka_arm gazebo_grasp_plugin kr210_claw_moveit \
  --cmake-args -DDRCF_VER=3
source install/setup.bash
```

This combines the build sequence in `materials/commands.txt` with the controller-generation option in [scripts/cbuild.bash](scripts/cbuild.bash). The skipped names are legacy packages from the recorded workspace; none has a tracked package manifest in this checkout. `DRCF_VER=3` selects generation 3, matching the included emulator. For a generation 2 physical controller, use `-DDRCF_VER=2`; the hardware package otherwise defaults to 2.

### Environment for every execution terminal

Open each terminal at the repository root and run:

```bash
export BTP_ROOT="$PWD"
source /opt/ros/jazzy/setup.bash
source "$BTP_ROOT/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export PYTHONPATH="$BTP_ROOT/src${PYTHONPATH:+:$PYTHONPATH}"
```

When changing middleware after an earlier ROS session, `materials/commands.txt` also records:

```bash
ros2 daemon stop
```

The shell helpers under [scripts/](scripts) source an author-specific workspace location. The explicit commands here provide the portable equivalent without relying on those paths.

## Usage

Keep **Terminal 1** running the chosen bringup. Use a separately sourced **Terminal 2** for one motion command at a time; a passive recorder can run in **Terminal 3**. All Python commands below run from the repository root.

Joint-angle and RPY CLI arguments use **degrees**, Cartesian positions and dimensions use **metres**, and time arguments use **seconds**. Internal joint arrays and ROS trajectory fields use radians, rad/s, and rad/s². Cartesian targets refer to the identified MDH base and flange, without an attached tool/TCP offset.

### Virtual controller with MoveIt and RViz

In Terminal 1:

```bash
ros2 launch dsr_bringup2 dsr_bringup2_moveit.launch.py \
  mode:=virtual model:=m1013 host:=127.0.0.1
```

This is the launch used by `scripts/start_rviz.bash`. It starts the virtual controller, ros2_control, joint-state broadcaster, `dsr_controller2`, `dsr_moveit_controller`, MoveIt, and RViz. Its default robot namespace is empty, matching the project's absolute endpoints. Wait for controller activation before running the Python tools.

The basic `dsr_bringup2_rviz.launch.py` command in `materials/commands.txt` starts the vendor controller and RViz but does **not** spawn `dsr_moveit_controller`. Use the MoveIt launch above for the trajectory and joint-target examples below.

### Physical robot with MoveIt and RViz

Use this launch **instead of** virtual bringup. Set `DOOSAN_HOST` to the actual controller address and `DOOSAN_RT_HOST` to its configured real-time address before running:

```bash
ros2 launch dsr_bringup2 dsr_bringup2_moveit.launch.py \
  mode:=real model:=m1013 \
  host:="${DOOSAN_HOST:?set the physical controller IP}" \
  rt_host:="${DOOSAN_RT_HOST:?set the real-time controller IP}"
```

This corresponds to [scripts/start_rviz_real.bash](scripts/start_rviz_real.bash), with site-specific addresses supplied explicitly. The launch's default controller port is `12345`. Use the matching `DRCF_VER` build and configure the controller/network according to the [Doosan manuals](materials/manuals).

**Motion commands below move the physical robot when connected in real mode.** The Python tools do not select virtual or real mode themselves. Example targets require independent review for reachability and clearance; the custom planner provides no collision checking.

### Joint targets and inverse kinematics

Publish a single joint target through `/dsr_moveit_controller/joint_trajectory` and print the final TF transform:

```bash
python3 src/utils/joint_controller.py \
  --target 10 20 5 10 5 5 --duration 5
```

**Relocation prerequisite:** direct IK, MDH identification, and generic trajectory entry points import [m1013_mdh.py](src/m1013/m1013_mdh.py), which writes generated Markdown to a hard-coded author-specific absolute `output_path`. On another checkout, that path must first be changed to an existing writable destination, such as this repository's `materials/m1013_mdh.md`. The Cartesian line, circle, and helix entry points suppress that model-document write through their loader.

After addressing that output path, solve a position-only IK target and command the solution:

```bash
python3 src/m1013/m1013_inverse_kinematics.py \
  --solver jacobian_ik --position 0.5 0.2 0.6 --duration 5
```

For full-pose IK, use `--solver pieper_ik`; optional `--pose ROLL PITCH YAW` specifies `Rz(yaw) Ry(pitch) Rx(roll)`. Without `--pose`, Pieper IK retains the initial FK orientation. The Jacobian solver ignores orientation. `--verify` replaces `--position` and **commands a random joint pose** before comparing FK and IK.

### MDH parameter identification

This procedure commands random joint configurations, acquires joint positions and TF translations, and solves for `d1`, `d2`, `a3`, `d4`, and `d6`. After addressing the model output path above, run:

```bash
python3 src/m1013/m1013_mdh_parameter_identification.py \
  --samples 5 --duration 5 \
  --equations-file /tmp/m1013_mdh_parameter_identification_equations.md
```

The explicit equations destination replaces another author-specific default. At least two samples and a full-rank equation system are required. Results are printed; the script does not update `config.yaml`. TF is derived from the active robot model and joint feedback, so this is not an independent external metrology measurement.

### Joint trajectories

Generate and submit a complete `FollowJointTrajectory` goal:

```bash
python3 src/m1013/m1013_trajectory.py \
  --planner lspb --space joint \
  --joints 0 45 30 -90 10 0 --duration 5 --dt 0.02
```

`--planner` can be `lspb`, `cubic_bspline`, or `quintic`. Replace `--joints` with `--position X Y Z` and optional `--pose` to solve an endpoint pose before joint-space interpolation. `--space cartesian --position ...` selects the Cartesian waypoint pipeline. This entry point has no planning-only flag and executes after validation; its model import has the relocation prerequisite described above.

### Cartesian line

Plan from the current measured joint configuration without commanding motion:

```bash
python3 src/m1013/m1013_cartesian_line.py \
  --plan --planner quintic --end 0.5 0.1 0.7 \
  --points 15 --duration 5 --dt 0.02
```

**Omit `--plan` to execute.** Optional `--start X Y Z` adds a separate five-second joint positioning command before the line. The intended flange orientation remains the initial FK orientation.

Line planning still requires a running ROS joint-state publisher. It saves analysis PNGs under generated `temp/trajectory_analysis_*` directories and prints diagnostics. Missing jerk/Cartesian/singularity thresholds and unverified controller context can produce `BLOCKED/UNVERIFIED` with exit code 2; this is not a hardware safety certification.

### Circular arcs and circles

```bash
python3 src/m1013/m1013_cartesian_circle.py \
  --plan --center 0.45 0.0 0.7 --radius 0.05 \
  --plane xy --start-angle 0 --sweep 360 --direction ccw \
  --points 63 --planner quintic --duration 30 --dt 0.02 \
  --positioning-duration 10
```

Replace `--plan` with **`--execute`** to position the robot at the circle start and execute the arc. `--sweep` is a positive magnitude up to 360 degrees. Use `--plane xz` or `--plane yz`, or replace `--plane` with `--normal NX NY NZ` and optionally `--plane-x UX UY UZ` for an arbitrary plane. CW/CCW is viewed from the positive normal toward the centre.

Without `--center`, the centre is the current FK flange position, so a radial positioning move can still be required. Optional `--pose` fixes a requested orientation; otherwise the initial FK orientation is retained. Full circles require joint closure and use periodic interpolation. Circle IK chooses solutions nearest to the preceding configuration with branch locking disabled.

### Fixed-orientation helix

```bash
python3 src/m1013/m1013_cartesian_helix.py \
  --plan --center 0.45 0.0 0.70 --radius 0.03 \
  --height 0.40 --turns 5 --plane xy --direction ccw \
  --points 127 --planner quintic --duration 60 --dt 0.02 \
  --positioning-duration 25
```

Replace `--plan` with **`--execute`** to command the positioning and helix phases. `--height` is total signed axial displacement, and `--turns` is a positive revolution count, including fractional turns. Plane, custom normal, radial axis, start angle, and optional fixed pose follow the circle conventions. Without `--center`, the current FK position becomes the axis reference. The helix uses an open joint spline and nearest-reference IK with branch locking disabled; its tool orientation is held separately from the helical position geometry.

For all Cartesian tools, `--points N` specifies **N intermediate IK waypoints plus two endpoints**. Timed samples include those waypoints; `--dt` is a maximum sampling interval, not necessarily a globally uniform interval. `--planner` remains a compatibility selector: the current Cartesian implementation always uses degree-five joint interpolation with quintic timing. Planning modes read current joints through ROS and can reject unreachable poses or configured-limit violations.

### Visualisation and feedback recording

During Cartesian execution, add a **Marker** display in RViz with topic `/ee_trace` and Fixed Frame `base_link` to view the feedback-derived `base_link` → `link_6` trace. RViz displays are visualisation, not robot command interfaces. Add `--graph` to a Cartesian command to save position, velocity, acceleration, and numerically estimated jerk graphs under generated `output/<timestamp>/` directories.

The interactive grid publishes selected coordinates on `/ik_grid/selected_point`; it does not automatically command IK or robot motion:

```bash
python3 src/utils/visual_point_grid.py --size 1.0 --points 5
```

In RViz, add an **InteractiveMarkers** display using `/ik_point_grid/update`.

In a separately sourced terminal, passively record joint feedback:

```bash
python3 src/m1013/m1013_ros_throughput.py \
  --duration 30 --verbose false
```

This writes `joint_data.csv`, `throughput_summary.txt`, and plots under generated `temp/<timestamp>/`. Use `--verbose true` to print samples during capture, or `--topic` to select another `sensor_msgs/msg/JointState` source. The reported rate measures local ROS callback reception, not fresh controller measurements or DRFL throughput.

The helix tool attempts to create `output/trajectory_verification/<experiment>/` with planned samples and execution events; execution also starts a passive recorder for desired/actual/error action feedback and joint states. Recorder failure is reported without preventing motion. To analyse a saved experiment, substitute the directory printed by the helix tool:

```bash
python3 src/utils/plot_trajectory_verification.py \
  "$BTP_ROOT/output/trajectory_verification/<experiment>"
```

The plotting tool writes `metrics_summary.csv` and `plots/`. Joint and timing plots use saved CSVs and work without ROS. Optional Cartesian plots query MoveIt's `/compute_fk` service and require the MoveIt launch to remain available; `--fk-service`, `--fk-frame`, and `--fk-link` override its defaults. Those XYZ values are calculated from reported joints, not independently measured flange positions.

### Gazebo integration

As a separate virtual workflow, the command in [scripts/start_gazebo.bash](scripts/start_gazebo.bash) is:

```bash
ros2 launch dsr_bringup2 dsr_bringup2_gazebo.launch.py \
  mode:=virtual model:=m1013 host:=127.0.0.1 \
  port:=12346 name:=dsr01 x:=0 y:=0
```

This launches a virtual controller and Gazebo. The bridge forwards driver joint positions to a Gazebo position controller. It does not start `dsr_moveit_controller`, and its default namespace differs from the unnamespaced MoveIt workflow. The Python trajectory examples above therefore do not directly apply to this launch. Forwarded joint states are not independent Gazebo measurements.

## Implementation overview

1. [utils/config.py](src/utils/config.py) loads [src/config.yaml](src/config.yaml) relative to the source location. [utils/mdh.py](src/utils/mdh.py) and [m1013_mdh.py](src/m1013/m1013_mdh.py) construct the symbolic robot model.
2. [jacobian_ik.py](src/inverse_kinematics/jacobian_ik.py) solves position targets numerically; [pieper_ik.py](src/inverse_kinematics/pieper_ik.py) enumerates analytical pose solutions and chooses one near a reference configuration. [m1013_inverse_kinematics.py](src/m1013/m1013_inverse_kinematics.py) connects these solvers to measured joints and ROS joint commands.
3. [trajectory_planning/](src/trajectory_planning) exposes `plan(q0, qf, duration, dt)` functions returning `t`, `q`, `qd`, and `qdd`. The M1013 Cartesian tools instead solve compulsory poses sequentially, fit a degree-five joint spline, and compose its analytical derivatives with quintic timing.
4. [m1013_trajectory.py](src/m1013/m1013_trajectory.py) checks sample structure, timestamps, joint steps, position/velocity/acceleration bounds, and final rest velocity, then submits all samples to `/dsr_moveit_controller/follow_joint_trajectory`. It waits for the action result and attempts cancellation/stop handling on interrupted or failed execution. Separate positioning uses the joint-trajectory topic.
5. [trajectory_validation/](src/trajectory_validation) provides nominal controller-quintic reconstruction, polynomial extrema, FK/singularity diagnostics, and plotting, currently integrated with line `--plan`. [m1013_ros_throughput.py](src/m1013/m1013_ros_throughput.py) and [plot_trajectory_verification.py](src/utils/plot_trajectory_verification.py) provide feedback recording and comparison.

The included Doosan source at `src/doosan-robot2/` supplies the ROS packages built by colcon:

| Component | Responsibility |
| --- | --- |
| [dsr_bringup2](src/doosan-robot2/dsr_bringup2) | Launch descriptions, emulator lifecycle, and Gazebo/MoveIt connections |
| [dsr_common2](src/doosan-robot2/dsr_common2), [dsr_msgs2](src/doosan-robot2/dsr_msgs2) | DRFL SDK libraries, Python API, messages, services, and actions |
| [dsr_hardware2](src/doosan-robot2/dsr_hardware2), [dsr_controller2](src/doosan-robot2/dsr_controller2) | ros2_control hardware interface and vendor controller services |
| [dsr_description2](src/doosan-robot2/dsr_description2), [dsr_gazebo2](src/doosan-robot2/dsr_gazebo2) | Robot descriptions, meshes, simulator models, and launches |
| [dsr_moveit2](src/doosan-robot2/dsr_moveit2) | MoveIt configurations for M1013 and other supported models |
| [dsr_example2](src/doosan-robot2/dsr_example2), [dsr_tests](src/doosan-robot2/dsr_tests), [dsr_mobile_wbc2](src/doosan-robot2/dsr_mobile_wbc2) | Vendor examples, tests, and a mobile controller skeleton |

[m1013_joint_interface.py](src/utils/m1013_joint_interface.py) also contains a direct `ServojStream` sender and stop client. Current trajectory entry points destroy its servo publisher and use the action controller. Older prose in `materials/usage.txt` describing direct-servo trajectory execution is historical. Likewise, the [validation notes](src/trajectory_validation/README.md) describe a policy-gated workflow that is not wired into the current CLIs: they expose no `--safety-policy` argument and do not perform the live controller checks or automatic retiming described there.

## Configuration and limitations

| Location | Parameters and implications |
| --- | --- |
| [src/config.yaml](src/config.yaml) | Joint order, identified MDH constants/table, joint bounds, ros2_control caps, frame names, joint-state topic, and vendor controller name. Loaded at process startup. |
| [M1013 MoveIt joint limits](src/doosan-robot2/dsr_moveit2/dsr_moveit_config_m1013/config/joint_limits.yaml) | Source configuration for the shared planning bounds. Editing the shared YAML does not update MoveIt automatically. |
| [M1013 ros2_control description](src/doosan-robot2/dsr_description2/ros2_control/m1013.ros2_control.xacro) | Hardware interfaces and command caps; distinct from the MoveIt and URDF bounds. |
| [Vendor controller YAML](src/doosan-robot2/dsr_controller2/config/dsr_controller2.yaml) and [MoveIt controller mapping](src/doosan-robot2/dsr_moveit2/dsr_moveit_config_m1013/config/moveit_controllers.yaml) | Controller types, interfaces, update rate, joints, and action mapping used by bringup. Source changes require rebuilding the installed workspace. |
| CLI connection options | `mode`, `host`, `rt_host`, `port`, and `name` select the launch connection. Generic trajectories, circles, and helices accept `--controller-name` and `--trajectory-action`; these do not remap every endpoint. |

Defaults are `/joint_states`, `/dsr_controller2`, `/dsr_moveit_controller/follow_joint_trajectory`, and frames `base_link` / `link_6`. Joint-target and positioning publishers use the hard-coded `/dsr_moveit_controller/joint_trajectory` topic. Changing the launch namespace alone is insufficient to relocate all project interfaces.

Configured acceleration bounds are not measured actuator capabilities; no hardware jerk limits are supplied. The hardware plugin filters command writes and uses different SDK paths for virtual and real modes, so planned derivatives do not establish physical tracking performance. Feedback rate and TF traces likewise depend on their publisher and active robot model. Collision clearance, TCP/base calibration, tracking, and physical execution remain separate validation work.

## References and licence

- [Doosan ROS 2 repository](https://github.com/doosan-robotics/doosan-robot2) and the [included vendor documentation](src/doosan-robot2/README.md).
- [Docker Engine installation for Ubuntu](https://docs.docker.com/engine/install/ubuntu/), referenced by the vendor setup instructions.
- [Doosan manuals](materials/manuals), [Craig: Introduction to Robotics](materials/textbooks/introduction_to_robotics.pdf), and [Lynch and Park: Modern Robotics](materials/textbooks/MR.pdf).
- Project derivations and records in [materials/notes](materials/notes), research papers in [literature](literature), and demonstrations in [materials/screencasts](materials/screencasts).

Project code is distributed under [Apache License 2.0](LICENSE). Third-party code and reference materials retain their respective licences and rights.
