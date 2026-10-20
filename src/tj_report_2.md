# Trajectory Planning Repository Structure and Integration Report

Investigation date: 2026-10-21. Workspace: `/home/niranjanm/main/btp/2026BTP`. Investigated source: `/home/niranjanm/main/btp/2026BTP/src`.

**Scope and evidence:** This is a static, read-only investigation apart from this report. No project Python modules were imported, and no builds, launches, tests, installations, ROS CLI operations, emulator operations, or robot commands were performed. References such as `src/m1013/m1013_trajectory.py:224–253` are exact workspace-relative paths and source line ranges; prepend the workspace above to obtain the absolute path. `/opt/ros/jazzy/...` references are installed interface/header files read as text, not runtime observations. Line numbers describe the files at investigation time.

**Main finding:** The custom generators already return complete sampled trajectories, but `m1013_trajectory.py` currently streams individual `ServojStream` commands. The repository separately configures a standard `joint_trajectory_controller/JointTrajectoryController` named `dsr_moveit_controller`. A small adapter in the existing trajectory script can package the samples into one `control_msgs/action/FollowJointTrajectory` goal. This is a source-supported integration proposal, not proof of an active controller or successful robot execution.

The Doosan checkout is a separate Git repository on branch `jazzy`, commit `8e033f0`. Its M1013 `launch/start.launch.py` already has local modifications. The parent workspace already has a modified `materials/usage.txt` and an untracked `src/tj_report.md`; these were left untouched. Existing `build/`, `install/`, `log/`, and `__pycache__/` directories are historical artifacts, not evidence that the inspected source is currently built, loaded, or operational. The previous report was not used as evidence.

**Source integrity check:** SHA-256 comparisons before and after report creation matched for all 1,365 existing files enumerated under `src`, excluding Git metadata, generated build/install/log directories, Python caches, and this report. Parent and nested Git status also retained their pre-existing changes; this report was the only added file from the investigation.

## 1. Relevant Directory Tree

```text
/home/niranjanm/main/btp/2026BTP/src/
├── trajectory_planning/                         # Custom numerical generators
│   ├── lspb.py
│   └── cubic_bspline.py
├── m1013/                                      # Custom M1013 orchestration/kinematics
│   ├── m1013_trajectory.py
│   ├── m1013_inverse_kinematics.py
│   ├── m1013_mdh.py
│   └── m1013_mdh_parameter_identification.py
├── inverse_kinematics/                         # Custom IK implementations
│   ├── pieper_ik.py
│   └── jacobian_ik.py
├── utils/                                     # Custom ROS interfaces and helpers
│   ├── m1013_joint_interface.py
│   ├── joint_controller.py
│   ├── mdh.py
│   └── visual_point_grid.py
├── doosan-robot2/                              # Separate Doosan framework checkout
│   ├── dsr_bringup2/
│   │   ├── launch/
│   │   │   ├── dsr_bringup2_moveit.launch.py
│   │   │   ├── dsr_bringup2_rviz.launch.py
│   │   │   └── dsr_mobile_manipulator_dual_rviz.launch.py
│   │   ├── dsr_bringup2/
│   │   │   ├── controller_config.py
│   │   │   ├── utils.py
│   │   │   ├── run_emulator.py
│   │   │   └── moveit_connection.py
│   │   └── setup.py
│   ├── dsr_controller2/
│   │   ├── src/{dsr_controller2.cpp,dsr_joint_trajectory.cpp,dsr_control_node2.cpp}
│   │   ├── include/dsr_controller2/{dsr_controller2.hpp,dsr_joint_trajectory.hpp}
│   │   ├── config/dsr_controller2.yaml
│   │   ├── launch/dsr_moveit2.launch.py
│   │   ├── dsr_controller2_plugins.xml
│   │   ├── dsr_joint_trajectory_plugin.xml
│   │   └── CMakeLists.txt
│   ├── dsr_hardware2/src/dsr_hw_interface2.cpp
│   ├── dsr_common2/
│   │   ├── include/                             # Doosan DRFL API headers
│   │   ├── imp/DSR_ROBOT2.py                    # Broader vendor Python API
│   │   └── lib/jazzy/{x86_64,arm64}/libDRFL.a
│   ├── dsr_msgs2/
│   │   ├── msg/ServojStream.msg
│   │   ├── srv/MoveStop.srv
│   │   └── action/MovejH2r.action               # Different action from FollowJointTrajectory
│   ├── dsr_description2/
│   │   ├── launch/dsr_description.launch.py
│   │   ├── xacro/{m1013.urdf.xacro,macro.m1013.white.xacro,macro.m1013.blue.xacro}
│   │   ├── ros2_control/m1013.ros2_control.xacro
│   │   ├── urdf/m1013.urdf
│   │   └── rviz/{default.rviz,moveit.rviz}
│   ├── dsr_moveit2/dsr_moveit_config_m1013/
│   │   ├── launch/{start.launch.py,demo.launch.py,moveit.rviz}
│   │   ├── config/
│   │   │   ├── moveit_controllers.yaml
│   │   │   ├── ros2_controllers.yaml
│   │   │   ├── m1013.urdf.xacro
│   │   │   ├── m1013.ros2_control.xacro
│   │   │   ├── dsr.ros2_control.xacro
│   │   │   ├── dsr.srdf.xacro
│   │   │   └── {joint_limits,kinematics,ompl_planning,chomp_planning}.yaml
│   │   └── package.xml
│   ├── dsr_mobile_wbc2/
│   │   ├── include/dsr_mobile_wbc2/whole_body_controller.hpp
│   │   └── src/whole_body_controller.cpp
│   ├── dsr_example2/dsr_example/dsr_example/simple/test_action_movej_h2r.py
│   ├── dsr_tests/test/test_cli_dsr_system.py
│   └── {build,install,log}/                     # Pre-existing generated artifacts, omitted
├── tj_report.md                                # Pre-existing report, left untouched
└── tj_report_2.md                               # This investigation
```

This tree is deliberately limited to the arm trajectory integration and relevant examples. Other robot models, mobile/dual-arm configurations, Gazebo packages, meshes, and generated artifacts are omitted.

The four custom directories have Python modules but no local `package.xml`, `setup.py`, or `CMakeLists.txt`. They are not independently declared ROS 2 packages in the inspected source. Their imports require the `src` directory to be on Python's module search path. The framework packages have ROS manifests/build metadata; for example, `dsr_controller2/package.xml:3–4` identifies version `2.33.0`, and `dsr_moveit_config_m1013/package.xml:4–8` identifies a MoveIt configuration package. Framework location does not mean pristine upstream code: the local M1013 launch modification matters.

## 2. File-by-File Explanation

### 2.1 Custom source

| Exact workspace-relative file | Functions / lines | Purpose and relationship to trajectories |
|---|---|---|
| `src/trajectory_planning/lspb.py` | `_vector():4–16`, `_sample_times():19–21`, `plan():24–137` | NumPy-only linear-segment-with-parabolic-blends generator. Returns time, position, velocity, and acceleration arrays. Contains no ROS transport. |
| `src/trajectory_planning/cubic_bspline.py` | `_vector():4–16`, `_sample_times():19–21`, `_basis_values():24–76`, `plan():79–156` | NumPy-only clamped cubic B-spline generator and analytic first/second derivatives. Optional intermediate inputs are control points. |
| `src/m1013/m1013_trajectory.py` | `load_planner():23–29`, `solve_pose():111–125`, `target_pose():129–136`, `cartesian_path():140–189`, `validate_trajectory():193–220`, `execute_trajectory():224–253`, `main():256–370` | Main custom generation/execution entry point. Selects planner, reads measured joints, builds a joint or Cartesian-derived trajectory, validates it, then streams samples. |
| `src/utils/m1013_joint_interface.py` | `M1013JointInterface:13–105`, `__init__():19–57`, `_six_values():59–71`, `send_joint_positions():73–89`, `stop():91–105` | ROS node that subscribes to measured joint states, publishes vendor servo commands, and calls the vendor stop service. Reuses three `JointController` methods through class-level aliases at lines 15–17; it does not inherit from `JointController`. |
| `src/utils/joint_controller.py` | `JointController.__init__():17–60`, `joint_state_callback():63–70`, `validate_joint_angles():73–93`, `move_robot():122–153`, `get_joint_angles():163–178`, `get_end_effector_matrix():201–234` | Separate single-target `JointTrajectory` publisher, ordered joint-state reader, position-limit validator, and TF helper. Its message building is reusable but currently produces only one target point and no action goal. |
| `src/m1013/m1013_inverse_kinematics.py` | `MDH_VALUES:17–23`, `forward_kinematics():39–43`, `rpy_to_rotation():62–88`, `nearest_equivalent():102–106`, `print_joints():117`, `main():240` | Supplies identified geometry, FK, orientation conversion, angle unwrapping, and output helpers used by the trajectory entry point. Its own executable workflow commands a target through `JointController.move_robot()` at lines 342–345; this is not the sampled trajectory workflow. |
| `src/m1013/m1013_mdh.py` | symbolic definitions:5–24, FK construction:28–39, top-level file write:42–47 | Symbolic modified-DH model. **Importing this module writes `materials/m1013_mdh.md`**, even when imported indirectly through the trajectory script. This side effect is why no project imports were used in this investigation. |
| `src/utils/mdh.py` | `MDHLink:3`, transform helpers:12–45, `matrix():48–54` | Symbolic link transform construction, supporting FK and calibration rather than ROS execution. |
| `src/inverse_kinematics/pieper_ik.py` | `_nearest_angle():6`, `_rotation_03():11`, `_wrist_solutions():25`, `solve():55–139` | Closed-form pose IK. Receives a 4×4 pose, six reference angles, and geometry; returns `(solution, iterations, converged)`. Selects the equivalent branch nearest the reference. This is the IK solver directly used by `m1013_trajectory.py`. |
| `src/inverse_kinematics/jacobian_ik.py` | `_jacobian():5–14`, `solve():18–37` | Position-only numerical pseudoinverse IK. Available to the separate IK script, but not selected by the trajectory script's `solve_pose()`. |
| `src/m1013/m1013_mdh_parameter_identification.py` | equation/solution helpers:51,68,129,143,167; `main():252`; motion loop:283–305 | Calibration workflow that commands random targets, reads joint states and TF, and estimates MDH parameters. Not a trajectory sender and not appropriate as a read-only validation tool. |
| `src/utils/visual_point_grid.py` | `RvizPointGrid.__init__():17–42`, `_build_grid():57–64`, `_process_feedback():121–145`, `_publish_selected_point():149–156` | RViz interactive Cartesian target grid. Publishes `geometry_msgs/PointStamped` on `/ik_grid/selected_point`; it does not publish trajectories. No subscription to this point topic was found in `m1013_trajectory.py`; its targets come from CLI arguments. |

### 2.2 Framework source and configuration

| File | Relevant lines / functions | Role |
|---|---|---|
| `src/doosan-robot2/dsr_bringup2/launch/dsr_bringup2_moveit.launch.py` | `include_launch_description():28–58`, arguments:60–75 | Chooses `dsr_moveit_config_<model>/launch/start.launch.py`; defaults to model `m1013` and an empty namespace. |
| `src/doosan-robot2/dsr_moveit2/dsr_moveit_config_m1013/launch/start.launch.py` | `generate_robot_description_action():37–83`, `rviz_and_move_group_fn():85–169`, `control_node_fn():172–188`, `generate_launch_description():205–355` | Builds the actual hardware URDF, selects controller YAML, creates controller manager/state publisher, requests controller spawns, then starts MoveGroup and RViz. This file has pre-existing local modifications. |
| `src/doosan-robot2/dsr_controller2/config/dsr_controller2.yaml` | controller types:1–23, vendor controller:26–40, trajectory controller:79–93 | Shared controller-manager configuration used by the inspected M1013 start launch when no model override exists. Defines `dsr_moveit_controller` as the standard JTC plugin. |
| `src/doosan-robot2/dsr_moveit2/dsr_moveit_config_m1013/config/moveit_controllers.yaml` | 3–19 | MoveIt controller-manager mapping: controller name, six joints, `FollowJointTrajectory`, action suffix, default selection. This config does not create a controller by itself. |
| `src/doosan-robot2/dsr_moveit2/dsr_moveit_config_m1013/config/ros2_controllers.yaml` | 2–27 | Separate generated/demo controller configuration: 10 Hz, position-only command interface, nonzero final velocity allowed. It is not the YAML explicitly passed to controller manager by the inspected `start.launch.py`. |
| `src/doosan-robot2/dsr_controller2/src/dsr_controller2.cpp` | `on_init():90–108`, interface declarations:110–122, `on_activate():313`, servo callback:2263–2276, subscription:2390, stop service:2435, `update():2757–2761` | Vendor service/stream controller using a shared Doosan DRFL instance. It is not the standard JTC implementation. |
| `src/doosan-robot2/dsr_controller2/dsr_controller2_plugins.xml` | 1–9 | Maps `dsr_controller2/RobotController` to `dsr_controller2::RobotController`. |
| `src/doosan-robot2/dsr_hardware2/src/dsr_hw_interface2.cpp` | RT initialization:298–323, `export_state_interfaces():335–351`, `export_command_interfaces():353–368`, `read():371–414`, `positionCommandRunning():416–422`, `write():426–566` | ros2_control hardware interface: measured state in radians; command conversion to vendor units; real versus virtual API dispatch. |
| `src/doosan-robot2/dsr_description2/xacro/m1013.urdf.xacro` | visuals:34–42, control include:54–73 | Model used by the start launch's description-generation helper. Selects `DRHWInterface` through the description package's control xacro for non-Gazebo use. |
| `src/doosan-robot2/dsr_description2/ros2_control/m1013.ros2_control.xacro` | plugin/parameters:17–26, joint interfaces:29–104 | Hardware system declaration with position/velocity command and state interfaces for all six joints. |
| `src/doosan-robot2/dsr_moveit2/dsr_moveit_config_m1013/config/m1013.urdf.xacro` | 13–19 | Generated configuration model including its local mock-control xacro. Distinct from the hardware description injected by `start.launch.py`. |
| `src/doosan-robot2/dsr_moveit2/dsr_moveit_config_m1013/config/m1013.ros2_control.xacro` | 3–16,18–51 | Mock `GenericSystem` with position commands and position/velocity states. Suitable as a future isolated test target, subject to validating the full demo configuration. |
| `src/doosan-robot2/dsr_moveit2/dsr_moveit_config_m1013/config/dsr.ros2_control.xacro` | macro:4, mock plugin:9 | Another mock-control macro named `dsr_moveit_ros2_control`. The M1013 config URDF explicitly includes `m1013.ros2_control.xacro`, not this file. |
| `src/doosan-robot2/dsr_moveit2/dsr_moveit_config_m1013/launch/moveit.rviz` | marker display:45–56, trajectory display:57–117, MotionPlanning:183 onward, second trajectory topic:260 | Existing trajectory animation and MoveIt planning-scene UI configuration. |
| `src/doosan-robot2/dsr_description2/launch/dsr_description.launch.py` | `generate_launch_description():65–96` | Description-only RViz/state-publisher/joint-state-GUI launch; its returned node list contains no controller manager or robot command node. |
| `src/doosan-robot2/dsr_bringup2/launch/dsr_bringup2_rviz.launch.py` | controller manager:122–128, state publisher:130–149, spawners:179–191, returned nodes:208–215 | Vendor bringup with RViz. Spawns the state broadcaster and vendor controller, but not `dsr_moveit_controller`. Merely choosing an RViz bringup does not establish an FJT server. |
| `src/doosan-robot2/dsr_controller2/src/dsr_joint_trajectory.cpp` | subscription:90–103, interpolation:129–157, `update():159–183` | Separate legacy/custom topic-driven trajectory controller. Not the implementation of `dsr_moveit_controller`; see section 7 for limitations. |
| `src/doosan-robot2/dsr_bringup2/dsr_bringup2/moveit_connection.py` | `Moveit2Follower:29`, `listener_callback():86–100` | Planning-scene-to-`MoveJoint` bridge. It does not transmit complete timed trajectories, and is not in the inspected single-arm start launch's node list. |
| `src/doosan-robot2/dsr_mobile_wbc2/src/whole_body_controller.cpp` | client/server:175–184, `execute():323–421`, `build_arm_goal():634–690` | Existing C++ FJT server/client forwarding implementation for a mobile/whole-body use case. Reusable as a reference, unnecessary infrastructure for one stationary M1013. |

## 3. Existing Trajectory Generation Architecture

### 3.1 Common generator contract

Both generators accept numeric scalar/vector endpoints `q0`, `qf`, positive finite `duration` and `dt`, and return a dictionary:

| Key | Shape | Joint-space interpretation |
|---|---|---|
| `t` | `(N,)` | Seconds relative to trajectory start, including zero and exact requested duration. |
| `q` | `(N,D)` | Position samples; radians for the M1013 joint-space workflow. |
| `qd` | `(N,D)` | First time derivative; radians/second in joint space. |
| `qdd` | `(N,D)` | Second time derivative; radians/second² in joint space. |

The algorithms themselves are dimension- and unit-agnostic, not intrinsically six-axis robot planners. They use `np.arange(0, duration, dt)` and append `duration`, so the last interval can be shorter than `dt` (`lspb.py:19–21`; `cubic_bspline.py:19–21`). With `dt >= duration`, the output still contains start/end samples. Their `_vector()` functions normalize scalars and reject empty, multidimensional, or nonfinite endpoints. Neither performs collision checking, model-based limit checking, or automatic retiming.

### 3.2 LSPB

Exact signature: `plan(q0, qf, duration, dt, blend_time=None, acceleration=None)` at `src/trajectory_planning/lspb.py:24`.

- Endpoint dimensions must match; duration and timestep must be positive finite values (lines 25–38).
- Choose either `blend_time` or positive acceleration magnitude, not both (40–41).
- Without either option, each axis uses blend duration `T/4` (73–90). A scalar blend is expanded across dimensions; a vector must match the endpoint shape, with every blend in `(0,T/2]`.
- Acceleration mode accepts a scalar or per-axis vector. It checks the feasibility relation `a >= 4*abs(qf-q0)/T²` and computes each moving axis's blend time using the quadratic relation (47–72). Stationary axes retain zero motion.
- For each axis, signed acceleration is `(qf-q0)/(tb*(T-tb))`, and cruise velocity is `acceleration*tb` (92–93).
- Nested loops evaluate acceleration, cruise, and deceleration segments at every sample (101–127). Final position is explicitly set to `qf` and final velocity to zero (129–130).
- Acceleration is piecewise constant and discontinuous at blend boundaries. The final `qdd` is not explicitly forced to zero; its value follows the selected segment branch. A controller adapter must not assume all endpoint derivatives vanish.

The stock CLI only passes the four shared arguments, so it uses the default blend rule; there are currently no trajectory CLI options for `blend_time` or `acceleration` (`m1013_trajectory.py:319–324,339–344`).

### 3.3 Cubic B-spline

Exact signature: `plan(q0, qf, duration, dt, points=None)` at `src/trajectory_planning/cubic_bspline.py:79`.

- Shared endpoint/time checks appear at lines 80–93. Optional `points` are converted into a finite `(K,D)` control-point array (95–110).
- Controls are `[q0,q0,intermediate...,qf,qf]`, with degree 3 and clamped knots containing four zeros/four ones plus uniformly spaced interior knots (112–127).
- `_basis_values(value, knots, degree)` builds basis values and analytic first/second derivatives recursively (24–76).
- Evaluation uses normalized time `u=t/T`, divides derivatives by `T` and `T²`, and evaluates the final endpoint just below one with `np.nextafter` (134–144).
- Start/end positions and velocities are explicitly corrected to exact endpoints and zero velocity (146–149). Endpoint accelerations are not forced to zero.
- The intermediate values are **control points, not guaranteed interpolated waypoints**. No ROS message or robot command is generated here.

The common trajectory CLI does not pass `points`, so normal B-spline selection uses no intermediate controls (`m1013_trajectory.py:319–324,339–344`).

### 3.4 How the M1013 script uses both algorithms

1. `load_planner(name)` dynamically imports `trajectory_planning.<name>` and returns its `plan` function (`m1013_trajectory.py:23–29`). Default planner is `lspb` (259–263); selecting `cubic_bspline` uses the same orchestration.
2. `M1013JointInterface` provides current measured joints (307,313–315). CLI joint targets are supplied in degrees and converted to radians before generation (317–324).
3. For a Cartesian target in default `--space joint`, `target_pose()` sets translation in metres and preserves the current orientation unless optional RPY degrees are supplied; `solve_pose()` finds one joint target, then the generator interpolates joints (129–136,325–344).
4. In `--space cartesian`, `cartesian_path()` constructs six-dimensional coordinates `[x,y,z,rotation_vector_x,rotation_vector_y,rotation_vector_z]`, interpolates them, then solves every pose using the previous solution as reference (140–167). Rotation-vector helpers are at lines 33–107. A nearest equivalent rotation vector reduces representation jumps, but this is not a complete singularity/collision-handling planner.
5. Cartesian-derived joint velocities and accelerations are calculated using `np.gradient` over the returned timestamps, rather than using the generator's Cartesian derivatives (169–188). Endpoint joint velocities are not explicitly reset to zero here; acceptance by an FJT controller must therefore be assessed separately from the joint-space LSPB case.
6. `validate_trajectory()` requires `t/q/qd/qdd`, at least two increasing times, finite arrays, shape `(N,6)`, and per-sample joint position validation (193–220). It does not check velocity/acceleration limits, collision clearance, time starting at zero/nonnegative time, joint-state age, or agreement with a planning scene.
7. After validation, `main()` always executes (346–354). There is no existing preview-only or dry-run branch.

## 4. Current Trajectory Execution Pipeline

### 4.1 Custom sampled servo path: confirmed implementation

```text
CLI target + latest measured joints
  -> selected plan() -> {t,q,qd,qdd}
  -> validate_trajectory()
  -> execute_trajectory(): Python wall-clock scheduling
  -> M1013JointInterface.send_joint_positions()
  -> dsr_msgs2/msg/ServojStream
  -> /<namespace>/dsr_controller2/servoj_stream
  -> dsr_controller2::RobotController servo callback
  -> Drfl->servoj(...)
  -> vendor controller / robot or emulator, depending on configured connection
```

`execute_trajectory()` starts a monotonic clock, skips publishing sample zero, and sends sample `i` at planned time `t[i-1]` with duration `t[i]-t[i-1]` (`m1013_trajectory.py:224–248`). Afterward it waits for the nominal final time (250–253). Late deadlines are not corrected through feedback; already-late samples can be sent without sleeping. `rclpy.spin_once()` is called after each publication.

`send_joint_positions()` validates six positions, velocities, accelerations, and positive duration; converts positions from radians to degrees; converts velocities/accelerations to **absolute magnitudes** in degrees-based units; and publishes with `mode=0` (`m1013_joint_interface.py:73–89`). `ServojStream.msg:6–10` declares its fields and identifies mode zero as `DR_SERVO_OVERRIDE`, mode one as `DR_SERVO_QUEUE`.

The vendor subscription uses depth 20 (`dsr_controller2.cpp:2390`). Its callback copies the arrays and directly calls `Drfl->servoj(...)` (2263–2276). It does not return per-sample acceptance or completion information to this publisher. `main()` printing `motion complete` establishes only that its execution function returned, not that the robot reached the target.

The default vendor controller prefix is `/dsr_controller2` (`m1013_trajectory.py:296`; `m1013_joint_interface.py:47–57`). With a controller namespace, an explicit full prefix is needed. The server constructs a relative prefix from its node name and resolves it in its node namespace (`dsr_controller2.cpp:313–318`).

On interruption or error after `motion_started=True`, the script calls `node.stop()` (`m1013_trajectory.py:352–366`). That method requests `MoveStop(stop_mode=1)` and waits for the service response (`m1013_joint_interface.py:91–105`). The service callback calls `Drfl->stop(...)` (`dsr_controller2.cpp:750–753,2435`). The service definition describes mode one as quick stop (`dsr_msgs2/srv/MoveStop.srv:6–11`). No actual stop behavior was exercised.

### 4.2 Existing complete-trajectory controller path: separately configured

```text
MoveIt trajectory execution OR another compatible action client
  -> control_msgs/action/FollowJointTrajectory
  -> /<namespace>/dsr_moveit_controller/follow_joint_trajectory
  -> standard joint_trajectory_controller/JointTrajectoryController
  -> ros2_control joint position/velocity command interfaces
  -> dsr_hardware2::DRHWInterface::write()
  -> real: m_Drfl.servoj_rt(...)
     virtual: m_Drfl.amovej(...)
```

This path is supported by the shared controller YAML, the MoveIt mapping, and the hardware source. `dsr_moveit_controller` does **not** call the `dsr_controller2/servoj_stream` topic as its downstream transport. Both controllers can exist in the same manager because `dsr_controller2` declares empty individual command/state interface lists (`dsr_controller2.cpp:110–122`); its `update()` simply returns OK (2757–2761). They share access to the vendor connection, however, so empty ros2_control claims do not arbitrate simultaneous direct DRFL commands. A future action workflow must not also run the sample-stream sender.

The alternate `JointController.move_robot()` path publishes a one-point `JointTrajectory` directly to `/dsr_moveit_controller/joint_trajectory` (`joint_controller.py:20–25,122–149`). This is a command topic, not a visualization topic. It neither sends the full output of `lspb.plan()` nor monitors an FJT result.

### 4.3 Hardware behavior and limits of the architecture claim

- `DRHWInterface` exports position/velocity state and command buffers (`dsr_hw_interface2.cpp:335–368`). In real mode `read()` uses `read_data_rt()` and converts actual position/velocity from degrees to radians (374–387). In virtual mode it reads `GetCurrentPose()` and updates positions; that branch does not update the velocity vector (389–401).
- Real initialization attempts an RT connection, starts RT control, and sets vendor velocity/acceleration limits (298–323). This demonstrates prerequisites in source, not a working connection.
- `write()` skips cycles outside timing bounds (449–496). Commands are sent only when total absolute position-command change reaches `0.0001` (`positionCommandRunning():416–422`, branch:501). Thus the hardware layer is not an unconditional sample-for-sample relay.
- Real writes convert position/velocity to degrees, pass an all-zero acceleration vector, and use `servoj_rt` with a duration based on measured CPU loop time multiplied by 20 (509–534). Virtual writes call `amovej` with fixed velocity/acceleration arrays of 70 (536–540). Consequently supplying `qdd` in an FJT message does not imply those accelerations reach the real vendor API unchanged, and virtual motion is not proof of real-time tracking fidelity.

## 5. Doosan ROS 2 Jazzy Controller Integration

### 5.1 What is present locally

The checkout branch is `jazzy`; its README names Jazzy packages and the Jazzy branch (`src/doosan-robot2/README.md:27–31,47–57`). Local installed manifests identify `joint_trajectory_controller` 4.40.1, `ros2_control` 4.48.0, and `control_msgs` 5.9.0 (`/opt/ros/jazzy/share/<package>/package.xml:4`, with control_msgs at line 5). These are inspected local versions, not claims about the latest available versions or the currently running environment.

The standard JTC source is an external dependency, not a controller implemented in the custom Python directories. Its installed header exposes FJT action server state, action callbacks, a trajectory topic callback, and validation methods (`/opt/ros/jazzy/include/joint_trajectory_controller/joint_trajectory_controller/joint_trajectory_controller.hpp:178–241`). The repository config selects that plugin at `dsr_controller2/config/dsr_controller2.yaml:9–10`.

### 5.2 Exact interface contract

| Interface | Evidence / content |
|---|---|
| `trajectory_msgs/msg/JointTrajectory` | `/opt/ros/jazzy/share/trajectory_msgs/msg/JointTrajectory.msg:1–11`: header, ordered joint names, array of points. |
| `trajectory_msgs/msg/JointTrajectoryPoint` | `/opt/ros/jazzy/share/trajectory_msgs/msg/JointTrajectoryPoint.msg:5–26`: positions in radians for revolute joints; velocities in rad/s; accelerations in rad/s²; optional effort; `time_from_start` duration. |
| `control_msgs/action/FollowJointTrajectory` | `/opt/ros/jazzy/share/control_msgs/action/FollowJointTrajectory.action:1–30`: goal trajectory and tolerances; 33–49: result code/error string; 52–61: desired, actual, error feedback. |
| MoveIt controller mapping | `src/doosan-robot2/dsr_moveit2/dsr_moveit_config_m1013/config/moveit_controllers.yaml:3–19`: `MoveItSimpleControllerManager`, `dsr_moveit_controller`, six joints, action suffix `follow_joint_trajectory`. |

Expected action names derived from this configuration are `/dsr_moveit_controller/follow_joint_trajectory` for an empty namespace, or `/dsr01/dsr_moveit_controller/follow_joint_trajectory` for namespace `dsr01`. The corresponding command topic is `<controller-prefix>/joint_trajectory`. These are resolved configuration expectations; no ROS graph was queried. Action feedback is available through the action protocol; clients should not treat an accepted goal as successful execution.

### 5.3 Which configuration the M1013 start launch actually selects

`generate_robot_description_action()` checks a model-specific `dsr_controller2_<model>.yaml`, falling back to shared `dsr_controller2.yaml`, or uses the dynamic helper when requested (`start.launch.py:37–83`). There is no `dsr_controller2_m1013.yaml` in the inspected controller config directory. The shared YAML sets 100 Hz and claims **position and velocity** commands/states for `dsr_moveit_controller` (`dsr_controller2.yaml:1–10,79–93`).

`control_node_fn()` passes that selected YAML and the hardware robot description to `controller_manager/ros2_control_node` (`start.launch.py:172–188`). It does not load `dsr_moveit_config_m1013/config/ros2_controllers.yaml`, whose 10 Hz/position-only settings belong to a separate configuration path. Editing that generated config alone would not change this start launch's controller-manager parameters.

`rviz_and_move_group_fn()` loads `config/moveit_controllers.yaml` for MoveIt trajectory execution, then overrides MoveGroup's robot description with the launch-generated hardware description (`start.launch.py:95–111`). RViz similarly receives the override (113–119). Do not mistake the builder's generated mock-model config for the final description passed by this launch.

The launch requests this sequence: broadcaster spawner, vendor controller spawner, trajectory controller spawner, then MoveGroup/RViz (`start.launch.py:259–339`). Its handlers trigger on **process exit**, with no return-code check. Messages claiming a controller is active are not evidence of successful activation. The plain RViz bringup spawns only the first two controllers (`dsr_bringup2_rviz.launch.py:179–215`).

Other static caveats:

- The wrapper defaults model to `m1013` and namespace to empty (`dsr_bringup2_moveit.launch.py:60–69`); the M1013 start file itself surprisingly defaults model to `a0509` (`start.launch.py:207–216`). Reusing the wrapper's model selection matters.
- The start file reads `gui` at line 88, but unconditionally creates/returns RViz at lines 151–169. Its comments about optional RViz do not match that behavior.
- It writes a temporary RViz configuration with adjusted Move Group namespace, but passes `rviz_full_config`, not `tmp_rviz_path`, to RViz (`start.launch.py:132–156`). Namespace correction therefore is not applied by that code.
- `adjust_dsr_controller_yaml()` checks controller names at the YAML top level (`controller_config.py:26–53`), while the shared YAML nests them under `/**`. Its joint replacement logic does not descend into that wildcard wrapper. This does not change the six stock M1013 names, but dynamic configuration should not be assumed correct for other layouts.
- The M1013 manifest comments out an explicit JTC execution dependency (`package.xml:39–43`). Local installed headers show it exists here; the manifest/configuration alone does not guarantee availability elsewhere.

### 5.4 Can the custom generators connect?

**Yes at the data/interface level, conditionally at runtime.** Their joint-space arrays already contain the names/order-compatible six-axis samples and derivatives needed to build an FJT goal. No planner rewrite, new controller plugin, MoveIt planning request, or `dsr_controller2.cpp` change is needed for a first adapter. A direct action client can use the controller without asking MoveGroup to generate a new plan.

Required runtime conditions remain unverified: correct selected overlay/package versions, active correctly named JTC, correct hardware or isolated mock target, matching joint/state endpoints, usable measured start state, and acceptable controller tolerances. Sending custom data directly to JTC also bypasses MoveIt's collision checks and planning/retiming adapters. Existing validation is not equivalent to MoveIt validation.

Default JTC parameters inspected locally require all joints and zero final velocity unless configured otherwise (`/opt/ros/jazzy/include/joint_trajectory_controller/joint_trajectory_controller_parameters.hpp:78–85`). The shared hardware YAML does not override that final-velocity option. Joint-space LSPB and B-spline explicitly end at zero velocity; Cartesian-derived joint trajectories may not. This is a concrete reason to make the first integration joint-space LSPB.

## 6. RViz Visualization Architecture

### 6.1 Measured-state robot model

```text
Doosan actual joints / emulator pose
  -> DRHWInterface::read(): radians in state interfaces
  -> joint_state_broadcaster
  -> sensor_msgs/msg/JointState on resolved joint_states topic
  -> robot_state_publisher + robot_description
  -> TF / static TF
  -> RViz robot model and MoveIt scene state
```

This chain is supported by the hardware `read()`/export methods, broadcaster type configuration (`dsr_controller2.yaml:6–7`), broadcaster spawning (`start.launch.py:259–269`), and robot-state-publisher creation (`start.launch.py:244–254`). Installed primary headers document that `JointStateBroadcaster` publishes state interfaces as `joint_states` and `dynamic_joint_states` (`/opt/ros/jazzy/include/joint_state_broadcaster/joint_state_broadcaster/joint_state_broadcaster.hpp:43–63`) and that `robot_state_publisher` uses URDF and joint-state callbacks to publish transforms and robot description (`/opt/ros/jazzy/include/robot_state_publisher/robot_state_publisher/robot_state_publisher.hpp:81–121,149–158`). RViz's RobotModel reads the model/TF; it does not itself execute a joint trajectory.

The ordinary model RViz configuration uses `robot_description` with transient-local durability and fixed frame `base_link` (`src/doosan-robot2/dsr_description2/rviz/default.rviz:46–57,104–114`). The custom joint readers use absolute `/joint_states` and reorder by names, not message array order (`joint_controller.py:47–70`; `m1013_joint_interface.py:40–45`). They cache positions without checking the message timestamp (`joint_controller.py:63–70,163–178`).

**Namespace qualification needs care.** The installed broadcaster's `use_local_topics` default is false (`/opt/ros/jazzy/include/joint_state_broadcaster/joint_state_broadcaster_parameters.hpp:73`); a namespaced controller manager does not by itself prove a namespaced joint-state topic. The shared YAML does not set this parameter. Conversely the robot-state-publisher node is namespaced by the launch, and its subscription resolution/remappings must agree with the broadcaster. No live topic-resolution or TF checks were performed. Preserve `/joint_states` only where it matches the selected configuration; otherwise use an explicit remapping after confirming the topology. Do not infer a working state pipeline solely from controller namespaces.

### 6.2 Existing visualization topics

| Configured topic | Type / role | Exact source |
|---|---|---|
| `display_planned_path` | `moveit_msgs/msg/DisplayTrajectory`; planned-path animation, not a command interface. Relative topic: resolve according to RViz namespace/remappings. | `dsr_moveit_config_m1013/launch/moveit.rviz:57–117,260` under `src/doosan-robot2/dsr_moveit2/`; also `src/doosan-robot2/dsr_description2/rviz/moveit.rviz:118,270`. |
| `monitored_planning_scene` | `moveit_msgs/msg/PlanningScene`; scene/current-state updates. | `src/doosan-robot2/dsr_moveit2/dsr_moveit_config_m1013/launch/moveit.rviz:118–123,280`. |
| `/rviz_visual_tools` | `visualization_msgs/msg/MarkerArray` display configuration; no custom trajectory publisher found. | Same M1013 RViz file:45–56. |
| `/ik_grid/selected_point` | `geometry_msgs/msg/PointStamped`; custom target selection, not a time-parameterized path. | `src/utils/visual_point_grid.py:34–39,149–156`. |

The installed `DisplayTrajectory.msg` declares `model_id`, `RobotTrajectory[] trajectory`, and `RobotState trajectory_start` (`/opt/ros/jazzy/share/moveit_msgs/msg/DisplayTrajectory.msg:1–12`). `RobotTrajectory.msg:1–2` wraps a `JointTrajectory` plus an optional multi-DOF trajectory. No custom Python `DisplayTrajectory` publisher was found in the inspected source. A configured RViz subscription is not proof that messages are being published.

### 6.3 Proposed preview without robot movement

Use the same future trajectory-to-message conversion as execution, but put the resulting `JointTrajectory` inside a `moveit_msgs/RobotTrajectory`, append it to a `moveit_msgs/DisplayTrajectory`, and populate `trajectory_start.joint_state` with the corresponding initial state and joint names. Use the matching robot model ID (`m1013`) and preserve other required joints, such as gripper state, when present. Publish only to the topic selected by the existing RViz Trajectory display, normally `/display_planned_path` in the root namespace.

This would animate the planned robot independently of the measured robot. It does not require an FJT goal, a servo-stream publication, a command-topic publication, or fabricated measured `/joint_states`. A preview branch must return before `motion_started=True`, `execute_trajectory()`, and command-related error cleanup. The current script has no such branch (`m1013_trajectory.py:346–366`), so this is a proposed addition, not an existing capability.

For a preview with no hardware connection, use an isolated description/RViz arrangement with the MoveIt Trajectory display. `dsr_description.launch.py:65–96` provides a useful description-only reference, but its default RViz file has a RobotModel rather than a trajectory display. The existing MoveIt RViz configuration supplies the needed display, subject to its plugin dependencies. Its joint-state GUI is optional for a future preview arrangement and is not needed to transmit the sampled path itself. The broader hardware bringup launches are not required merely to animate a `DisplayTrajectory`.

Do not use `/monitored_planning_scene` as the custom preview transport: the separate `Moveit2Follower.listener_callback()` reads scene robot state and issues `MoveJoint` requests (`moveit_connection.py:86–100`). It is not started by the inspected single-arm start file, but would turn scene updates into commands if separately enabled. Its joint-state republishing body is commented out (67–81), despite an allocated publisher (56–60). Neither that bridge nor command topics should be repurposed for preview.

## 7. Available Reusable Components

| Component | Reuse | Limitation / decision |
|---|---|---|
| `lspb.plan()` / `cubic_bspline.plan()` | Keep existing generation and common array contract. | No ROS changes needed. Start with joint-space LSPB. |
| `m1013_trajectory.validate_trajectory()` | Preserve shape, time-order, finiteness, and per-sample position checks. | Add adapter-specific timestamp requirements if needed; no collision or derivative-limit certification exists. |
| `M1013JointInterface` + aliased `JointController` methods | Reuse joint ordering, position limits, measured start state, and existing vendor-stop access. | Merely constructing its servo publisher does not publish commands. Its `stop()` is a direct vendor stop, not action cancellation. |
| `JointController.move_robot():122–149` in `src/utils/joint_controller.py` | Shows names, radians, `JointTrajectoryPoint`, and duration fields. | Must generalize from one target to all samples; the current method publishes a command topic and has no action result. Do not call it once per sample. |
| Existing JTC / MoveIt mapping | Reuse `/dsr_moveit_controller/follow_joint_trajectory` with a full namespace override. | Standard JTC already handles a complete message; active server still needs later verification. MoveGroup/RViz is not required for a direct client. |
| `WholeBodyController` FJT forwarding | `src/doosan-robot2/dsr_mobile_wbc2/src/whole_body_controller.cpp:175–184,358–418,634–690` demonstrates FJT client/server creation, complete point-array copying, send/result handling, and cancellation forwarding. | C++ mobile/base filtering is unnecessary for the proposed Python adapter. Do not add a whole-body controller just to send six arm joints. |
| `MovejH2rActionClient` Python pattern | `src/doosan-robot2/dsr_example2/dsr_example/dsr_example/simple/test_action_movej_h2r.py:11–65` demonstrates `ActionClient`, goal acceptance, asynchronous results, feedback, and cancellation. | Uses a different vendor action and different result fields. Adapt lifecycle concepts; do not copy its `MovejH2r` message/result assumptions. |
| Existing FJT launch payload | `src/doosan-robot2/dsr_bringup2/launch/dsr_mobile_manipulator_dual_rviz.launch.py:444–454` contains an FJT goal with positions and `time_from_start`; equivalent dual-model examples exist. | This is a real motion invocation embedded in a launch, with 12 joint names and one point. It was read only and must not be executed as an investigation check. |
| Existing RViz trajectory displays | `src/doosan-robot2/dsr_moveit2/dsr_moveit_config_m1013/launch/moveit.rviz:57–117,260`. | Reuse for future display-only publication; no need to change robot commands. |
| Generated M1013 mock configuration | `config/m1013.urdf.xacro:13–19`, `config/m1013.ros2_control.xacro:3–16`, `config/ros2_controllers.yaml:2–27`, `launch/demo.launch.py:23–25`, all under `src/doosan-robot2/dsr_moveit2/dsr_moveit_config_m1013/`. | Potential later isolated validation target; the helper-generated demo launch was not executed or fully expanded, so its operation is unproven. |

The separate legacy `dsr_joint_trajectory` plugin is **not** the recommended reusable controller:

- It subscribes only to `~/joint_trajectory` in the inspected implementation (`src/doosan-robot2/dsr_controller2/src/dsr_joint_trajectory.cpp:90–103`); no FJT server appears there.
- `interpolate_point()` uses `point_2` on both sides of both interpolation expressions (136,140–141). `interpolate_trajectory_point()` derives an index from total length/time rather than each point's timestamp (149–156). These are concrete reasons not to assume timing fidelity.
- Its library creation and installation are commented out, while plugin XML export remains (`dsr_controller2/CMakeLists.txt:63–81,108–115`). A declared plugin entry does not establish a built usable library.

Likewise, `dsr_controller2/launch/dsr_moveit2.launch.py` contains older launch references to `config/m1013.srdf`, `config/controllers.yaml`, `fake_controllers.yaml`, and `start_positions.yaml` (65,80,132–138), which are absent from the current M1013 config directory. Its `dsr_control_node2` target is commented out in current CMake (43–47). That older launch is not the preferred integration reference.

## 8. Files Requiring Modification

**Nothing below was implemented.** This section distinguishes the minimum proposed patch from optional follow-on organization and unrelated issues.

### 8.1 Smallest proposed execution patch: one existing file

**`/home/niranjanm/main/btp/2026BTP/src/m1013/m1013_trajectory.py`**

| Current location | Proposed change |
|---|---|
| imports:3–19 | Add `rclpy.action.ActionClient`, `control_msgs.action.FollowJointTrajectory`, trajectory message types, and the duration/status types needed by the adapter. |
| `execute_trajectory():224–253` | Replace the Python sample-scheduling/servo loop with conversion of the complete validated trajectory and one action-goal lifecycle. Keep the node's existing joint-state/validation functionality. A small pure conversion helper can live in this same file. |
| CLI and node setup:294–307 | Add an explicit full action endpoint option, e.g. proposed `--trajectory-action` defaulting to `/dsr_moveit_controller/follow_joint_trajectory`. Keep `--controller-name` meaning the vendor controller prefix for stop service access; do not silently reinterpret it as the trajectory controller. |
| success/error handling:346–370 | Pass the action endpoint, wait for a successful terminal result before printing success, and coordinate action cancellation/termination with the existing direct-stop policy on interruption or failure. Rejection or unavailable server must not produce success or fallback to streamed motion. |

This one-file minimum is possible because `M1013JointInterface` already supplies the measured starting state and limit checks. Its existing `send_joint_positions()` simply remains unused by the action path. No new ROS package, executable, controller, or launch file is needed for this first sender when the existing correctly configured JTC is available.

### 8.2 Optional second file, if transport ownership is deliberately moved later

`/home/niranjanm/main/btp/2026BTP/src/utils/m1013_joint_interface.py:19–57,73–105` could instead own a `send_trajectory()` action client and goal handle. Then the trajectory script would delegate execution/cancellation. That is a reasonable two-file organization, but it is not necessary for the smallest patch. Choose one ownership location; do not maintain competing active clients and stop state.

### 8.3 Optional preview work and conditional configuration fixes

- A future preview branch/conversion publisher can also fit in `src/m1013/m1013_trajectory.py`, before the existing execution block. This is separate from the minimum FJT execution change.
- `src/doosan-robot2/dsr_moveit2/dsr_moveit_config_m1013/launch/start.launch.py:88,132–169` would need a narrow fix if correct GUI gating or automatic namespace-adjusted RViz configuration is required. These existing defects do not require a vendor framework edit to serialize and send an FJT goal.
- `src/doosan-robot2/dsr_bringup2/dsr_bringup2/controller_config.py:26–53` needs wildcard-wrapper-aware logic only if relying on its dynamic YAML rewriting. It is not required for stock six-joint serialization.
- `src/m1013/m1013_mdh.py:42–47` would need a separate change to eliminate its import-time write if future validation must import the full trajectory script without changing other files. This is a pre-existing side effect, not a prerequisite to designing the message adapter. Under today's rules it must remain untouched.
- `src/doosan-robot2/dsr_moveit2/dsr_moveit_config_m1013/config/joint_limits.yaml:10–52` differs from the custom/model position limits. For example joint 2 is ±1.6581 there, versus ±6.2832 in the custom interface; joint 3 also differs. The description control xacro uses ±2π even for joint 3 (`dsr_description2/ros2_control/m1013.ros2_control.xacro:55–64`), whereas the visual/model macro sets ±2.7925 (`dsr_description2/xacro/macro.m1013.white.xacro:115–120`). Do not silently align them during the sender patch or claim uniform enforcement. Resolve the intended authoritative limits separately before hardware validation.

No generator, IK algorithm, vendor C++ controller, hardware plugin, shared controller YAML, MoveIt controller mapping, or generated `build/install` artifact requires modification solely to add the action adapter. Namespaces can be handled with explicit endpoint configuration and verified state remapping rather than a framework redesign.

## 9. Recommended Minimal Implementation Approach

**Proposed, not implemented:** retain joint-space LSPB and all existing generation/validation, replace only the execution transport, and submit one complete FJT goal using `m1013_trajectory.py` as the sole initial edit.

### 9.1 Mapping the existing arrays

| Existing data | Proposed ROS field |
|---|---|
| `node.joint_names` | `goal.trajectory.joint_names`, preserving `joint_1` through `joint_6`. |
| `trajectory['q'][i]` | `goal.trajectory.points[i].positions`, ordinary Python floats in radians. |
| `trajectory['qd'][i]` | `.velocities`, signed rad/s. |
| `trajectory['qdd'][i]` | `.accelerations`, signed rad/s². |
| `trajectory['t'][i]` | `.time_from_start`, normalized integer seconds/nanoseconds relative to trajectory start. |

Include all samples, including sample zero and the exact final sample. Use the cumulative timestamps, not successive interval durations. Do not reuse the degree conversions or absolute-value derivative conversions in `send_joint_positions()`.

Require finite, nonnegative, strictly increasing serialized timestamps; converting seconds to integer nanoseconds should avoid an out-of-range nanosecond field and detect collapsed timestamps. Existing generators start at zero, but `validate_trajectory()` does not enforce this contract for arbitrary dynamically loaded planners. Use the controller/ROS clock consistently; choose an explicit start-stamp policy after checking the target JTC's behavior. Do not stamp a precomputed message long before server discovery and then send a stale timestamp. Retaining sample zero in the constructed message does not imply the controller will execute every point literally; first-point and interpolation behavior belongs to JTC.

For the first faithful data adapter, include `q`, `qd`, and `qdd`. However, including derivatives changes controller interpolation: the installed JTC `trajectory.hpp:103–115` documents linear interpolation for positions, cubic for position/velocity, and quintic for position/velocity/acceleration. Its default interpolation is splines (`joint_trajectory_controller_parameters.hpp:84`; `interpolation_methods.hpp:30–39` under the same installed include tree). LSPB acceleration jumps, especially across blend boundaries or its endpoint, need later assessment: sending sampled LSPB data does not prove exact continuous LSPB reproduction. Do not change derivative data or retime the generator silently to conceal this distinction.

### 9.2 Goal lifecycle and success semantics

The adapter should discover the configured server with a bounded wait, submit one goal asynchronously while allowing ROS callbacks to progress, check goal acceptance, and await its terminal result. Report success only if the action terminal status is successful **and** `FollowJointTrajectory.Result.error_code` is `SUCCESSFUL`. Preserve `error_string` in failures. Tolerance violations, invalid joints, invalid goals, and old timestamps are explicit action errors (`/opt/ros/jazzy/share/control_msgs/action/FollowJointTrajectory.action:33–49`).

Use a bounded execution deadline derived from trajectory duration plus explicit startup/completion margins. On timeout or interruption, cancel the goal owned by this sender, process the cancellation response, and await a terminal outcome where possible before destroying the client/node. A cancellation request alone is not confirmation that motion has stopped. Handle the acceptance race if interruption occurs while goal submission is pending. Preserve the existing vendor stop as a deliberate fallback/stop policy if cancellation cannot be confirmed; do not leave an active JTC goal issuing commands after a direct stop. Record uncertainty instead of printing completion on timeout, rejection, cancellation, or loss of contact.

The action path must not call `send_joint_positions()` or `JointController.move_robot()`, and must not automatically revert to streaming when the action server is unavailable. `dsr_controller2` can remain active for its services, but it is not an intermediate trajectory queue.

The minimum sender does not need a preview feature to transmit a trajectory. If preview is added afterward, share the message conversion and ensure a preview branch never enters command/stop cleanup. Importing the current script will still transitively perform the MDH file write described above; preview-only robot behavior and filesystem-read-only behavior are different requirements.

## 10. Step-by-Step Implementation Plan

All steps below are **future work**, requiring a new implementation/validation authorization. None was performed during this investigation.

1. **Keep the first patch scoped to one existing file.** Edit `src/m1013/m1013_trajectory.py` only. Preserve `lspb.py`, the B-spline module, IK/FK behavior, joint ordering, CLI target units, and existing validation. Begin with `--joints`, `--planner lspb`, and joint-space generation; leave Cartesian derivative acceptance as a separate concern.
2. **Make the target action explicit.** Add a full action-name option with root default `/dsr_moveit_controller/follow_joint_trajectory`; allow `/dsr01/...` or another namespace without deriving it incorrectly from the vendor stop-controller name. Preserve the existing vendor controller-prefix option. Establish the intended measured-state topic/remapping separately, considering broadcaster `use_local_topics`.
3. **Add a local conversion helper.** Convert the already validated arrays into a complete ordered `JointTrajectory`; include every sample, signed derivatives, and normalized cumulative `Duration` values. Keep it independent of server waits and publication so the payload can be inspected before transmission. Reject invalid or nanosecond-collapsed timing rather than shifting samples silently.
4. **Replace `execute_trajectory()` transport.** Create one `ActionClient` on the existing node, prepare one `FollowJointTrajectory.Goal`, perform bounded server discovery, send the complete message once, and spin while checking acceptance and result. Remove the execution path's Python per-sample sleeps/publications. Do not modify vendor controller or hardware source for this step.
5. **Update failure and cleanup handling together.** Track the owned pending/accepted goal, cancel it on timeout/interruption, handle acceptance/cancellation races, and retain a clear vendor-stop fallback policy. Change the existing `motion complete` print to occur only after verified successful action completion. Ensure rejected/unavailable goals do not trigger unintended alternate transport.
6. **Perform payload-level checks only when authorized.** Verify six names, `N` points, dimensions, radians, signed derivatives, exact final target/duration, normalized increasing timestamps, and zero final joint-space LSPB velocity. Include a case where duration is not a multiple of `dt` and a stationary joint. Avoid importing `m1013_trajectory.py` in a supposedly read-only check because of its transitive MDH file write. Such checks would validate conversion, not robot execution or collision safety.
7. **Optionally add display-only preview afterward.** In the same script, publish `DisplayTrajectory` containing the converted `RobotTrajectory` and initial robot state. Reuse the existing RViz trajectory display and return before command/stop paths. Resolve the actual display topic and robot model. Use an isolated description/RViz setup for a preview that needs no hardware connection.
8. **Verify the intended runtime target in a separately authorized session.** Confirm the selected installed overlay matches the inspected source; controller manager has an active JTC; action and state names resolve correctly; joint names/interfaces agree; and the chosen system is mock/emulator or hardware as intended. The existing plain RViz bringup does not spawn the JTC. If using the generated mock demo, verify that demo path separately rather than assuming the hardware start launch uses mock control.
9. **Validate the action lifecycle against an isolated target first, when authorized.** Check acceptance, feedback/result, final measured state, and cancellation/failure behavior. Distinguish successful message serialization, controller-level execution, emulator tracking, and hardware tracking. Confirm interpolation behavior near LSPB blend boundaries and note the hardware write layer's filtering and acceleration handling. Do not use existing vendor motion tests as harmless smoke tests: `dsr_tests/test/test_cli_dsr_system.py:53–80` launches nodes automatically and its motion test classes issue commands.
10. **Treat real-hardware motion as a separate validation step.** Before that authorized step, resolve actual limits/tolerances/start-state freshness and ensure no parallel servo sender or planning-scene follower commands the same robot. A direct FJT goal supplies timed samples; it does not introduce collision planning, MoveIt retiming, or guaranteed physical tracking. Document the result and any remaining runtime limitation precisely.

**Investigation conclusion:** The repository contains the generator output and controller infrastructure needed for a narrow FJT adapter. The missing link is complete-trajectory serialization plus an action client/lifecycle in the custom execution path. The minimum proposed edit is `src/m1013/m1013_trajectory.py`; broader refactoring is unnecessary for that first integration. No implementation or runtime functionality is claimed by this report.
