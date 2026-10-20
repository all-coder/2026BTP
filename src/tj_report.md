# Trajectory Planning Implementation Audit

## 1. Project Overview

**Audit date:** 20 October 2026. **Project root:** `/home/niranjanm/main/btp/2026BTP`. **Source root:** `/home/niranjanm/main/btp/2026BTP/src`.

**Overall finding:** This project contains implemented custom trajectory generators and an M1013 command pipeline, alongside a separately configured Doosan/MoveIt 2 motion-planning and execution stack. The custom path generates timed joint or Cartesian samples, but does **not** perform collision-free motion planning, enforce joint velocity/acceleration limits, or verify successful tracking. Its existence must not be interpreted as a complete validated robot motion-planning system.

All paths below beginning with `src/`, `scripts/`, or `materials/` are exact paths relative to the project root above. Line numbers refer to the source inspected for this audit.

Status vocabulary used throughout:

| Status | Meaning |
| --- | --- |
| **IMPLEMENTED** | Executable source logic or explicit configuration/launch wiring exists for the stated feature. This is source evidence, not a successful runtime test. |
| **PARTIALLY IMPLEMENTED** | Some logic exists, but integration, validation, or essential behavior is incomplete. |
| **MISSING** | No implementation was found in the specified scope. A statement about the custom pipeline does not imply absence from MoveIt or robot firmware. |
| **UNVERIFIED** | Runtime behavior, external-library internals, hardware behavior, or installation compatibility cannot be established from the inspected source. |

**Method and boundaries:** Inspected Python/C++ source, CMake/package manifests, launch files, YAML, URDF/Xacro/SRDF, and relevant project notes. Searches explicitly included the ignored nested checkout `src/doosan-robot2`; ordinary root searches omit it because of the project `.gitignore`. Existing `build/`, `install/`, `log/`, bytecode, and binary libraries were not treated as proof that current source works. No builds, imports of project modules, node launches, simulations, package installations, ROS graph queries, numerical executions, or hardware requests were performed. The only audit output file is this report. A pre-existing modification to `materials/usage.txt` was left untouched.

The project-owned directories `trajectory_planning`, `m1013`, `inverse_kinematics`, and `utils` contain Python modules/scripts, **not independently declared ament packages**: no `package.xml`, `setup.py`, or CMake package definition was found in those directories. The vendored Doosan tree contains the ROS packages and framework integration.

**Important inspection constraint discovered in source:** `src/m1013/m1013_mdh.py:41–47` writes `materials/m1013_mdh.md` at module import time. Both IK and trajectory entry points import this module. Running even an import-based check could therefore modify a disallowed file. This audit read the module as text only.

## 2. Relevant Packages and Files

### Project-owned implementation

| Exact file | Functions/classes and responsibility |
| --- | --- |
| `src/trajectory_planning/lspb.py` | `_vector`, `_sample_times`, `plan`: dimension-independent point-to-point LSPB samples and analytical derivatives. |
| `src/trajectory_planning/cubic_bspline.py` | `_basis_values`, `plan`: custom clamped cubic B-spline basis, control points, and analytical derivatives. |
| `src/m1013/m1013_trajectory.py` | `load_planner`, rotation-vector helpers, `solve_pose`, `target_pose`, `cartesian_path`, `validate_trajectory`, `execute_trajectory`, `main`: complete custom orchestration. |
| `src/utils/m1013_joint_interface.py` | `M1013JointInterface`: direct Doosan servo publisher, joint-state subscriber, position validation, stop-service client. |
| `src/utils/joint_controller.py` | `JointController`: separate single-target `JointTrajectory` publisher; measured joint positions; TF lookup; hard-coded position limits. |
| `src/inverse_kinematics/pieper_ik.py` | `solve`, `_wrist_solutions`: analytical full-pose M1013 IK, branch enumeration and nearest-reference selection. Used by custom Cartesian trajectory generation. |
| `src/inverse_kinematics/jacobian_ik.py` | `_jacobian`, `solve`: numerical position-only pseudoinverse IK. Available to standalone IK script; not selected by the trajectory runner. |
| `src/m1013/m1013_inverse_kinematics.py` | `MDH_VALUES`, `forward_kinematics`, `rpy_to_rotation`, `nearest_equivalent`, `solve_target`, `verify_ik`, `main`: shared kinematic helpers and a separate endpoint-IK command utility. |
| `src/m1013/m1013_mdh.py` | Symbolic modified-DH transform `T`; includes an import-time documentation write. |
| `src/utils/mdh.py` | `MDHLink`: symbolic link transform support. |
| `src/m1013/m1013_mdh_parameter_identification.py` | Calibration/identification utility; commands random targets with `JointController` at lines 290–293. Supports the kinematic model, not a trajectory generator. |
| `src/utils/visual_point_grid.py` | `RvizPointGrid`: interactive Cartesian target visualization and `PointStamped` output. No connection from this topic to the trajectory runner was found. |

### Vendored ROS packages and execution support

| Package/location | Relevant files and scope |
| --- | --- |
| `src/doosan-robot2/dsr_controller2` | `src/doosan-robot2/dsr_controller2/src/dsr_controller2.cpp`, `include/dsr_controller2/dsr_controller2.hpp`, `config/dsr_controller2.yaml`, `config/dsr_controller2_gz.yaml`, `CMakeLists.txt`, `package.xml`: servo topics, motion services, H2R actions, framework controller declarations. |
| Same package, alternate trajectory plugin | `src/doosan-robot2/dsr_controller2/src/dsr_joint_trajectory.cpp`, `include/dsr_controller2/dsr_joint_trajectory.hpp`, `dsr_joint_trajectory_plugin.xml`: incomplete linear interpolation controller; build target is commented out. |
| `src/doosan-robot2/dsr_hardware2` | `src/doosan-robot2/dsr_hardware2/src/dsr_hw_interface2.cpp`, `CMakeLists.txt`, `package.xml`: ros2_control state/command interfaces, DRFL hardware/emulator forwarding. |
| `src/doosan-robot2/dsr_msgs2` | `msg/ServojStream.msg`, `msg/ServolStream.msg`, RT servo/speed messages; `srv/MoveJoint.srv`, `MoveLine.srv`, `MoveJointx.srv`, `MoveCircle.srv`, `MoveSplineJoint.srv`, `MoveSplineTask.srv`, `MoveBlending.srv`, `MoveSpiral.srv`, `MovePeriodic.srv`, `MoveStop.srv`, `MoveWait.srv`, `CheckMotion.srv`, pause/resume and auxiliary-state services; `action/MovejH2r.action`, `MovelH2r.action`, `JogH2r.action`; interface generation in `CMakeLists.txt`. Declared interfaces are distinguished from their actual handlers below. |
| `src/doosan-robot2/dsr_common2` | `imp/DSR_ROBOT2.py`: convenience API with ROS publishers/clients and argument checks; `CMakeLists.txt`: DRFL binary linking; `include/` and `lib/`: SDK boundary. |
| `src/doosan-robot2/dsr_bringup2` | `launch/dsr_bringup2_moveit.launch.py`, `launch/dsr_bringup2_gazebo.launch.py`; `dsr_bringup2/controller_config.py`, `utils.py`, `gazebo_connection.py`, `moveit_connection.py`, `run_emulator.py`: model selection, controller loading, emulator and visualization bridges. |
| `src/doosan-robot2/dsr_moveit2/dsr_moveit_config_m1013` | `launch/start.launch.py`, `launch/demo.launch.py`, `launch/moveit.rviz`; `config/ompl_planning.yaml`, `chomp_planning.yaml`, `pilz_industrial_motion_planner_planning.yaml`, `pilz_cartesian_limits.yaml`, `joint_limits.yaml`, `kinematics.yaml`, `moveit_controllers.yaml`, `ros2_controllers.yaml`, `sensors_3d.yaml`, `dsr.srdf.xacro`, `m1013.urdf.xacro`, `m1013.ros2_control.xacro`, `dsr.ros2_control.xacro`, `initial_positions.yaml`: M1013 planning, execution and fake-hardware configurations. |
| `src/doosan-robot2/dsr_description2` | `xacro/m1013.urdf.xacro`, `xacro/macro.m1013.white.xacro`, blue/prefixed variants, `urdf/m1013.white.urdf`, blue variant, `ros2_control/m1013.ros2_control.xacro`, Gazebo/prefixed variants: geometry, position/velocity limits, collision geometry, hardware interfaces. |
| `src/doosan-robot2/dsr_gazebo2` | `launch/dsr_gazebo.launch.py`, `launch/dsr_spawn_on_gazebo.launch.py`: simulation-side position controller and model launch support. Not an obstacle-avoiding planner. |
| `src/doosan-robot2/dsr_mobile_wbc2` | `src/doosan-robot2/dsr_mobile_wbc2/src/whole_body_controller.cpp`, `include/dsr_mobile_wbc2/whole_body_controller.hpp`, `config/whole_body_controller.yaml`: `FollowJointTrajectory` forwarding and optional base velocity extraction. Separate from the custom M1013 runner. |
| `src/doosan-robot2/dsr_example2/dsr_example` | `dsr_example/simple/single_robot_simple.py`, `test.py`, `test2.py`, `test_action_movej_h2r.py`, `test_action_movel_h2r.py`; `dsr_example/demo/dance_m1013.py`: SDK motion sequences and action-client examples. These delegate motion generation. |
| `src/doosan-robot2/dsr_example2/dsr_visualservoing` | `dsr_visualservoing/detect_marker_gz.py`, `send_pose_servol_gz.py`, `joint90.py`; `launch/visual_servoing_gz.launch.py`, `launch/dsr_bringup2_visual_servoing_gazebo.launch.py`: visual-target-to-servo examples. Camera support is an input source, not a timed trajectory generator. |
| `src/doosan-robot2/dsr_example2/dsr_realtime_control` | `src/doosan-robot2/dsr_example2/dsr_realtime_control/src/realtime_control.cpp`, `include/dsr_realtime_control/realtime_control.hpp`: RT streaming/torque examples; servo control-law sections are placeholders and the servo nodes are commented out in `main`. |
| `src/doosan-robot2/dsr_tests` | `test/test_cli_dsr_system.py`, launch fixtures: existing vendor motion-service tests with TODOs/skips. No tests were executed. |

The other MoveIt configuration packages under `src/doosan-robot2/dsr_moveit2/` are `dsr_moveit_config_a0509`, `dsr_moveit_config_a0912`, `dsr_moveit_config_e0509`, `dsr_moveit_config_h2017`, `dsr_moveit_config_h2515`, `dsr_moveit_config_m0609`, `dsr_moveit_config_m0617`, `dsr_moveit_config_m1509`, `dsr_moveit_config_p3020`, `dsr_moveit_config_m1013_dual`, `dsr_moveit_config_r100_a0509`, `dsr_moveit_config_r100_a0509_dual`, `dsr_moveit_config_r100_m1013`, `dsr_moveit_config_r100_m1013_dual`, `dsr_moveit_config_r100_m1509`, and `dsr_moveit_config_r100_m1509_dual`. These contain model/dual/mobile configuration families rather than additional custom LSPB/quintic generators. They were inventoried and searched; the detailed single-arm parameter audit here concerns `dsr_moveit_config_m1013`, not every robot variant.

Additional concrete planning/execution examples are `src/doosan-robot2/dsr_moveit2/dsr_moveit_config_m1013_dual/launch/dual_arm_plan_demo.py`, the `r100_m1013*/config/ros2_controllers.yaml` and `moveit_controllers.yaml` files, and their `launch/start.launch.py` files. The dual-arm demo contains an actual MoveGroup action client; this is stronger evidence than merely declaring MoveIt as a dependency.

Relevant documentation and wrappers outside `src`: `materials/notes/trajectory_generation.md` is theory, including cubic/quintic and via-point methods; `materials/notes/ros2_joint_nodes.md` records historical controller observations; `materials/usage.txt:32–64` describes custom invocation; `materials/commands.txt` contains earlier commands. `scripts/init.bash:3–5`, `scripts/start_rviz.bash:3–8`, `scripts/start_rviz_real.bash:3–8`, `scripts/start_gazebo.bash:12–18`, and `scripts/cbuild.bash:1–7` establish the intended Jazzy environment. They were read, not executed.

### Nodes/controllers identified from source

| Node/controller | Role and status |
| --- | --- |
| `m1013_joint_interface` | Node instantiated by the custom trajectory runner; direct servo execution. **IMPLEMENTED**. |
| `joint_controller` | Node used by the endpoint joint utility, standalone IK, and calibration. **IMPLEMENTED**. |
| `rviz_point_grid` / marker server `ik_point_grid` | Target visualization and selection; no automatic planning subscriber. **PARTIALLY IMPLEMENTED** as a planning UI. |
| `controller_manager`, `dsr_controller2`, `dsr_moveit_controller`, `joint_state_broadcaster` | Launched/spawned by the M1013 MoveIt launch. Actual active state **UNVERIFIED**. |
| `move_group`, `rviz2_moveit`, `robot_state_publisher`, `run_emulator` | External planning, UI, TF and emulator components wired by the launch source. Runtime **UNVERIFIED**. |
| `dsr_joint_trajectory_controller` | Alternate plugin named in YAML; target excluded from current CMake build and not spawned in the inspected M1013 path. **PARTIALLY IMPLEMENTED**, not the normal execution controller. |
| `dual_arm_plan_demo` | MoveGroup client for dual-arm joint constraints. **IMPLEMENTED** example. |
| `whole_body_controller` | Optional mobile/arm execution proxy, not a new collision-free planner. **PARTIALLY IMPLEMENTED** whole-body execution. |
| `dsr_moveit2` / class `Moveit2Follower` | Alternate planning-scene-to-MoveJoint bridge, not wired into the inspected main M1013 launch. **IMPLEMENTED** bridge with limited semantics. |
| `gazebo_connection` | Mirrors joint-state positions into Gazebo forward-position commands. **IMPLEMENTED** bridge. |
| `single_robot_simple_py`, `dsr_example_demo_py`, `movej_h2r_action_client`, `movel_h2r_action_client`, `detect_marker_gz`, `send_pose_servol_gz`, class `Joint90` | Vendor examples for direct motion/target streaming/action feedback; separate from custom generator integration. |

## 3. Implemented Trajectory Planning Features

**IMPLEMENTED — custom trajectory generation:** Both planner modules expose `plan(...)` and return a dictionary containing `t`, `q`, `qd`, `qdd`. They accept any nonempty one-dimensional endpoint dimension, validate finite values and positive finite duration/step, and produce position, velocity and acceleration arrays. The M1013 boundary subsequently requires six joints.

**IMPLEMENTED — joint-space modes:** `src/m1013/m1013_trajectory.py:317–344` supports (a) six absolute joint targets supplied in degrees, converted to radians; and (b) an XYZ/RPY goal solved once by full-pose IK, followed by joint-space interpolation. Mode (b) is a Cartesian **endpoint command**, not a Cartesian path constraint: the end effector can follow a curved path between endpoints.

**IMPLEMENTED — sampled Cartesian-space generation:** `cartesian_path` at lines 140–189 forms six coordinates `[x, y, z, rotation_vector_x, rotation_vector_y, rotation_vector_z]`, applies the selected generator, converts each sample to a homogeneous pose, and solves IK sequentially. XYZ is in metres, rotation vectors/joints are in radians, and CLI RPY is in degrees. An omitted orientation preserves the orientation computed from the initial measured joints (`target_pose`, lines 129–136).

**IMPLEMENTED — kinematics:** The trajectory runner always calls the custom analytical Pieper solver. `src/inverse_kinematics/pieper_ik.py:55–139` removes the wrist offset, enumerates shoulder/elbow/wrist branches, handles one wrist singularity algebraically, unwraps equivalent joint angles toward the reference, and selects minimum joint-space distance. Unreachable wrist geometry returns failure. Each Cartesian sample uses the preceding solution as its next reference. The shared FK uses the symbolic modified-DH model and fixed identified constants (`src/m1013/m1013_inverse_kinematics.py:17–43`).

**IMPLEMENTED — pre-execution validation:** `validate_trajectory` checks required fields, increasing finite times, at least two samples, `(N,6)` joint arrays, matching derivative shapes, finite values, and position bounds for every sampled joint vector (`src/m1013/m1013_trajectory.py:193–220`). A Cartesian IK failure aborts planning before any trajectory command is sent.

**IMPLEMENTED — execution and stop request:** `execute_trajectory` schedules servo commands using monotonic host time. `M1013JointInterface.send_joint_positions` sends six positions, velocity magnitudes, acceleration magnitudes, segment duration, and override mode to the Doosan controller. After execution starts, an exception or keyboard interrupt attempts a quick-stop service request (`main`, lines 352–366; interface `stop`, lines 91–105).

**IMPLEMENTED — separate ROS trajectory utility:** `JointController.move_robot` constructs one `JointTrajectoryPoint` containing positions and `time_from_start`, and publishes it to `/dsr_moveit_controller/joint_trajectory` (`src/utils/joint_controller.py:122–149`). It does not calculate a sampled trajectory locally; interpolation belongs to the selected external trajectory controller.

**IMPLEMENTED — framework configuration/launch integration:** The M1013 launch explicitly loads OMPL, CHOMP and Pilz planning pipelines, launches MoveGroup, maps execution to `FollowJointTrajectory`, and spawns the standard `joint_trajectory_controller/JointTrajectoryController`. These are source-wired external facilities; successful planner/plugin loading and collision-free execution remain **UNVERIFIED**.

## 4. Partially Implemented Features

| Feature | Existing implementation | Remaining limitation |
| --- | --- | --- |
| Cartesian IK continuity | Previous solution used as reference; equivalent-angle and nearest-branch selection. | No maximum joint jump, joint-limit-aware candidate filtering, whole-path branch search, singularity speed scaling, or proof of continuity. A nearest branch can violate limits even if another candidate is valid. |
| Cartesian orientation trajectory | Matrix/rotation-vector conversion, near-zero/near-pi handling, nearby equivalent goal vectors. | Interpolates absolute rotation-vector coordinates. It does not implement quaternion SLERP or prove a shortest relative SO(3) path. Cartesian scalar derivatives are not converted to angular velocity/Jacobian rates. |
| Intermediate B-spline controls | `cubic_bspline.plan(..., points=...)` accepts intermediate controls. | CLI passes only four common arguments; it cannot supply these controls. Controls generally are not interpolated via points and have no individual arrival times. |
| Acceleration parameterization | LSPB API accepts `blend_time` or `acceleration`, including per-dimension vectors. | These options are not exposed by the runner CLI and are not derived from robot limits. No velocity-cap-based duration selection. |
| Position safety | All custom planned samples checked against hard-coded joint bounds. | Not continuous/inter-sample collision or position checking, and no unified bound source across configurations. |
| Feedback | JointState positions read initially and callbacks serviced during streaming. | No feedback control, stale-state deadline, tracking error calculation, tolerance monitoring, or measured end-state success test in the custom runner. |
| Stop behavior | Exception/interrupt triggers MoveStop client with response timeout. | A failed stop returns false, which the caller does not use to establish a safe state. No streaming watchdog, automatic timeout on stalled tracking, or normal-completion measured stop confirmation. |
| Framework collision planning | MoveIt pipelines, checking adapters, URDF collision geometry and SRDF are wired. | Actual plugin loading, environment content and correct collision behavior are unverified. Custom trajectories bypass this path. |
| Alternate interpolation plugin | Linear position/velocity interpolation and ros2_control update source exists. | Disabled build target, unsafe input assumptions and incorrect timing semantics; see section 6. |
| Mobile whole-body execution | Splits arm/base data, forwards an arm action, finite-differences base poses, clamps base speeds, returns arm result. | Open-loop base motion, no base acceleration limiting or odometry tracking, limited cancellation/feedback and synchronization; not a full whole-body planner. |
| RT example servo generators | Servo publisher classes exist. | Control-logic sections are empty placeholders, desired values default to zero, and those nodes are commented out in `main`. |

No explicit `TODO`, `FIXME`, `NotImplementedError`, or planner stub was found in the two custom generator modules or custom trajectory runner. Their gaps above are inferred from implemented control flow, not invented TODO markers. `pass` in visualization interrupt handlers is not an unfinished trajectory algorithm.

## 5. Missing Features

The following are **MISSING from the custom trajectory-generation/execution pipeline**:

- Obstacle avoidance, self-collision checking, a planning-scene query, swept-path collision verification, and replanning around collisions.
- Joint velocity/acceleration upper-limit checks, jerk limits, automatic retiming, limit-aware minimum duration, and online speed scaling near singularities.
- A standalone quintic generator, jerk-limited S-curve generator, minimum-jerk optimizer, and time-optimal constrained path parameterization. No Ruckig/TOPPRA implementation/integration was found in the inspected source/configuration searches.
- General interpolating waypoint trajectories with specified via-point velocities/accelerations and per-waypoint timing. The B-spline control-point API does not supply these semantics.
- Initial measured velocity/acceleration boundary conditions: the custom runner only reads joint positions; joint-space planners assume endpoint rest velocities.
- A custom ROS planning service/action or target-topic subscriber. Custom commands enter through CLI arguments; the marker-grid target topic has no matching consumer in the custom code.
- Packaging/entry points/launch files/tests dedicated to the custom Python planner directories, and serialization of complete custom sample arrays into a `JointTrajectory`/`FollowJointTrajectory` goal.
- Action acceptance, per-sample acknowledgment, deadline-overrun handling, pause/resume/replan, tracking-failure abort, and measured goal success in the custom runner.
- Frame-stamped Cartesian goals, automatic TF target conversion, configurable tool/TCP offsets in the custom trajectory CLI, and proof that the calibrated MDH terminal frame equals the active hardware tool frame.

These are scoped absences. Doosan motion services, MoveIt pipeline configuration, H2R actions, and mobile execution logic exist elsewhere and should not be erased by a project-wide statement that these capabilities are universally absent.

## 6. Trajectory Generation Algorithms

### LSPB / trapezoidal velocity — IMPLEMENTED locally

Source: `src/trajectory_planning/lspb.py:24–137`, function `plan(q0, qf, duration, dt, blend_time=None, acceleration=None)`.

For each scalar dimension, let `T = duration`, `delta = qf - q0`, and `b = blend_time`. The implementation computes:

```text
a = delta / [b (T - b)]
v = a b = delta / (T - b)

0 <= t < b:
  q = q0 + 0.5 a t^2;       qd = a t;         qdd = a
b <= t <= T - b:
  q = q0 + 0.5 a b^2 + v(t - b); qd = v;     qdd = 0
T - b < t <= T:
  q = qf - 0.5 a (T - t)^2; qd = a(T - t);  qdd = -a
```

Default `b = T/4`; valid user blends are `(0,T/2]`. `b=T/2` is the triangular-velocity limiting case. With a specified positive acceleration magnitude `A`, the code requires `A >= 4 abs(delta)/T^2` and selects `b = [T - sqrt(T^2 - 4 abs(delta)/A)]/2` for moving dimensions (lines 47–72). This is a requested acceleration profile/feasibility relation, not enforcement of the robot's acceleration ceiling.

`q(T)` is set to `qf` and `qd(T)` to zero (129–130). For a moving dimension, final `qdd` remains the deceleration value `-a`; acceleration is not forced to zero at either endpoint. Position and velocity are continuous across blends, while acceleration jumps, so jerk is not bounded. A common default blend synchronizes normalized progress across dimensions. Per-dimension blends can change that property. This is a single move, not a chain of via-point blends.

### Clamped cubic B-spline — IMPLEMENTED locally

Source: `src/trajectory_planning/cubic_bspline.py:24–156`, functions `_basis_values` and `plan(q0, qf, duration, dt, points=None)`.

Controls are `[q0, q0, optional_controls..., qf, qf]`; degree is three; the knot vector has four repeated zero knots, uniformly spaced simple interior knots, and four repeated one knots (112–127). `_basis_values` builds the basis and first/second derivatives recursively. With `u=t/T`:

```text
q(t)   = B(u) @ controls
qd(t)  = B'(u) @ controls / T
qdd(t) = B''(u) @ controls / T^2
```

The final normalized argument is evaluated just below one with `np.nextafter` to respect half-open basis intervals. Endpoint positions and zero endpoint velocities are explicitly assigned (138–149). Endpoint accelerations are generally nonzero; no arbitrary velocity/acceleration boundary conditions or jerk constraints are accepted.

**Derived directly from the control construction, not a numerical test:** with no intermediate controls there are four controls and no interior knots, so this reduces to the cubic smoothstep `q=q0+(3u^2-2u^3)(qf-q0)`, with `qd=(6u-6u^2)delta/T` and `qdd=(6-12u)delta/T^2`. Thus a cubic rest-to-rest trajectory is implemented through the B-spline representation. There is no separate general cubic boundary-condition solver. With additional controls the spline is piecewise cubic; interior controls influence the curve but are not guaranteed via-point hits.

### Sampling and Cartesian derivatives

Both `_sample_times` helpers use `np.arange(0,T,dt)` then append `T` (`lspb.py:19–21`, `cubic_bspline.py:19–21`). The final interval may be shorter than `dt`; `dt >= T` yields only the two endpoints. No maximum sample count, minimum executable segment duration, or adaptive subdivision is imposed. The runner defaults to `T=5.0 s`, `dt=0.02 s` (nominal requested sample spacing of 50 Hz, **not measured execution frequency**).

In joint space, `qd/qdd` come from each generator's analytical formulas. In Cartesian mode, the generator's `qd/qdd` arrays are not used for joint commands: the runner maps Cartesian positions to joint samples, then computes `joint_velocity=np.gradient(joint_samples,t,axis=0)` and `joint_acceleration=np.gradient(joint_velocity,t,axis=0)` with second-order edges when there are more than two samples (`m1013_trajectory.py:169–182`). These are finite-difference estimates, can amplify IK branch changes, and are not Jacobian-based differential IK. Numerically differentiated Cartesian joint endpoints need not have exactly zero rates.

### Alternate vendor linear interpolator — PARTIALLY IMPLEMENTED and build-disabled

`src/doosan-robot2/dsr_controller2/src/dsr_joint_trajectory.cpp:129–156` blends positions and velocities linearly. It is not a cubic/quintic planner. Static defects are visible:

- Uses only final `time_from_start`, infers uniform point spacing, and ignores each point's actual timestamp.
- Passes elapsed segment time directly as the interpolation factor instead of dividing by segment duration.
- Index calculation uses `N/T`, while adjacent intervals normally number `N-1`; clamping the index does not clamp progress after completion.
- Assumes at least two points and populated velocity arrays; no validation prevents empty/single-point/malformed access.
- Has no action server, goal result, trajectory completion hold, limits, or collision checks in this source.

The library target and installation are commented out in `dsr_controller2/CMakeLists.txt:63–72,108–115`, while plugin XML export remains at line 81. The standard M1013 launch spawns `dsr_moveit_controller`, not this plugin. These defects must not be attributed to the standard external JointTrajectoryController.

### Framework/firmware algorithms — configuration or delegation, internals UNVERIFIED

| Mechanism | Actual local evidence | Conclusion |
| --- | --- | --- |
| OMPL | `ompl_planning.yaml:1–15,147–175`: OMPL plugin, default `RRTConnect`, checking and timing adapters. Other RRT/PRM/EST/KPIECE/FMT/SPARS variants are listed. | Collision-aware geometric motion-planning configuration; algorithms are external, not custom implementations. Availability/success unverified. |
| CHOMP | `chomp_planning.yaml:1–34`: CHOMP plugin, obstacle/smoothness costs and checking/timing adapters. | External optimization-planner configuration. |
| MoveIt time parameterization | OMPL/CHOMP response adapter `AddTimeOptimalParameterization`. | Explicitly configured external retiming; no local retiming algorithm or runtime success demonstrated. |
| Pilz | `pilz_industrial_motion_planner_planning.yaml:1–10`: CommandPlanner, default PTP, sequence action/service capability names; Cartesian limits file exists. | External industrial-planning configuration. LIN/CIRC behavior and capability loading are not demonstrated by a local invocation or runtime test here. |
| Doosan joint/task splines | `dsr_controller2.cpp:514–584` copies request arrays and calls `movesj/amovesj` or `movesx/amovesx`. | Actual wrappers implemented; spline degree, knot selection, derivative continuity and firmware timing law are unverified. Do not equate them with the local cubic B-spline. |
| Doosan line/circle/blend/spiral/periodic motion | Motion callbacks call DRFL primitives. | External motion generation delegated to SDK/controller. No local polynomial law established. |
| Standard JointTrajectoryController | YAML selects `joint_trajectory_controller/JointTrajectoryController`. | External interpolation/execution. This repository does not establish its exact installed interpolation mode, cubic/quintic selection, or tolerance defaults. |

Quintic polynomials in `materials/notes/trajectory_generation.md:145–154` are theoretical discussion, **not implemented custom source**. A dependency declaration or controller name is insufficient to claim a local quintic implementation.

## 7. ROS 2 Jazzy Integration

The shell wrappers explicitly source `/opt/ros/jazzy/setup.bash`; `scripts/init.bash` also sources the workspace install and selects CycloneDDS. These establish intended Jazzy usage, not verified versions of installed Python/C++ APIs or loaded plugins.

| Interface | Producer/client → consumer/server | Data/behavior and evidence |
| --- | --- | --- |
| `/joint_states` | Joint-state broadcaster → custom nodes | `sensor_msgs/msg/JointState`; callback reorders positions by `joint_1`…`joint_6` names. Interface subscribes at lines 40–45; shared callback at `joint_controller.py:63–70`. Velocity/effort/stamp are not retained by custom runner. |
| `/dsr_controller2/servoj_stream` by default | `M1013JointInterface` → `dsr_controller2` | `dsr_msgs2/msg/ServojStream`; positions in degrees and nonnegative rate/acceleration magnitudes; duration seconds; mode 0 is override. Interface lines 47–55,73–89; controller callback lines 2263–2275, registration 2390. |
| `/dsr_controller2/motion/move_stop` by default | Interface stop client → Doosan controller | `dsr_msgs2/srv/MoveStop`; mode 1 quick stop, bounded client wait. Callback `dsr_controller2.cpp:750–753`, registration 2435. |
| `/dsr_moveit_controller/joint_trajectory` | `JointController` → standard trajectory controller | `trajectory_msgs/msg/JointTrajectory`; one positions-only point and relative duration. Separate from custom planner streaming. |
| `/dsr_moveit_controller/follow_joint_trajectory` | MoveIt simple controller manager → standard trajectory controller | `control_msgs/action/FollowJointTrajectory` configured by `moveit_controllers.yaml:3–19`. Server implementation is external; not contacted. |
| `/tf`, `/tf_static` | Robot state publisher/framework → TF consumers | `JointController.get_end_effector_matrix` uses a TF buffer/listener for `base_link` to `link_6` by default; custom trajectory runner instead uses its own FK. |
| `/ik_grid/selected_point` | `RvizPointGrid` → no custom consumer found | `geometry_msgs/msg/PointStamped` in `base_link`; `visual_point_grid.py:34–39,149–156`. Visualization/input only. |
| `motion/move_joint`, `move_line`, `move_circle`, `move_spline_joint`, `move_spline_task`, `move_blending`, `move_spiral`, `move_periodic`, `move_wait`, `check_motion`, pause/resume | SDK clients → Doosan controller | Concrete `dsr_msgs2` service handlers and registrations at `dsr_controller2.cpp:431–903,2418–2449`. Not used for generating the custom sample arrays. |
| `motion/movej_h2r`, `motion/movel_h2r` | Vendor action examples → Doosan controller | `dsr_msgs2/action/MovejH2r`, `MovelH2r`; server callbacks/start/feedback/result/cancel at lines 2571–2744. These action names are relative to node namespace and are created without `svc_prefix_`, unlike motion services. |
| `/<ns>/move_action` | `dual_arm_plan_demo` → MoveGroup | `moveit_msgs/action/MoveGroup`; constructs a `MotionPlanRequest` and checks returned error code. Demo lines 38–40,59–125. |
| `~/follow_joint_trajectory` on whole-body controller | MoveIt/mobile clients → whole-body proxy → arm controller | FollowJointTrajectory, optionally MultiDOF trajectory data and Twist/TwistStamped base commands. Proxy lines 175–184,323–690. |
| `joint_states` → `gz/dsr_position_controller/commands` | `GazeboConnection` → Gazebo forward-position controller | `std_msgs/msg/Float64MultiArray`; a visualization/execution mirror, not new planning. Bridge lines 34–58,60–84. |

**Namespacing:** The custom interface makes the supplied `--controller-name` absolute and appends `/servoj_stream` and `/motion/move_stop`; its joint-state subscription remains hard-coded `/joint_states`. The old JointController also hard-codes the root controller topic. Namespaced/dual robots require matching arguments/remappings; automatic discovery is absent. The vendor motion service/topic prefix uses the controller name plus its namespace (`dsr_controller2.cpp:313–318`), while some older vendor examples publish `/dsr01/servoj_stream` or call `/dsr01/motion/move_joint` without the controller-name component. Those examples need reconciliation with current naming before assuming connectivity.

**ros2_control:** `dsr_description2/ros2_control/m1013.ros2_control.xacro:17–25` selects `dsr_hardware2/DRHWInterface`, and exports position/velocity commands/states. The main MoveIt launch chooses `dsr_controller2/config/dsr_controller2.yaml` when no model-specific controller file exists (`start.launch.py:54–78`), which configures **100 Hz** and position+velocity command interfaces (`dsr_controller2.yaml:1–16,79–93`). The separate MoveIt package's `config/ros2_controllers.yaml:1–27` uses **10 Hz** and position-only commands. These are distinct launch/configuration paths, not interchangeable proof of the active controller rate.

## 8. Trajectory Planning and Execution Pipeline

### A. Custom joint or Cartesian sampled trajectory

```text
CLI: --joints J1..J6 OR --position X Y Z [--pose R P Y]
     --planner {module name}; --space joint|cartesian; --duration; --dt
  → initialize m1013_joint_interface and subscribe to /joint_states
  → load trajectory_planning.<name>.plan and obtain current six positions
  → --joints: degrees → radians → planner(current_q, goal_q, T, dt)
    OR Cartesian goal with --space joint: construct target pose → one Pieper IK → planner
    OR --space cartesian: six-coordinate Cartesian interpolation → per-sample Pieper IK
                         → finite-difference joint velocity/acceleration
  → validate all arrays/times/finite values and sampled joint positions
  → monotonic-clock scheduler sends each next target for the next interval
  → ServojStream on <controller-name>/servoj_stream
  → dsr_controller2::servoj_cb copies arrays → DRFL::servoj(...)
  → SDK/controller interpolation and physical robot or emulator [UNVERIFIED]
  → measured state via hardware interface → joint_state_broadcaster → /joint_states
```

Detailed scheduler behavior (`m1013_trajectory.py:224–253`): for `i=1..N-1`, wait until host `start+t[i-1]`, publish `q[i],qd[i],qdd[i]` with duration `t[i]-t[i-1]`, then spin callbacks once without blocking. Sample zero is not published. Finally wait until `start+t[-1]` and print `motion complete`. If late, no waiting occurs; there is no drop/resample/abort policy, so delayed commands can bunch together. It uses Python sleeps/monotonic host time, not ROS simulation time or a deterministic real-time control loop.

The interface converts radians to degrees and takes `abs` of velocity and acceleration (`m1013_joint_interface.py:82–87`). Thus signed analytical derivatives are **not** transmitted unchanged. The SDK convenience API also rejects negative servo rates/accelerations (`DSR_ROBOT2.py:1524–1545`), so magnitude conversion should not automatically be called a sign bug. However, exact reconstruction of the generated law, override behavior, and handling of zero derivative magnitudes are **UNVERIFIED** at the SDK/firmware boundary. The C++ topic callback ignores the return value of `Drfl->servoj` and provides no acknowledgment to the runner.

### B. Endpoint command through ROS trajectory controller

```text
joint_controller CLI OR m1013_inverse_kinematics.py OR calibration utility
  → validate endpoint / optionally solve endpoint IK
  → JointController.move_robot: one positions-only JointTrajectoryPoint
  → /dsr_moveit_controller/joint_trajectory
  → external JointTrajectoryController interpolation
  → ros2_control position/velocity command interfaces
  → DRHWInterface::write
  → real: DRFL::servoj_rt; virtual: DRFL::amovej
  → robot/emulator [UNVERIFIED]
```

`wait_for_motion` waits a fixed wall-clock interval while spinning; it does not receive controller completion (`joint_controller.py:156–160`). Reading TF or a measured joint sample afterward is observation, not a tracking-tolerance success criterion.

`DRHWInterface::write` converts radians to degrees, filters abnormal update intervals, and sends only when position-command change exceeds an aggregate threshold (`dsr_hw_interface2.cpp:416–421,444–565`). Real mode passes velocity commands but uses a **zero acceleration array** and a servo duration of CPU-loop elapsed time multiplied by 20 (527–534); virtual mode uses `amovej` with fixed 70-valued velocity/acceleration arrays (536–540). Consequently, one must not claim that full upstream acceleration arrays are faithfully delivered through this route. This hardware write route differs from the direct `servoj_stream` callback used by A.

### C. MoveIt collision-aware planning route

```text
scripts/start_rviz*.bash → dsr_bringup2_moveit.launch.py
  → model=m1013 → dsr_moveit_config_m1013/launch/start.launch.py
  → robot description + SRDF + IK config + joint limits
  → MoveGroup with OMPL(default), CHOMP, Pilz pipeline configuration
  → geometric planning/checking in external MoveIt plugins
  → configured time parameterization / solution validation
  → MoveItSimpleControllerManager → FollowJointTrajectory action
  → dsr_moveit_controller → ros2_control hardware write → DRFL
```

Launch evidence: bringup lines 28–58; model launch lines 95–127,172–188,259–339. This source explicitly launches external planning and execution components. Current availability, planner selection, scene validity, accepted actions and robot motion are all **UNVERIFIED**. Neither custom generator calls this planning route.

The dual-arm demo independently sends actual MoveGroup requests for joint constraints, with 10 planning attempts, 10-second planning allowance, 0.3 velocity/acceleration scaling, `plan_only=False` and replanning enabled; it checks the MoveIt result (`dual_arm_plan_demo.py:71–125`). These are requested settings, not measured success or collision-avoidance proof.

### D. Additional vendor paths

- `DSR_ROBOT2.py` builds service requests/publishes streams; C++ handlers delegate joint, line, circle, spline, blend, spiral and periodic primitives to DRFL. Firmware supplies the underlying trajectory law.
- `Moveit2Follower.listener_callback` consumes the **robot state** embedded in `/monitored_planning_scene`, converts positions to degrees and calls MoveJoint with `time=0.7`, asynchronous mode (`moveit_connection.py:86–100`). It does not consume a timed planned trajectory; its joint-state republishing block is commented out (67–81). This alternate bridge is not present in the main inspected M1013 start launch.
- `SendPoseServoLGz.publish_pose` streams a marker pose with fixed `[500,180]` velocity, `[875,180]` acceleration and zero time (`send_pose_servol_gz.py:82–90`). This is target forwarding, not a locally calculated Cartesian spline. Detection and Joint90 files also contain older endpoint/servo names.
- Whole-body execution strips base joints, preserves arm position/velocity/acceleration/effort/time and tolerances, forwards the arm action, and runs a base profile concurrently (`whole_body_controller.cpp:323–420,634–690`). Base profile finite-differences adjacent positions/transforms, projects world velocity into forward base velocity, ignores lateral motion, clamps linear/angular speeds, publishes roughly every 50 ms, then sends zero Twist (423–631). Base state messages follow requested poses, so they are not evidence of measured base tracking. Generic configuration disables the base by default; the `r100_m1013` and `r100_m1013_dual` configurations enable it explicitly.

## 9. Joint Limits, Constraints, and Safety

### Position and dynamic limits are not unified

| Joint | Custom position bounds, rad | URDF/Xacro position bounds, rad | MoveIt YAML position entries, rad | MoveIt max velocity / acceleration |
| --- | --- | --- | --- | --- |
| 1 | ±6.2832 | ±6.2832 | ±3.14 | 2.0944 rad/s / 2.0944 rad/s² |
| 2 | ±6.2832 | ±6.2832 | ±1.6581 | 2.0944 / 2.0944 |
| 3 | ±2.7925 | ±2.7925 | ±2.3562 | 3.14 / 3.14 |
| 4 | ±6.2832 | ±6.2832 | ±3.14 | 3.927 / 3.927 |
| 5 | ±6.2832 | ±6.2832 | ±2.3562 | 3.927 / 3.927 |
| 6 | ±6.2832 | ±6.2832 | ±3.14 | 3.927 / 3.927 |

Evidence: custom `m1013_joint_interface.py:30–37` and `joint_controller.py:36–43`; white model `macro.m1013.white.xacro:36,66,120,150,191,221`; MoveIt `joint_limits.yaml:10–52`. URDF velocities are 2.0944, 2.0944, 3.1416, 3.927, 3.927, 3.927 rad/s respectively. The table's MoveIt position entries are configuration values; whether and how every override is applied by installed framework versions is **UNVERIFIED**.

Additional discrepancies: the ros2_control Xacro describes ±2π position interface bounds and ±3.2 velocity interface bounds for every joint, including joint 3 (`m1013.ros2_control.xacro:29–104`). The hardware real-mode initialization calls `set_velj_rt` and `set_accj_rt` with six 70-valued entries (`dsr_hw_interface2.cpp:320–323`). These SDK calls exist, but do not establish that custom non-RT `servoj` samples obey the planner/YAML limits, nor that all controller-manager limits are enforced at runtime.

**IMPLEMENTED:** finite values, positive sample durations, six-value interface validation, sampled joint position bounds, pre-execution rejection on unreachable Cartesian sample, and a best-effort quick-stop client. LSPB acceleration feasibility is mathematical feasibility for a chosen duration, not hardware safety validation.

**MISSING in custom path:** comparisons of `abs(qd)`/`abs(qdd)` against joint maxima, acceleration/jerk-continuous start/stop, torque constraints, singularity condition monitoring, stopping-distance checks, dynamic collision checking, and measured error abort. The initial state may change during potentially expensive offline Cartesian planning; it is not revalidated against fresh measured joints immediately before streaming.

**Collision checking:**

- Custom generators/runner/IK contain no collision model or MoveIt planning-scene request. Smooth or reachable trajectories can still collide.
- MoveIt has URDF collision geometry, an SRDF chain `base_link`→`link_6`, explicit disabled-collision pairs (`dsr.srdf.xacro:6–8,50–67`), start-state collision adapters and solution validation configuration. This is explicit framework wiring, not a verified runtime collision result.
- `sensors_3d.yaml:2` is `sensors: []`. No active 3D sensor-to-occupancy-map configuration is supplied there. An empty sensor list does not rule out externally supplied static scene objects, but no populated environment can be inferred from it.
- `change_collision_sensitivity_cb` and `set_safety_mode_cb` delegate to robot safety APIs (`dsr_controller2.cpp:416–428`); they are not geometric collision-free motion planning.

## 10. Dependencies and External Libraries

| Component | Dependency actually used/configured | Interpretation |
| --- | --- | --- |
| Both custom generators | NumPy arrays, vector operations and sampling | Custom numerical implementation; no SciPy spline, external trajectory optimizer or MoveIt planner call. |
| Custom kinematics | NumPy, Python math, SymPy symbolic FK (`m1013_mdh.py`, `utils/mdh.py`) | Custom Pieper and numerical Jacobian IK. SymPy FK substitution occurs during Cartesian path preparation; no runtime performance measurement was made. |
| Custom ROS interface | `rclpy`, `sensor_msgs`, `dsr_msgs2`; shared JointController imports `trajectory_msgs`, `tf2_ros` | These are real imports and publisher/client calls; the custom directories do not declare their own installable ROS package/dependency manifest. |
| Legacy joint utility | `trajectory_msgs`, `rclpy.duration`, `tf2_ros` | Delegates interpolation to an external ros2_control controller. |
| Doosan execution | C++ controller/hardware interfaces, pluginlib, DRFL | `dsr_controller2/CMakeLists.txt:49–61` builds the actual controller and links `dsr_common2::drfl`; hardware links it at `dsr_hardware2/CMakeLists.txt:88`. |
| DRFL | Static `lib/$ROS_DISTRO/$R_ARCH/libDRFL.a`, Poco Foundation/Net | Explicit link target in `dsr_common2/CMakeLists.txt:16–45`. SDK/firmware internal spline, interpolation and safety behavior cannot be audited from these wrapper calls alone. |
| MoveIt | `MoveItConfigsBuilder`, MoveGroup, OMPL, CHOMP, Pilz, KDL IK, simple controller manager | Launch and YAML select these components; installation/load compatibility remains unverified. KDL is configured in `kinematics.yaml:1–14`; the custom runner uses Pieper instead. |
| ros2_control | Standard JointTrajectoryController, JointStateBroadcaster, forward position controller, Doosan hardware plugin | Explicit controller declarations, spawn operations and hardware interfaces; no assumption that all declared plugins are active. |

Manifest evidence includes `dsr_controller2/package.xml:15–32`, `dsr_hardware2/package.xml:16–44`, and `dsr_moveit_config_m1013/package.xml:27–55`. Notably, that MoveIt manifest comments out its direct `joint_trajectory_controller` dependency (41–42), although YAML requires the plugin. This is a direct-dependency declaration gap in that manifest, not proof that the plugin is absent from the environment or not supplied transitively.

## 11. Code Evidence (File Paths, Functions, and Line Numbers)

This index gives concrete entry points for a future assistant; preceding sections describe behavior and limitations without requiring another repository read.

| Exact file | Function/section and lines | Evidence established |
| --- | --- | --- |
| `src/trajectory_planning/lspb.py` | `_sample_times` 19–21; `plan` 24–137 | Endpoint/duration validation, blend selection 40–93, analytical piecewise profiles 100–130, output fields 132–137. |
| `src/trajectory_planning/cubic_bspline.py` | `_basis_values` 24–76; `plan` 79–156 | Recursive derivatives; controls/knots 95–127; analytical time scaling 134–144; endpoint assignment 146–149. |
| `src/m1013/m1013_trajectory.py` | `load_planner` 23–29 | Dynamic planner-module contract. |
| Same file | `rotation_to_vector` 33–66; `vector_to_rotation` 70–88; `nearest_rotation_vector` 92–107 | Rotation-vector construction, Rodrigues conversion, equivalent goal vector search over turns −2…2. |
| Same file | `solve_pose` 111–125; `target_pose` 129–136 | Fixed Pieper solver, failure handling, preserved/explicit orientation. |
| Same file | `cartesian_path` 140–189 | Cartesian interpolation 141–148, sequential IK 155–167, numerical joint derivatives 169–182. |
| Same file | `validate_trajectory` 193–220 | Field/time/shape/finite checks and sampled position validation; no derivative maxima checks. |
| Same file | `execute_trajectory` 224–253 | Monotonic deadlines, next-sample commands, fixed elapsed-time completion. |
| Same file | `main` 256–370 | CLI modes/defaults 259–304, state/planning dispatch 311–344, validation/execution 346–354, error-stop path 356–366. |
| `src/utils/m1013_joint_interface.py` | `M1013JointInterface.__init__` 19–57 | Node name, limits, state topic, direct servo topic and stop service. |
| Same file | `_six_values` 59–71; `send_joint_positions` 73–89; `stop` 91–105 | Finite six-value derivatives, degree/magnitude conversion, override mode, quick stop response wait. |
| `src/utils/joint_controller.py` | `joint_state_callback` 63–70; `validate_joint_angles` 73–93 | Joint-name mapping and hard-coded position checks. |
| Same file | `move_robot` 122–149; `wait_for_motion` 156–160; `get_joint_angles` 163–178 | One-point trajectory, fixed wait, cached positions with initial timeout; no stamp freshness check. |
| Same file | `get_end_effector_matrix` 201–234 | TF observation, not a planning constraint. |
| `src/inverse_kinematics/pieper_ik.py` | `_wrist_solutions` 25–51; `solve` 55–139 | Analytical reachability/branch handling, no collision or candidate joint-limit filtering. |
| `src/inverse_kinematics/jacobian_ik.py` | `_jacobian` 5–14; `solve` 18–37 | Central-difference position Jacobian, pseudoinverse step, 20-iteration default; no DLS or rate caps. |
| `src/m1013/m1013_inverse_kinematics.py` | `MDH_VALUES` 17–23; `forward_kinematics` 39–43; `rpy_to_rotation` 62–88; `nearest_equivalent` 102–106 | Fixed geometric constants, FK, RzRyRx convention, angle unwrapping. |
| Same file | `main` 279–347 | Standalone IK uses JointController endpoint execution, not custom sampled runner. |
| `src/m1013/m1013_mdh.py` | Transform construction 17–39; module-level write 41–47 | Kinematic model and import side effect; read only during audit. |
| `src/utils/visual_point_grid.py` | `__init__` 16–42; `_publish_selected_point` 149–156 | Target UI publisher only. |
| `src/doosan-robot2/dsr_controller2/src/dsr_controller2.cpp` | `on_activate` 313–318; `servoj_cb` 2263–2275; subscriptions 2390–2398 | Controller-prefix resolution, direct SDK forwarding; no servo return acknowledgment. |
| Same file | `movej_cb` 431–446; `movel_cb` 448–466; `movec_cb` 483–511; `movesj_cb` 514–555; `movesx_cb` 557–584 | Concrete service-to-SDK motion and spline wrappers. |
| Same file | `movewait_cb` 724–728; `move_stop_cb` 750–753; `check_motion_cb` 836–845; registrations 2418–2449 | Wait, stop, status and other motion services exist; not used to confirm custom-runner success. |
| Same file | H2R callbacks 2571–2727; server registration 2730–2744 | Feedback, target arrival, cancellation, result handling for separate robot motion actions. |
| `src/doosan-robot2/dsr_controller2/src/dsr_joint_trajectory.cpp` | `interpolate_point` 129–143; `interpolate_trajectory_point` 145–156; `update` 159–182 | Alternate incomplete linear interpolator. |
| `src/doosan-robot2/dsr_controller2/CMakeLists.txt` | 49–81,100–118 | Main controller built; alternate library build/install/export target commented out, plugin-description export retained. |
| `src/doosan-robot2/dsr_hardware2/src/dsr_hw_interface2.cpp` | SDK limits 320–323; state/command export 335–367; `read` 371–414; `write` 426–565 | Measured degrees-to-radians feedback, command conversion, real/virtual API differences, zero hardware acceleration feedforward. |
| `src/doosan-robot2/dsr_controller2/config/dsr_controller2.yaml` | 1–16,61–93 | 100 Hz, distinct standard/alternate controller types, command interfaces. |
| `src/doosan-robot2/dsr_moveit2/dsr_moveit_config_m1013/launch/start.launch.py` | `generate_robot_description_action` 37–83; `rviz_and_move_group_fn` 85–169; `control_node_fn` 172–188; spawners/order 259–339 | Actual config selection, plugin pipeline configuration, MoveGroup/control launch wiring. |
| `src/doosan-robot2/dsr_moveit2/dsr_moveit_config_m1013/config/ompl_planning.yaml` | 1–15,54–61,147–175 | Checking/timing adapters, RRTConnect default and planner configuration list. |
| Same package `config/chomp_planning.yaml` | 1–34 | CHOMP external planner and optimizer/checking settings. |
| Same package `config/pilz_industrial_motion_planner_planning.yaml` | 1–10 | External command planner, PTP default, sequence capability names. |
| Same package `config/pilz_cartesian_limits.yaml` | 2–6 | Cartesian limit values supplied for external Pilz configuration; no use by custom runner. |
| Same package `config/joint_limits.yaml` | 7–52 | Scaling defaults and joint velocity/acceleration/position entries. |
| Same package `config/moveit_controllers.yaml` | 3–19 | Simple-controller-manager action mapping. |
| Same package `config/ros2_controllers.yaml` | 1–27 | Separate 10 Hz, position-only configuration. |
| Same package `config/dsr.srdf.xacro` | 6–8,50–67; `config/sensors_3d.yaml` 2 | Planning group, allowed/disabled self-collision pairs, empty sensor list. |
| `src/doosan-robot2/dsr_description2/xacro/macro.m1013.white.xacro` | 36,66,120,150,191,221 | Model position/velocity limits. |
| `src/doosan-robot2/dsr_description2/ros2_control/m1013.ros2_control.xacro` | 17–25,29–104 | Doosan hardware plugin, interface-level ranges. |
| `src/doosan-robot2/dsr_common2/imp/DSR_ROBOT2.py` | Clients/publishers 69–104; `servoj` 1505–1581; `movesj` starts 3141; `movesx` starts 3257 | API delegation and nonnegative servo magnitudes; separate from custom planner implementation. |
| `src/doosan-robot2/dsr_common2/CMakeLists.txt` | 16–45 | External static SDK link boundary. |
| `src/doosan-robot2/dsr_moveit2/dsr_moveit_config_m1013_dual/launch/dual_arm_plan_demo.py` | `plan_and_execute` 59–125 | Actual MoveGroup request, scaling/replan settings, action result. |
| `src/doosan-robot2/dsr_mobile_wbc2/src/whole_body_controller.cpp` | action setup 175–184; `handle_goal` 295–309; `execute` 323–420; `publish_base_velocity_profile` 423–631; `build_arm_goal` 634–690 | Optional whole-body action proxy, finite-difference/clamped base control and arm result forwarding. |
| `src/doosan-robot2/dsr_example2/dsr_realtime_control/src/realtime_control.cpp` | 210–255,331–339 | Servo publishing scaffolds; servo nodes disabled in example main. |
| `src/doosan-robot2/dsr_tests/test/test_cli_dsr_system.py` | 32–35,294–305,681–684,1204–1214 | Existing validation limitations and skipped/incomplete checks. |

## 12. Gaps and Recommendations

Recommendations below are proposed future work only; no fixes or runtime validation were performed.

1. **Unify the limit source before relying on constrained motion.** Resolve differences among custom bounds, URDF, MoveIt YAML and command-interface metadata. Add explicit velocity/acceleration feasibility checks and duration scaling to the custom planning boundary. Distinguish endpoint/sample checks from continuous-path validation.
2. **Make collision-free planning an explicit stage when required.** Either route commands through the configured MoveIt planning pipeline or validate generated trajectories against an appropriate planning scene. The existence of a spline or IK solution gives no collision guarantee. Inspect the disabled-collision matrix and environment representation separately.
3. **Define the custom execution contract.** Confirm native `servoj` units, magnitude semantics, override/queue behavior, timing, and endpoint derivative handling against the actual SDK/controller version. Decide whether exact sample reproduction or native target-to-target interpolation is intended. Do not assume equality from message field names.
4. **Add measured execution outcomes.** Track state timestamps, desired-versus-actual error, tolerance violations and goal arrival. Check subscriber/server readiness, define deadline-overrun and loss-of-feedback behavior, and propagate failed stop requests. Report `motion complete` only according to a defined completion condition.
5. **Strengthen Cartesian feasibility.** Filter IK branches by limits, detect jumps, handle singularity-induced joint rates, verify frame/TCP consistency, and recheck the measured start state before streaming. Choose orientation interpolation according to the required geometric/angular-velocity behavior.
6. **Expose only supported waypoint/profile semantics.** If needed, add CLI/config access to B-spline controls and LSPB profile options, while clearly documenting that controls are not interpolated via points. Add a true waypoint/timing interface rather than inferring one from `points=`. Quintic/S-curve methods are optional feature gaps, not prerequisites for describing the current implemented LSPB accurately.
7. **Resolve dormant and scaffold code deliberately.** The alternate trajectory plugin has a plugin description but no active build target; repair its timing/validation before enabling it or clearly retire it. Treat RT servo examples as scaffolds. The whole-body proxy needs measured base feedback, path feasibility and coordinated cancellation before claiming full coordinated execution.
8. **Improve package and auditability boundaries.** Give custom modules explicit packaging/dependency declarations and remove or isolate the MDH import-time write in a future authorized change. Reconcile hard-coded topic/service names in older vendor examples with controller prefixes. Clarify which controller YAML is selected by each launch.
9. **Add appropriate evidence under a separately authorized validation task.** No dedicated custom planner tests were found. Future checks should cover endpoint/derivative mathematics, nonuniform final intervals, stationary dimensions, IK branch transitions, limit violations, SDK forwarding and measured execution. Current vendor tests do not establish these properties: they contain a real-mode limitation note, a commented home-wait test, a skipped spiral test and an alter-motion validation TODO. None were run for this audit.

Additional source-level issues to retain for future review:

- `movesj_cb` has `//need updata API` comments at `dsr_controller2.cpp:548,553`; working behavior is unverified, rather than assumed broken solely from the comments.
- Hardware export code retains TODOs for velocity and effort control at `dsr_hw_interface2.cpp:342,346,363`, despite actual velocity export/use elsewhere. These comments indicate outstanding review and must not be used to claim all velocity support is absent.
- H2R action handlers accept goals without validation, poll at a requested 100 Hz, stop on cancellation or arrival, and lack an explicit overall motion timeout. Joint arrival uses a hard-coded 0.1 threshold; task arrival uses 0.3 per component, including orientation (`dsr_controller2.cpp:2572–2646,2652–2724`). Runtime suitability of those criteria is unverified.
- The whole-body controller accepts cancellation and forwards it to an arm goal, but base-profile loops do not check the cancel request; no upstream feedback publishing was found. Pure MultiDOF-only goals are rejected by `handle_goal`'s requirement for a nonempty ordinary joint trajectory, even though a MultiDOF base-profile overload exists.
- Historical `ros2_joint_nodes.md` claims active controllers and successful action motion and names an older `joint_angle_publisher.py`; the present inspected file is `joint_controller.py`. These are historical documentation claims, not fresh runtime evidence.

## 13. Overall Implementation Status

| Area | Status | Final assessment |
| --- | --- | --- |
| Custom joint-space time laws | **IMPLEMENTED** | LSPB/trapezoidal velocity and clamped cubic B-spline, with analytical joint derivatives. |
| Custom Cartesian sampling and IK mapping | **IMPLEMENTED**, robustness **PARTIALLY IMPLEMENTED** | Position/orientation samples and sequential analytical IK exist; continuity, limits, singularities and frame consistency are incomplete. |
| Custom trajectory execution | **PARTIALLY IMPLEMENTED** | Timed direct servo publishing and best-effort stop exist; tracking and successful completion are not established. |
| Custom collision-free motion planning | **MISSING** | No obstacle search, planning-scene validation or self-collision checks in the custom path. |
| Custom dynamic constraints/retiming | **MISSING** | No robot velocity/acceleration/jerk ceiling enforcement or automatic retiming. |
| MoveIt collision-aware planning/execution integration | **IMPLEMENTED configuration and launch wiring; runtime UNVERIFIED** | Explicit external pipelines, collision-related adapters, time parameterization and action execution mapping. |
| Native Doosan advanced motion primitives | **IMPLEMENTED wrappers; internal algorithms UNVERIFIED** | Joint/task spline, line/circle/blend/spiral/periodic calls delegate to DRFL/controller. |
| Alternate vendor trajectory plugin | **PARTIALLY IMPLEMENTED / build-disabled** | Linear interpolation source has timing/input defects; not the selected standard controller. |
| Whole-body/mobile execution | **PARTIALLY IMPLEMENTED** | Arm action forwarding and base profile output exist; not verified closed-loop coordinated path execution. |
| Actual Jazzy compatibility, action availability, tracking, collision results, timing and hardware safety | **UNVERIFIED** | No runtime work was authorized or performed. |

The repository has substantive trajectory-generation code, not merely theoretical notes or declared dependencies. It currently combines a custom sampled-motion prototype with external planning/execution facilities. **Trajectory generation is implemented; a complete constrained, collision-free, feedback-verified custom motion pipeline is not established by the source.**
