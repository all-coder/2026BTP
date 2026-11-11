# M1013 circular Cartesian motion

`src/m1013/m1013_cartesian_circle.py` plans a fixed-orientation flange arc in the identified MDH base frame. It requires exactly one of `--plan` and `--execute`. Planning reads measured joints through ROS and performs the same trajectory validation as execution, then returns without sending any positioning or circular goal. It does not run the separate plotting/analysis workflow used by the line script.

## Files and reuse

- Added `src/m1013/m1013_cartesian_circle.py`: plane geometry, circular waypoints, CLI and orchestration.
- Modified `src/m1013/m1013_trajectory.py`: extracted its existing sequential IK and time differentiation into `cartesian_waypoints(progress, current_q, poses)`. The existing `cartesian_path()` still generates its original line and angle-axis interpolation, then uses this helper. Joint-space planning and execution are unchanged.
- Added this usage, theory and manual-review record. The pre-existing modification to `materials/usage.txt` was left untouched.

Existing functionality reused:

| Source | Functions used |
| --- | --- |
| `m1013_cartesian_line.py` | `load_motion`, `check_pose`, `validate_motion`, `confirm_configuration` |
| `m1013_trajectory.py` | `load_planner`, `solve_pose`, extracted `cartesian_waypoints`, `trajectory_message`, `execute_trajectory` |
| `m1013_inverse_kinematics.py` | `forward_kinematics`, `rpy_to_rotation`, `rotation_to_rpy`, `orientation_error`; `nearest_equivalent` remains used by `solve_pose` |
| `inverse_kinematics/pieper_ik.py` | `solve`, through the existing pose solver |
| `trajectory_planning/` | existing `lspb.plan`, `cubic_bspline.plan`, `quintic.plan`, including their shared sampling |
| `utils/m1013_joint_interface.py` | measured-state subscription, joint validation and stop interface |
| `trajectory_validation/sources.py` | `limit_sources`, reading the checked-in MoveIt YAML, URDF and ros2_control bounds |

No planner, FK/IK solver, controller transport or cancellation procedure was reimplemented. No dependency or controller configuration was added or changed.

## Geometry and time law

Let `c` be the center, `r > 0` the radius, `n` the unit normal, and `u,v` orthonormal in-plane axes with `v = n cross u` and `u cross v = n`. All vectors are expressed in the identified MDH base frame. For a scalar planner output `s(t)` from zero to one:

```text
theta(t) = theta0 + signed_sweep * s(t)
p(t) = c + r * (cos(theta(t)) * u + sin(theta(t)) * v)
R(t) = R_fixed
```

Angles in this equation are radians. CLI angles are degrees. Positive signed sweep is anticlockwise (`ccw`) when viewed from the positive normal toward the center; `cw` negates the sweep. `--sweep` is a positive magnitude in `(0,360]`. The starting angle is reduced modulo 360 before trigonometry.

Orthonormality gives `norm(p-c)=r` and `dot(n,p-c)=0` in exact arithmetic. Defining tangent `a=-sin(theta)*u+cos(theta)*v` and radial vector `b=cos(theta)*u+sin(theta)*v` gives:

```text
theta_dot = signed_sweep * s_dot
theta_ddot = signed_sweep * s_ddot
p_dot = r * theta_dot * a
p_ddot = r * theta_ddot * a - r * theta_dot**2 * b
```

The second term is centripetal acceleration, including during LSPB's constant-progress-speed portion. The implementation obtains joint derivatives by the existing `np.gradient(q,t,axis=0,edge_order=2)` and then `np.gradient(qd,t,axis=0,edge_order=2)`, so it retains the effect of curved geometry without mistaking scalar derivatives for Cartesian or joint derivatives. It never differentiates against `s` or clips interior derivatives.

The existing endpoint rules remain: set endpoint joint velocity to zero when the scalar analytical velocity is zero; set endpoint joint acceleration to zero only when both scalar velocity and acceleration are zero. LSPB has nonzero endpoint acceleration and acceleration jumps; quintic and the repository's repeated-endpoint cubic B-spline have zero endpoint velocity and acceleration.

| Plane | Zero-angle axis `u` | Positive-angle axis `v` | Normal `n` |
| --- | --- | --- | --- |
| `xy` | +X | +Y | +Z |
| `xz` | +X | +Z | -Y |
| `yz` | +Y | +Z | +X |

`--normal NX NY NZ` replaces `--plane`. Its magnitude is ignored. `--plane-x UX UY UZ` is projected into the selected plane and normalized to define zero angle; it need not already be perpendicular to the normal. Without `--plane-x`, an arbitrary plane uses the base coordinate axis least aligned with its normal. The script prints both resulting in-plane axes. Zero vectors and nearly parallel normal/zero-angle directions are rejected. Scaling before normalization prevents overflow/underflow for extreme finite direction vectors; a final cross product removes projection roundoff along the normal.

Every pose contains exactly the same rotation matrix, defaulting to FK of the initially measured joints. `--pose ROLL PITCH YAW` instead supplies a fixed base-frame orientation using the existing `Rz(yaw) @ Ry(pitch) @ Rx(roll)` convention. There is no tangent-following orientation or additional TCP transform.

## Planning and execution flow

1. Validate CLI geometry, timing and plane basis. Load existing planners/model and independently sourced model limits. Reuse the loader that suppresses the MDH model's import-time documentation write.
2. Read and validate measured initial joints. Destroy the interface's direct servo publisher immediately after construction.
3. Generate the scalar progress and all circular poses. Reject angular steps of 90 degrees or more to prevent gross angular undersampling. A full revolution explicitly reuses the first Cartesian position as its final position.
4. Solve and check the starting pose against the measured IK reference. If joints and pose already agree within `1e-6` rad/m tolerances, reuse the measured joints; otherwise prepare a separate approach.
5. Use the shared continuous IK/time-differentiation helper. Check FK of every joint sample against its intended pose with the line script's existing `1e-6` m/rad tolerances. A full circle does not force the last joint vector to equal the first: continuity and joint limits govern the final joint configuration.
6. Run the existing joint, derivative, continuity and branch-start checks, all additional bounds returned by `limit_sources`, and ROS timestamp serialization. Plan and validate the approach too. Both phases finish these checks before either can execute.
7. With `--plan`, print the plan description and return. Exit zero means the implemented sampled checks accepted the generated arrays; it does not certify physical safety or live controller applicability. No plotting files are generated.
8. With `--execute`, confirm that measured joints still match the planning state before an approach, execute that complete FJT goal if needed, confirm measured arrival at the circle start, execute the arc as one complete FJT goal, and confirm the measured endpoint. Existing action rejection, timeout, cancellation and stop fallback remain in charge of active motion.

Approach time is independent of arc time. The approach uses the selected joint planner, `--positioning-duration`, and interval `min(dt,0.02,positioning_duration/2)`. It is a joint-space move: the flange orientation and Cartesian path between its endpoints are unconstrained. The planned circle has zero starting joint velocity; measured configuration is confirmed before execution, without establishing measured standstill. The existing arrival checks allow `5e-3` rad joint error, `3e-3` m position error and `1e-3` rad orientation error, including their existing settling wait.

The original execution validator has wider position constants than the actual checked-in MoveIt YAML. Circular motion additionally uses the existing `limit_sources()` reader to enforce all these sources on both phases, including the tighter MoveIt positions. Existing linear/joint scripts retain their original behavior. Missing or invalid model limit files cause failure before execution. No source bound is silently relaxed or used to modify generated samples.

## Textbook references

References are to the supplied `materials/introduction_to_robotics.pdf`, John J. Craig, *Introduction to Robotics: Mechanics and Control*. Printed page numbers are eight less than one-based PDF page numbers in this file.

- Section 4.2, pp. 101-106: workspace, multiple IK solutions, joint limits and choosing a solution near the current configuration.
- Section 4.9, p. 126: converting tool/station goals into the frame expected by inverse kinematics. This implementation uses the existing MDH base/flange convention directly.
- Sections 7.1-7.2, pp. 201-203: trajectory position/velocity/acceleration, pose path points, timing and smoothness.
- Section 7.3, pp. 209-210, equations (7.16)-(7.18): quintic endpoint constraints. Pages 210-216 discuss linear segments with parabolic blends. The cubic B-spline is reused from the repository; this is not a claim that Craig presents its exact knot/control construction.
- Section 7.4, pp. 216-219: defining Cartesian position/orientation as functions of time and applying IK after Cartesian generation. Page 217 explicitly includes circular shapes among possible Cartesian paths. The orthonormal-basis circle formula above is the implementation's geometric derivation, rather than a quoted textbook algorithm.
- Section 7.5, pp. 219-222: unreachable intermediate poses, large joint rates near singularities and solutions separated by joint limits.
- Section 7.6, pp. 222-224, equation (7.49): sampled Cartesian generation followed by inverse kinematics and numerical joint differentiation.

## Manual source review

Two manual passes covered the full new module, the modified Cartesian functions, all three planner implementations, FK/Pieper IK, joint interface/validation, action serialization/execution, limit-reading utilities and the relevant controller/launch configuration. No project module was imported or executed, and no test, compilation, numerical experiment, simulation, ROS launch or robot motion was run. No test files were created.

| Review item | Source-level finding |
| --- | --- |
| Circle mathematics | Checked the radius/plane identities and tangent/centripetal terms above. Only angular progress is time-parametrized; XYZ endpoints are never linearly interpolated to form the arc. |
| Frames and plane orientation | Traced MDH base to flange origin, named-plane handedness, normal sign and projected zero-angle vector. Fixed possible roundoff contamination by reconstructing `u` from `v cross n`. |
| Planner integration | Traced each existing scalar planner from `[0]` to `[1]`, including B-spline control repetition and endpoint basis evaluation. All use the same shared IK/derivative helper. |
| Timing and derivatives | Traced actual sampled times, including an appended shorter final interval, both `np.gradient` calls and analytical endpoint assignments. Serialization is checked in planning mode as well. |
| IK continuity | Each IK solve uses the preceding joint vector and nearest equivalent angles. Existing step/rate/acceleration limits reject detected discontinuities. No automatic alternate-branch search or rewinding is introduced. |
| Initial/final poses | The first joint vector is explicitly checked by FK; approach and arc share the planned start joints. Full-circle Cartesian closure is explicit while joint closure remains unconstrained. Both execution arrivals use existing measured checks. |
| Joint/trajectory limits | Preserved existing safety checks. Review found the existing position-constant/MoveIt-YAML mismatch; added circular-only enforcement through the existing independent limit reader, also for the approach. |
| ROS execution | Traced the explicit plan return before motion, both FJT calls, measured confirmations, signed derivative serialization, signal handling and existing cancellation/stop fallback. All trajectory checks precede the first goal. |
| Edge cases | Reviewed invalid/zero/nonfinite geometry, degenerate/near-parallel plane directions, normalized large starting angles, too few/coarse samples, coordinate overflow, unreachable poses, timestamp precision and invalid model files. Added an explicit coordinate-overflow rejection before starting IK. |
| Compatibility and duplication | Manually compared the line-generation and extracted IK/derivative calculations with their original source. Existing function signatures and line/joint CLI behavior remain available. Planners, model, line script and vendor files were not edited. |

After the basis, coordinate-overflow and independently sourced limit corrections, the final source and complete plan/execute flows were reviewed again. This is manual evidence only; numerical and runtime correctness remain unverified.

## Limitations

- Geometry and fixed orientation apply to the identified MDH flange, without an attached TCP offset. Mapping/calibration to the physical base, flange and tool remains unverified.
- Validation covers generated waypoints and their computed derivatives. It does not establish collision clearance, continuous singularity avoidance, continuous limits between samples, torque/payload suitability or physical tracking. Controller joint interpolation can depart from an exact Cartesian circle between waypoints.
- The existing nearest-branch solver can reject a path when its chosen branch exceeds a limit even if another branch might be usable. A closed Cartesian circle need not close in joint space. A complete revolution can fail due to joint winding or limits.
- Source YAML/URDF/Xacro limits are checked; live parameters, installed configuration agreement, action availability and measured standstill are not established by planning mode.
- Very small intervals, a short last interval or proximity to singularities can amplify finite-difference/IK noise and cause rejection. Angular steps below 90 degrees only prevent gross undersampling; choose a sufficiently small `dt` for the task. No smoothing, clipping or automatic retiming is applied.
- LSPB is continuous in position/velocity but has acceleration jumps. No jerk-limited claim is made. Exact qdd playback by the existing hardware path is unverified.
- Plan mode still requires the existing ROS environment and `/joint_states`; it is not an offline joint-seed mode. It prints a summary and validation errors without generating plots or exporting a trajectory file.

## Copy-paste commands

All numeric examples are illustrative. Their reachability and validation results were not evaluated. Both modes use the current measured configuration as the IK reference. Default orientation comes from that configuration, so changing the initial configuration can change the plan. Do not infer a safe physical path from these example coordinates.

In the command terminal, use the repository's existing Jazzy/CycloneDDS setup:

```bash
cd /home/niranjanm/main/btp/2026BTP
source /home/niranjanm/main/btp/2026BTP/scripts/init.bash
export PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}"
```

An existing driver must already publish measured joints. The following commands plan only and send no motion goals.

Full 360-degree XY circle, anticlockwise, LSPB:

```bash
python3 -m m1013.m1013_cartesian_circle --plan \
  --center 0.40 0.20 0.75 --radius 0.02 --plane xy \
  --start-angle 0 --sweep 360 --direction ccw \
  --planner lspb --duration 40 --dt 0.02 --positioning-duration 30
```

Partial XY arc, starting at 45 degrees and sweeping 120 degrees clockwise, quintic:

```bash
python3 -m m1013.m1013_cartesian_circle --plan \
  --center 0.40 0.20 0.75 --radius 0.02 --plane xy \
  --start-angle 45 --sweep 120 --direction cw \
  --planner quintic --duration 20 --dt 0.02 --positioning-duration 30
```

Full XZ circle with the cubic B-spline:

```bash
python3 -m m1013.m1013_cartesian_circle --plan \
  --center 0.40 0.20 0.75 --radius 0.02 --plane xz \
  --sweep 360 --direction ccw --planner cubic_bspline \
  --duration 40 --dt 0.02 --positioning-duration 30
```

Half YZ circle with the quintic planner:

```bash
python3 -m m1013.m1013_cartesian_circle --plan \
  --center 0.40 0.20 0.75 --radius 0.02 --plane yz \
  --sweep 180 --direction ccw --planner quintic \
  --duration 30 --dt 0.02 --positioning-duration 30
```

Full tilted circle in the plane normal to `(1,1,1)`, with projected +X defining zero angle:

```bash
python3 -m m1013.m1013_cartesian_circle --plan \
  --center 0.40 0.20 0.75 --radius 0.02 \
  --normal 1 1 1 --plane-x 1 0 0 --start-angle 30 \
  --sweep 360 --direction ccw --planner quintic \
  --duration 40 --dt 0.02 --positioning-duration 30
```

An explicitly fixed RPY orientation, rather than the measured orientation:

```bash
python3 -m m1013.m1013_cartesian_circle --plan \
  --center 0.40 0.20 0.75 --radius 0.02 --plane xy \
  --pose 0 90 0 --sweep 90 --direction ccw --planner quintic \
  --duration 20 --dt 0.02 --positioning-duration 30
```

Physical robot operation requires the existing real-mode bringup, if it is not already running. In a separate terminal, the repository's script is:

```bash
bash /home/niranjanm/main/btp/2026BTP/scripts/start_rviz_real.bash
```

That script selects `mode:=real model:=m1013 host:=192.168.137.100`; use it only for the matching physical robot/network. Avoid starting a second driver if one is already connected. The planning commands above do not require this script to be restarted.

The next two commands **move the connected robot**, including a separate joint-space approach when needed. Use the command-terminal setup above, and use geometry/orientation appropriate to the reviewed physical workspace.

Full XY circle:

```bash
python3 -m m1013.m1013_cartesian_circle --execute \
  --center 0.40 0.20 0.75 --radius 0.02 --plane xy \
  --start-angle 0 --sweep 360 --direction ccw --planner lspb \
  --duration 40 --dt 0.02 --positioning-duration 30 \
  --controller-name /dsr_controller2 \
  --trajectory-action /dsr_moveit_controller/follow_joint_trajectory
```

Partial clockwise XY arc:

```bash
python3 -m m1013.m1013_cartesian_circle --execute \
  --center 0.40 0.20 0.75 --radius 0.02 --plane xy \
  --start-angle 45 --sweep 120 --direction cw --planner quintic \
  --duration 20 --dt 0.02 --positioning-duration 30 \
  --controller-name /dsr_controller2 \
  --trajectory-action /dsr_moveit_controller/follow_joint_trajectory
```

Parameter meanings: XYZ and radius are metres; starting angle, positive sweep magnitude and optional RPY are degrees; `--direction` supplies the sweep sign; `--normal` and `--plane-x` are base-frame directions; arc duration, approach duration and `--dt` are seconds. The default plane is XY, direction is CCW, sweep is 360 degrees, start angle is zero, planner is LSPB, arc duration is 30 seconds, approach duration is 10 seconds and interval is 0.02 seconds. Endpoint time is appended exactly, so the last interval can be shorter than `--dt`. `--controller-name` identifies the Doosan stop service prefix, while `--trajectory-action` identifies the FJT execution endpoint. The stop fallback expects the existing `/<namespace>/<controller>/follow_joint_trajectory` action naming layout.
