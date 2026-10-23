# Current entry point

Use `m1013.m1013_cartesian_line --plan` as documented in [the integration notes](../trajectory_planning/ANALYSIS.md). Reusable implementation now resides under `trajectory_planning`; this directory preserves import compatibility. The earlier standalone documentation below is retained as historical context, not the supported integration interface.

# Standalone M1013 trajectory analysis (historical)

This command generates and analyzes trajectories without creating a ROS node, acquiring state, publishing, calling services, submitting actions, executing trajectories, cancelling, or stopping the robot. The six initial joints are explicitly supplied **assumptions**, even if their description refers to an earlier recording. This standalone analysis does not prevent the existing execution command from running and does not certify physical safety.

Implementation was reviewed manually as source only. No analysis invocation, numerical experiment, import check, syntax compilation, test, simulation, ROS launch, or physical command was performed during implementation. Dependencies are the project's existing NumPy, SymPy, Matplotlib, PyYAML and ROS Jazzy Python packages; no dependency or controller configuration was changed.

## Commands

From `/home/niranjanm/main/btp/2026BTP`, in an environment containing the existing ROS dependencies:

```bash
source /opt/ros/jazzy/setup.bash
source /home/niranjanm/main/btp/2026BTP/install/setup.bash

PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}" /usr/bin/python3 -B -m m1013.m1013_trajectory_analysis \
  --planner quintic --initial-units deg --initial-joints 0 -20 60 0 30 0 \
  --end 0.5 0.1 0.7 --duration 5 --dt 0.02

PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}" /usr/bin/python3 -B -m m1013.m1013_trajectory_analysis \
  --planner cubic_bspline --initial-units deg --initial-joints 0 -20 60 0 30 0 \
  --end 0.5 0.1 0.7 --duration 5 --dt 0.02
```

These numbers are illustrative assumed inputs; reachability and validation outcomes have not been evaluated. Replace them with the intended initial configuration and Cartesian endpoint. XYZ is metres in the identified MDH base frame; the endpoint is the flange origin. No tool offset is applied. `--initial-units rad` is also supported. Orientation is retained using the existing Cartesian helper. Both planner choices are explicit; existing execution defaults remain untouched.

Optional `--start X Y Z` follows the existing start-pose IK and positioning decision. If required, a separate five-second joint-space positioning trajectory is analyzed with `dt=min(requested dt,0.02)`. It is never executed. Its Cartesian reference is FK of the intended joint law, since a positioning joint move is not a Cartesian line. Main Cartesian analysis assumes that the calculated starting configuration has been reached. There is no measured confirmation. Each phase resets its nominal time to zero and saves in its own subdirectory.

Optional `--policy /absolute/path/policy.json` supplies verified thresholds. `policy.example.json` contains null placeholders, not usable physical thresholds. The accepted keys are:

| Key | Meaning |
| --- | --- |
| `source` | Required provenance description when supplying a file |
| `jerk_limits_rad_s3` | Six nonnegative absolute jerk limits |
| `position_error_m` | Maximum FK position error |
| `orientation_error_rad` | Maximum rotation-geodesic error |
| `min_sigma` | Minimum normalized geometric-Jacobian singular value |
| `max_condition` | Maximum normalized condition number, at least one |
| `jerk_jump_limits_rad_s3` | Optional six absolute left/right jump limits |

Missing jerk, Cartesian-error or singularity thresholds block their checks. Missing jump policy leaves jumps informational. Numerical boundary residual checks use `256*machine_epsilon*max(1, coefficient absolute sums, endpoint magnitudes)` separately for each joint and derivative; these are arithmetic checks, not physical tolerance choices. The selected rest-to-rest planners' original endpoint qd/qdd are checked against exactly zero. No arrays or thresholds are clamped, smoothed, relaxed or retimed.

## Generation and model provenance

`sources.load_planning()` reuses `m1013_cartesian_line.load_motion()`. That existing loader redirects the MDH module's import-time `open()` to an in-memory stream. The imported motion, kinematics and interface modules define execution functions/classes, but the new command never instantiates their nodes or calls their motion, validation-gate, message, main, state-acquisition, stop or cleanup functions. The callable generation path is `load_planner()` -> existing `cartesian_path()` -> existing `solve_pose()` -> Pieper only. Its q/qd/qdd, differentiation and endpoint assignments are preserved. Positioning uses the selected existing joint planner and Pieper's calculated starting solution.

The intended continuous scalar reference uses the existing quintic equation and the existing B-spline `_basis_values()` with the six scalar endpoint controls and knots constructed by the current planner. This small evaluation adapter is necessary because the existing `plan()` accepts duration/dt rather than arbitrary evaluation times. It supports the default no-intermediate-controls law only. It does not reconstruct the intended Cartesian reference from the joint spline. Reference poses hold outside `[0,duration]` only to handle nanosecond rounding at the final sample. Original timestamps are always retained.

The FK is `m1013_inverse_kinematics.forward_kinematics()`, using the identified MDH constants, not the nominal URDF dimensions. The six joints follow joint_1 through joint_6 in radians. There is no existing full geometric Jacobian: `jacobian_ik._jacobian()` is a 3x6 numerical position Jacobian. Analysis differentiates the existing symbolic FK to obtain columns `[dp/dq_i; vee((dR/dq_i) R.T)]`, a 6x6 spatial geometric Jacobian expressed in the MDH base frame at the flange origin. No Jacobian IK solver is called.

Translation has units m/rad and rotation rad/rad. Normalize with `Jn=[Jv/L; Jw]`, where default `L=abs(a3)+abs(d4)+abs(d6)` metres is a documented link-length scale, or explicitly supply `--jacobian-length` in metres. This makes the row blocks comparable and the SVD metrics dimensionless under radians-as-dimensionless convention. Thresholds must correspond to this normalization. It is neither a universal singularity criterion nor a payload-dependent dynamic metric. MDH/URDF geometry differs; mapping to a live base, flange and tool/TCP calibration remains unverified.

Limits are read independently from the actual source MoveIt YAML, description URDF, ros2_control Xacro and existing motion validator constants. The actual MoveIt YAML position bounds differ from the constants labelled MoveIt in the existing execution code. Conflicts are retained, individually checked and reported. Configured acceleration bounds are not claimed as measured physical capabilities. No project jerk limit or normalized singularity threshold was found. Per-run source hashes, selected YAML, installed version, arguments and supplied thresholds are saved.

## Controller reconstruction

Local `/opt/ros/jazzy/share/joint_trajectory_controller/package.xml` identifies 4.40.1. Its installed interpolation header and generated parameter header select `splines` by default. Installed trajectory declarations specify quintic interpolation with q/qd/qdd. The review also used the matching upstream [trajectory implementation](https://github.com/ros-controls/ros2_controllers/blob/4.40.1/joint_trajectory_controller/src/trajectory.cpp) and [controller implementation](https://github.com/ros-controls/ros2_controllers/blob/4.40.1/joint_trajectory_controller/src/joint_trajectory_controller.cpp). No active controller was queried.

Default `--controller-config` is the workspace installed `dsr_controller2` YAML. `--controller-config` can identify another existing file, including a generated launch YAML. All curves remain explicitly nominal. Different versions, non-spline selection, changed joint order/wrapping or nonunit scaling are reported as unsupported/unverified. The separate MoveIt mock configuration is not assumed to be the active hardware configuration.

For each serialized interval h, use normalized u=(t-t0)/h and q(u)=sum(c_k*u^k). With c0=q0, c1=h*v0, c2=h²*a0/2, define D=q1-c0-c1-c2, V=h*v1-c1-2c2, A=h²*a1-2c2. Then c3=10D-4V+A/2, c4=-15D+7V-A, c5=6D-3V+A/2. The kth time derivative is the kth u derivative divided by h^k. Segment durations come from integer nanosecond differences, avoiding subtraction of rounded absolute seconds.

Extrema include endpoints and real roots of the next derivative: velocity for position, acceleration for velocity, jerk for acceleration, and snap for jerk. Root isolation recursively partitions by derivative roots, bisects sign changes for at most 80 steps to normalized width 1e-13, and includes stationary near-tangencies when the coefficient-normalized residual is at most `1e-12*polynomial_length`. Exact zero leading coefficients and constant/zero polynomials are handled. Near-tangency candidates add conservative evaluations. Plot resolution never determines extrema. This is floating-point numerical root isolation, not interval-arithmetic certification.

Exterior-rest boundaries are assumptions. In particular, non-rest final fields invalidate a rest extension and are reported by endpoint checks. Bounded jerk and continuity of jerk are separate; all left/right values and jumps are retained. Controller applicability remains BLOCKED/UNVERIFIED because this command cannot establish live parameters, pre-start state or frame/tool calibration. Nominal categories can still PASS or FAIL independently.

## Adaptive coverage and diagnostics

Every original waypoint receives FK, rotation-geodesic error, sigma_min and condition-number evaluation. Every segment receives endpoint and midpoint evaluations. Recursive subdivision accepts a leaf only when its width is at most 0.05 s, its exact polynomial joint excursion is at most 0.02 rad for every joint, midpoint error curvature is at most 1e-5 m and 1e-4 rad, sigma curvature is at most 5% of max(1e-12,mid sigma), and condition curvature is at most 5% of max(1,mid condition). Sampled threshold crossings trigger refinement. Default maximum depth is 10; leaves still exceeding criteria are unresolved. All values are sampling controls, not acceptance thresholds. CLI options expose these controls. Every segment is independently covered; dyadic samples are cached within a segment. There is no global sample or violation truncation.

Finite sampling cannot prove continuous singularity avoidance or continuous Cartesian accuracy. Branch IDs are unavailable from the current Pieper return contract and are explicitly unverified; raw-angle steps, excess revolutions and derivative secants are checked separately. Unexpected joint steps use the existing pi/2 policy and independently sourced velocity bounds. Checks never unwrap or modify joint samples. Missing required thresholds or unresolved checks prevent overall PASS. Known failures take precedence in the overall status, while blocked categories remain visible. Exit status is 0 for PASS, 1 for FAIL, 2 for BLOCKED/UNVERIFIED. Current live-context and branch limitations keep an otherwise passing run unverified.

Every check, waypoint result, configuration metric, segment candidate, margin, join and adaptive leaf is printed and saved. Physical feedback is absent. Controller tracking, wall-time playback, collisions, workspace obstacles, actuator torque, thermal/load limits, dynamics, TCP calibration, cancellation/stopping behavior and physical safety are outside this nominal analysis.

## Expected artifacts

One unique `temp/trajectory_analysis_<UTC timestamp>_<random suffix>/` directory contains `terminal.log`, `source_snapshot.json`, and a root `validation_report.md`. Within `cartesian/` and, when needed, `positioning/`:

- `joint_1.png` through `joint_6.png`: separate 2x2 q/qd/qdd/jerk grids, original values, nominal splines, independent limit lines, analytic candidates and violations; jerk segments and jump indicators remain separate.
- `singularity.png`, `endpoint_start.png`, `endpoint_end.png`.
- `original_waypoints.csv`, `original_arrays.npz` (unchanged arrays), `reconstructed_trajectory.csv` (both boundary sides retained).
- `extrema.csv`, `boundary_jumps.csv`, `singularity_cartesian_errors.csv`, `coverage.csv`, `checks.csv`, `violations_and_unverified.csv`.
- `validation_report.md` with status, provenance, coverage, assumptions, limits and margin summaries.

Dependent artifacts are unavailable when generation or reconstruction fails; reports and terminal logs identify the failure and any available original arrays are retained. No example output artifacts were generated during implementation.
