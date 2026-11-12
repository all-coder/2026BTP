# M1013 joint spline trajectories and validation

The Cartesian line and circle entry points use Approach A: compulsory Cartesian poses, sequential Pieper IK, one six-dimensional degree-five interpolating joint B-spline, and quintic time scaling. Existing joint planners remain available through `m1013.m1013_trajectory --space joint`. Cartesian CLI `--planner` choices remain accepted for compatibility; all Cartesian and associated positioning trajectories now use quintic timing, with `quintic` the Cartesian CLI default.

Implementation has been reviewed through source inspection only. No imports, syntax compilation, automated tests, builds, analysis runs, simulation, ROS commands, or physical motion were run during implementation.

## Pipeline

`--points N` means N intermediate Cartesian waypoints, excluding both endpoints. With `--points 15`, the line has 17 compulsory configurations: the starting joint configuration and 16 sequential IK solutions. Duration and sample interval do not determine the IK count. With an optional `--start`, a separate positioning IK solution and joint move may be required; both phases are validated before either can execute. The existing measured-state confirmation is retained before execution and after positioning. A hypothetical positioned start is not a measured arrival in planning mode.

Line positions and angle-axis orientation interpolation retain the existing geometry. Circle center, radius, plane basis, signed sweep, start angle and fixed base-frame flange orientation retain their meanings. Circle angular waypoint steps must be smaller than 90 degrees; increase `--points` to resolve them. A full circle explicitly closes its Cartesian pose, rejects a different final joint configuration (including an extra revolution), and uses periodic spline boundary conditions. Open splines use zero second and third *path* derivatives at both ends; these four boundary conditions permit degree five even with only two compulsory configurations. They do not force stops at intermediate waypoints.

The joint spline uses SciPy `make_interp_spline(..., k=5, axis=0)` with uniform parameters in [0,1]. Simple internal knots give C4 path continuity, including continuous jerk. Compulsory joint configurations are interpolation data, rather than the existing cubic planner's control polygon. Every compulsory pose is checked using the existing FK and pose tolerances. Pieper's optional branch lock retains the reference shoulder, elbow and wrist assembly modes; equivalent joint angles remain nearest to the preceding solution. Unreachable poses, branch loss, and excessive IK steps are rejected.

`quintic.time_scaling()` reuses the previous quintic equations and adds the analytical third derivative. For tau=t/T:

- s=10 tau^3 - 15 tau^4 + 6 tau^5
- sd=30 tau^2 (1-tau)^2/T
- sdd=60 tau (1-tau)(1-2tau)/T^2
- sddd=60 (1-6tau+6tau^2)/T^3

The analytical chain rule is qd=Q' sd, qdd=Q'' sd^2+Q' sdd, qddd=Q''' sd^3+3Q'' sd sdd+Q' sddd. No additional IK or numerical differentiation is used for trajectory samples. `qddd` is optional metadata; ROS messages keep the existing timestamps, positions, velocities and accelerations.

Quintic progress is inverted by bounded bisection at every compulsory parameter. Each resulting time interval is evenly subdivided with spacing at most `--dt` and at least one interior sample, so compulsory timestamps are explicit without almost coincident ordinary samples. Samples need not be globally uniform. Waypoint values are retained exactly in the message arrays; spline interpolation and inverse timing are checked to floating point tolerances. Nanosecond timestamp collapse is rejected. Controller reconstruction uses the same integer nanosecond conversion as message serialization.

## Required safety policy

Both entry points require `--safety-policy FILE`, including planning mode. Copy `policy.example.json` to an operator-owned path and fill in sourced limits and calibrated criteria. The template intentionally contains null values and is rejected until completed. No robot hardware jerk limits or calibrated singularity thresholds were found in the inspected configuration, so none are supplied by this implementation. A `source` string records provenance; software cannot authenticate that provenance or calibrate the supplied values.

| Key | Meaning |
| --- | --- |
| `source` | Nonempty provenance for the supplied values |
| `jerk_limits_rad_s3` | Six strictly positive joint jerk limits from verified specifications or configuration |
| `position_error_m` | Positive allowed Cartesian position deviation between compulsory poses |
| `orientation_error_rad` | Positive allowed rotation-geodesic deviation between compulsory poses |
| `min_sigma` | Positive minimum singular value for the normalized Jacobian below |
| `max_condition` | Maximum normalized condition number, at least one |
| `joint_overshoot_rad` | Optional allowed joint excursion beyond each span's endpoint envelope; default zero |
| `max_ik_step_rad` | Optional stricter IK joint step bound in (0, pi/2]; default the existing pi/2 bound |
| `jerk_jump_limits_rad_s3` | Optional six positive bounds on reconstructed controller jerk jumps, including exterior rest boundaries |

The default zero overshoot allowance also rejects reversals exceeding numerical residuals. Smooth paths with extrema between compulsory samples, especially circles, may require an explicitly reviewed positive allowance. Joint position limits and Cartesian tolerances continue to apply independently. Overshoot checks also compare total variation with endpoint displacement. No joint derivatives or positions are clipped.

Joint limits reuse `sources.limit_sources()` and the existing validator, both backed by `src/config.yaml` through `utils.config`. Position, velocity and acceleration bounds preserve the vendor MoveIt configuration; the existing ros2_control position and velocity caps also apply. The MoveIt position bounds are narrower than the nominal URDF bounds, and its Joint 3 velocity bound is 3.14 rather than 3.1416 rad/s. The effective velocity bounds are [2.0944, 2.0944, 3.14, 3.2, 3.2, 3.2] rad/s. Vendor files remain provenance references; the URDF still supplies joint types. Acceleration bounds are configuration values, not measured actuator capability.

The existing `sources.geometric_model()` differentiates the identified symbolic FK, evaluates the spatial geometric Jacobian [dp/dq; vee((dR/dq) R.T)], and computes singular values. Its normalization is Jn=[Jv/L; Jw], with L=abs(a3)+abs(d4)+abs(d6) metres. Metrics are dimensionless under the radians-as-dimensionless convention. Thresholds must be calibrated for this exact model, flange origin, base frame and normalization. The same symbolic transform is numerically evaluated for dense FK checks; no additional kinematic model is introduced.

Spline spans are converted to normalized polynomial coefficients. Existing root isolation and extrema utilities check position overshoot and joint bounds, including between compulsory waypoints. Continuous planned derivative bounds use path-derivative extrema and quintic maxima |sd|<=1.875/T, |sdd|<=10/(sqrt(3)T^2), |sddd|<=60/T^3. Products are bounded conservatively. Requested duration is a minimum: it is increased when needed, with a 2 percent numerical margin, and actual duration is printed. This is conservative uniform retiming, not time-optimal scaling or a torque-constrained planner.

Geometric checks evaluate endpoints and midpoints recursively, with path spacing at most 1/256 and polynomial joint excursion at most 0.02 rad per accepted leaf. Additional refinement responds to Cartesian-error curvature and singular-value/condition curvature relative to the configured margins. Refinement depth is limited to 14; unresolved coverage is rejected. Controller intervals receive the same checks with at least eight subdivisions per interval. These are sampling controls, not hardware tolerances. Finite sampling does not prove continuous Cartesian accuracy or singularity clearance; polynomial root calculations are floating point numerical checks, not interval-arithmetic certificates.

The nominal controller's quintic interpolation is reconstructed from the serialized q/qd/qdd samples. Position, velocity, acceleration and jerk extrema are checked for every interval using existing analytical polynomial derivatives and stationary roots. Position and clearance failures reject the geometry. Derivative violations increase duration and regenerate timing, with at most eight attempts. Optional jerk-jump bounds are also enforced; exact controller jerk continuity is unsupported and zero jump bounds are rejected.

Before an Approach A goal is submitted, the live selected controller's parameter service must confirm spline interpolation, joint order, supported command interfaces and unit clock scaling without external scaling interfaces. The local installed JTC version must be the reviewed 4.40.1. Missing or incompatible parameters reject execution. The existing complete FollowJointTrajectory goal, signed derivatives, cancellation and stop fallback remain in use. No direct servo fallback was added. Parameters changing after the check remain an external assumption.

## Commands

From the repository root in the existing sourced ROS environment, set `M1013_SAFETY_POLICY` to a completed, reviewed policy file:

```bash
export PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}"

python3 -m m1013.m1013_cartesian_line \
  --start 0.45 0.0 0.7 --end 0.5 0.1 0.7 \
  --points 15 --planner quintic --duration 5.0 --dt 0.02 \
  --safety-policy "${M1013_SAFETY_POLICY:?set a verified safety policy path}"

python3 -m m1013.m1013_cartesian_circle --execute \
  --center 0.45 0.0 0.7 --radius 0.05 --plane xy \
  --start-angle 0 --sweep 360 --direction ccw \
  --points 63 --planner quintic --duration 5.0 --dt 0.02 \
  --safety-policy "${M1013_SAFETY_POLICY:?set a verified safety policy path}"
```

Coordinates are illustrative, in metres in the identified MDH base frame. Reachability, clearance and actual required duration have not been evaluated. Omit line `--start` to use the measured current configuration without a positioning phase. Add `--plan` to the line command, or replace circle `--execute` with `--plan`, for planning without motion. Both planning modes still read measured joints through ROS. Line planning retains the existing terminal and PNG diagnostics under `temp/trajectory_analysis_*`; live controller and physical-context categories remain explicitly unverified. Circle planning prints the validated model-based plan without motion.

## Mathematical reference and limits

The primary reference is `materials/MR.pdf`, Modern Robotics, December 2019 preprint of the updated first edition:

- Section 5.3, pp. 189 onward: singularities as loss of Jacobian rank.
- Chapter 6, pp. 217 onward: IK multiplicity and reference-dependent solutions.
- Section 9.1, pp. 327-328, equations 9.1-9.2: separate geometric path and time scaling, with chain-rule derivatives.
- Section 9.2.2.1, pp. 332-333: quintic endpoint position, velocity and acceleration constraints.
- Section 9.3, pp. 336-338: via-point polynomial continuity and spline alternatives.
- Section 9.4, pp. 338 onward: actuator-constrained time scaling; this implementation does not implement that time-optimal algorithm.

SciPy interpolation boundary conditions, uniform waypoint parameters, inverse-time bisection, numerical margins, sampling/refinement rules and the policy schema are implementation decisions. The textbook's control-polygon convex-hull discussion is not an assertion that an interpolating spline remains inside the hull of the compulsory configurations.

Exact Cartesian line/circle motion and constant Cartesian orientation between compulsory configurations are not guaranteed by a joint spline; configured deviation tolerances govern acceptance. Existing Cartesian paths contain no collision checker, and this change does not create collision-free planning. Workspace obstacles, self-collision, TCP/base calibration, initial rest, measured-state freshness, tracking error, payload/torque/thermal limits, emergency stopping and physical acceleration/jerk require separate validation. The vendor hardware path filters commands, uses zero SDK acceleration in real mode and fixed virtual-mode dynamics. Controller quintics are C2; their bounded jerk can jump at sample boundaries even though the planned joint path has continuous internal jerk. Controller nominal limits do not certify physical robot limits or smoothness.
