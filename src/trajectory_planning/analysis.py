from datetime import datetime, timezone
import importlib
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace

import numpy as np

from trajectory_planning import analysis_sources as sources
from trajectory_planning.analysis_outputs import plot_results, save_data, save_report, write_csv
from trajectory_planning.validation import KEYS, REQUIRED, UNITS, analyze, boundary_check, overall


ASSUMPTIONS = (
    "Nominal JTC splines use supplied q/qd/qdd and serialized timestamps, at unit trajectory-clock speed. "
    "The first point at t=0 has no positive-duration blend from a mismatched prior state. "
    "Successful final hold repeats final fields; an exterior rest extension requires zero final derivatives. "
    "The inspected URDF has six bounded revolute joints, so wraparound is disabled. "
    "Live controller parameters, prior velocity/acceleration and speed scaling remain unverified. "
    "Position-only speed-scaling input and hardware scaling interfaces can change the trajectory clock; "
    "variable scaling is unsupported. JTC command lookahead is one update period. "
    "Hardware dt filtering, zero real-mode SDK acceleration and fixed virtual-mode dynamics are outside reconstruction."
)
MODEL = (
    "FK is the identified MDH base to link_6 flange, with joint_1..joint_6 in radians. "
    "No attached TCP transform is applied. Nominal URDF geometry differs; live base/flange/TCP calibration is unverified. "
    "The spatial geometric Jacobian is [dp/dq; vee((dR/dq) R.T)], expressed in the MDH base at the flange origin. "
    "Normalization is Jn=[Jv/L; Jw], with L=abs(a3)+abs(d4)+abs(d6) metres; SVD metrics are dimensionless."
)
REFINEMENT = (
    "Adaptive endpoints and midpoint; interval <=0.05 s, exact polynomial joint excursion <=0.02 rad, "
    "midpoint curvature <=1e-5 m and <=1e-4 rad, sigma curvature <=0.05*max(1e-12,abs(mid sigma)), "
    "condition curvature <=0.05*max(1,abs(mid condition)); threshold crossings refine; maximum depth=10. "
    "Unavailable or nonfinite evaluations end refinement with an unresolved leaf. "
    "These are sampling controls, not acceptance thresholds. Unresolved leaves are recorded. "
    "Finite sampling does not prove continuous singularity avoidance or Cartesian accuracy."
)


# create a unique log before state acquisition or trajectory generation can fail
def begin_run(parsed):
    root = sources.ROOT / "temp"
    root.mkdir(exist_ok=True)
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
    directory = Path(tempfile.mkdtemp(prefix=f"trajectory_analysis_{stamp}_", dir=root))
    log = (directory / "terminal.log").open("w", buffering=1)

    def emit(message):
        print(message, flush=True)
        log.write(str(message) + "\n")

    run = dict(directory=directory, log=log, emit=emit, statuses=[], phases={}, parsed=parsed,
               metadata=[], context_rows=[], policy={})
    emit(f"output directory: {directory}")
    emit("Analysis is informational: it does not gate or change normal execution. No motion is commanded.")
    emit(f"planner={parsed.planner}; requested duration={parsed.duration} s; dt={parsed.dt} s; start={parsed.start}; end={parsed.end}")
    emit("Joint state will be read through the existing interface; calculated references are not physical measurements.")
    return run


# retain missing context without discarding valid generated arrays
def context_row(run, category, check, value, status="BLOCKED/UNVERIFIED"):
    row = dict(category=category, check=check, location="run", joint="all", time_s="", value=value,
               threshold="verified context required", margin="", status=status, units="", source="source inspection")
    run["context_rows"].append(row)
    run["emit"](" | ".join(f"{key}={value}" for key, value in row.items()))


# receive measured state and the existing model without initializing any interface
def configure_run(run, motion, kinematics, node, measured_q, pose_check):
    emit = run["emit"]
    run.update(motion=motion, kinematics=kinematics, measured_q=np.array(measured_q, copy=True))
    run["args"] = SimpleNamespace(
        kinematics=kinematics, joint_names=list(node.joint_names), units=("s", "rad", "rad/s", "rad/s^2"),
        max_depth=10, max_interval=0.05, joint_resolution=0.02, position_refinement=1e-5,
        orientation_refinement=1e-4, sigma_refinement=0.05, plot_dt=0.005,
        waypoint_tolerances=pose_check.__defaults__, reference_q=None, cartesian_waypoints=None,
    )
    provenance = f"Measured initial q (rad): {measured_q.tolist()}; existing JointState subscription {node.resolve_topic_name('/joint_states')}. Only joint position is acquired; freshness and physical origin are unverified."
    run["metadata"].extend([provenance, ASSUMPTIONS, MODEL, REFINEMENT])
    for line in run["metadata"]:
        emit(line)
    missing = ["jerk_limits_rad_s3", "position_error_m", "orientation_error_rad", "min_sigma", "max_condition"]
    emit(f"missing required thresholds: {missing}; no explicit jerk-jump rejection policy; jumps remain informational")
    run["metadata"].append(f"Missing required thresholds: {missing}. No physical thresholds are inferred. Original Cartesian waypoint checks retain check_pose tolerances {pose_check.__defaults__}; these do not define an intermediate-path policy.")
    bounds = np.array(node.joint_limits, dtype=float)
    run["limits"] = [
        ("q", bounds[:, 0], bounds[:, 1], "utils/m1013_joint_interface.py:M1013JointInterface.joint_limits"),
        ("qd", -motion.MOVEIT_VELOCITY_LIMITS, motion.MOVEIT_VELOCITY_LIMITS, "m1013_trajectory.py:MOVEIT_VELOCITY_LIMITS"),
        ("qdd", -motion.MOVEIT_ACCELERATION_LIMITS, motion.MOVEIT_ACCELERATION_LIMITS, "m1013_trajectory.py:MOVEIT_ACCELERATION_LIMITS"),
    ]
    joint_types = []
    try:
        limits, joint_types = sources.limit_sources(motion)
        run["limits"].extend(limits)
    except Exception as error:
        context_row(run, "controller", "configured limits unavailable", str(error))
    for key, low, high, source in run["limits"]:
        emit(f"limits: {key}; lower={low.tolist()}; upper={high.tolist()}; source={source}")
    try:
        model = importlib.import_module("m1013.m1013_mdh")
        run["metrics"], length = sources.geometric_model(kinematics, model, None)
        run["metadata"].append(f"Jacobian normalization L={length} m.")
        emit(run["metadata"][-1])
    except Exception as error:
        context_row(run, "singularity", "geometric model unavailable", str(error))

        def unavailable(q):
            raise ValueError("geometric model unavailable; see context diagnostics")

        run["metrics"] = unavailable
    params, version = {}, "unavailable"
    try:
        params, version = sources.controller_evidence(sources.CONTROLLER)
        emit(f"installed controller version={version}; YAML={sources.CONTROLLER}; parameters={params}")
        if version != "4.40.1":
            context_row(run, "controller", "reviewed controller version", f"{version}; reviewed 4.40.1")
        if params.get("interpolation_method", "splines") != "splines":
            context_row(run, "controller", "interpolation method", "not splines; reconstructed quintics are hypothetical")
        if params.get("joints") != sources.JOINTS:
            context_row(run, "controller", "controller joint order", str(params.get("joints")))
        if params.get("command_interfaces") not in (["position"], ["position", "velocity"]):
            context_row(run, "controller", "command interfaces", str(params.get("command_interfaces")))
        scaling = params.get("speed_scaling", {})
        factor = params.get("speed_scaling.initial_scaling_factor", scaling.get("initial_scaling_factor", 1.0))
        state = params.get("speed_scaling.state_interface", scaling.get("state_interface", ""))
        if factor != 1.0 or state:
            context_row(run, "controller", "speed scaling", f"factor={factor}; state interface={state}; only unit clock reconstructed")
    except Exception as error:
        context_row(run, "controller", "installed configuration unavailable", str(error))
    if joint_types != ["revolute"] * 6:
        context_row(run, "controller", "wraparound assumption", str(joint_types))
    context_row(run, "controller", "live controller applicability", "active controller, remappings, parameters, clock and prior derivatives unverified")
    context_row(run, "cartesian", "base and TCP calibration", MODEL)
    run["metadata"].append(f"Controller version {version}; nominal installed YAML {sources.CONTROLLER}; parameters {params}.")
    paths = [sources.MOVEIT, sources.URDF, sources.INTERFACES, sources.CONTROLLER, sources.PACKAGE,
             sources.ROOT / "src/m1013/m1013_cartesian_line.py", sources.ROOT / "src/m1013/m1013_trajectory.py",
             sources.ROOT / "src/m1013/m1013_inverse_kinematics.py", sources.ROOT / "src/m1013/m1013_mdh.py",
             sources.ROOT / "src/inverse_kinematics/pieper_ik.py", sources.ROOT / "src/utils/mdh.py",
             sources.ROOT / "src/utils/m1013_joint_interface.py", sources.ROOT / "src/utils/joint_controller.py",
             sources.ROOT / f"src/trajectory_planning/{run['parsed'].planner}.py",
             sources.ROOT / "src/trajectory_planning/lspb.py",
             sources.VENDOR / "dsr_hardware2/src/dsr_hw_interface2.cpp",
             Path("/opt/ros/jazzy/include/joint_trajectory_controller/joint_trajectory_controller/trajectory.hpp"),
             Path("/opt/ros/jazzy/include/joint_trajectory_controller/joint_trajectory_controller/interpolation_methods.hpp"),
             Path("/opt/ros/jazzy/include/joint_trajectory_controller/joint_trajectory_controller_parameters.hpp"),
             Path("/opt/ros/jazzy/share/sensor_msgs/msg/JointState.msg"),
             Path("/opt/ros/jazzy/share/builtin_interfaces/msg/Duration.msg"),
             *Path(__file__).parent.glob("*.py")]
    fingerprints = {}
    for path in paths:
        try:
            fingerprints.update(sources.fingerprints([path]))
        except OSError as error:
            fingerprints[str(path)] = f"unavailable: {error}"
    snapshot = dict(sources=fingerprints, controller_parameters=params, controller_version=version,
                    arguments=vars(run["parsed"]), measured_initial_q_rad=measured_q.tolist(),
                    joint_names=run["args"].joint_names, units=run["args"].units, policy=run["policy"],
                    controller_source="https://github.com/ros-controls/ros2_controllers/tree/4.40.1/joint_trajectory_controller/src",
                    assumptions=ASSUMPTIONS, model=MODEL, refinement=REFINEMENT)
    (run["directory"] / "source_snapshot.json").write_text(json.dumps(snapshot, indent=2))


# evaluate the existing continuous reference adapter without generating joint paths
def cartesian_reference(motion, kinematics, planner, start_q, target, duration):
    initial = kinematics.forward_kinematics(start_q)
    start_vector = motion.rotation_to_vector(initial[:3, :3])
    end_vector = motion.nearest_rotation_vector(motion.rotation_to_vector(target[:3, :3]), start_vector)

    def intended(time):
        progress = sources.progress_value(planner, min(duration, max(0.0, time)), duration)
        pose = np.eye(4)
        pose[:3, 3] = initial[:3, 3] + progress * (target[:3, 3] - initial[:3, 3])
        pose[:3, :3] = motion.vector_to_rotation(start_vector + progress * (end_vector - start_vector))
        return pose

    return intended


# use fk of the existing joint-space law for positioning rather than a cartesian line
def positioning_reference(kinematics, planner, measured_q, start_q):
    initial, final = np.array(measured_q, copy=True), np.array(start_q, copy=True)

    def intended(time):
        progress = sources.progress_value(planner, min(5.0, max(0.0, time)), 5.0)
        return kinematics.forward_kinematics(initial + progress * (final - initial))

    return intended


# report a generation or dependent failure while retaining prior phase diagnostics
def record_failure(run, name, error):
    output = run["directory"] / name
    output.mkdir(exist_ok=True)
    run["statuses"].append("BLOCKED/UNVERIFIED")
    run["emit"](f"{name}: BLOCKED/UNVERIFIED: {error}")
    report = output / "validation_report.md"
    with report.open("a") as stream:
        stream.write(f"\n\nBLOCKED/UNVERIFIED: {error}\n\nSee ../terminal.log and available diagnostic files. Missing segments are not fabricated. Analysis is informational and does not change normal execution.\n")
        if name not in run["phases"]:
            for category in REQUIRED:
                run["emit"](f"CATEGORY {name}/{category}: BLOCKED/UNVERIFIED; unavailable after {error}")
                stream.write(f"- {category}: BLOCKED/UNVERIFIED\n")


# analyze only the arrays supplied by the cartesian entry point
def analyze_segment(run, name, trajectory, intended, reference_q, description, cartesian=None, orientation=None, requested_start=None):
    output = run["directory"] / name
    output.mkdir(exist_ok=True)
    emit = run["emit"]
    emit(f"ANALYSIS {name}: {description}; samples={len(trajectory['t'])}; duration={trajectory['t'][-1]} s; initial calculated q={trajectory['q'][0].tolist()}; output={output}")
    np.savez(output / "original_arrays.npz", **trajectory)
    args = SimpleNamespace(**vars(run["args"]))
    args.reference_q = np.array(reference_q, copy=True)
    args.cartesian_waypoints = cartesian
    args.waypoint_orientation = None if orientation is None else np.array(orientation, copy=True)
    if name != "cartesian":
        args.waypoint_tolerances = (None, None)
    result = analyze(trajectory, intended, run["metrics"], run["limits"], run["policy"], args, emit)
    run["phases"][name] = result
    result["derivative_label"] = "waypoint finite-difference qd/qdd (rest endpoints assigned)" if name == "cartesian" else "original planner analytic qd/qdd"
    result["rows"].extend(dict(row) for row in run["context_rows"])
    if requested_start is not None:
        actual = run["kinematics"].forward_kinematics(reference_q)
        for check, value, threshold, units in (
            ("requested start position", np.linalg.norm(actual[:3, 3] - requested_start[:3, 3]), run["args"].waypoint_tolerances[0], "m"),
            ("requested start orientation", run["kinematics"].orientation_error(requested_start[:3, :3], actual[:3, :3]), run["args"].waypoint_tolerances[1], "rad"),
        ):
            row = dict(category="cartesian", check=check, location="planned starting configuration", joint="all", time_s=0.0,
                       value=float(value), threshold=threshold, margin=float(threshold - value),
                       status="PASS" if np.isfinite(value) and value <= threshold else "FAIL", units=units,
                       source="m1013_cartesian_line.check_pose; intended start has not been physically reached")
            result["rows"].append(row)
            emit(" | ".join(f"{key}={value}" for key, value in row.items()))
    for category in result["categories"]:
        result["categories"][category] = overall(row["status"] for row in result["rows"] if row["category"] == category)
        emit(f"FINAL CATEGORY {name}/{category}: {result['categories'][category]}")
    result["overall"] = overall(result["categories"].values())
    run["statuses"].append(result["overall"])
    metadata = "\n\n".join([description, *run["metadata"],
        f"Planner {run['parsed'].planner}; duration {trajectory['t'][-1]} s; samples {len(trajectory['t'])}; requested dt {run['parsed'].dt} s. Phase times restart at zero.",
        "Limit sources: " + "; ".join(sorted(set(source for key, low, high, source in run["limits"])))])
    save_data(output, trajectory, result)
    try:
        images = plot_results(output, trajectory, result, run["limits"], run["policy"])
    except Exception as error:
        images = []
        record_failure(run, name, f"plots unavailable: {error}; diagnostic CSVs retained")
        metadata += f"\n\nPlots BLOCKED/UNVERIFIED: {error}; available CSVs are retained."
    save_report(output, metadata, result, images)
    emit(f"{name}: OVERALL {result['overall']}; output={output}")
    return result


# compare calculated adjacent phases using the same boundary policy as interior joins
def analyze_transition(run):
    previous, following = (run["phases"].get(name) for name in ("positioning", "cartesian"))
    if previous is None or following is None or not previous["boundaries"] or not following["boundaries"]:
        return
    last = max(row["boundary"] for row in previous["boundaries"])
    checks, jumps = [], []
    for order, key in enumerate(KEYS):
        for joint in range(6):
            left = next(row for row in previous["boundaries"] if row["boundary"] == last and row["joint"] == joint + 1 and row["derivative"] == key)
            right = next(row for row in following["boundaries"] if row["boundary"] == 0 and row["joint"] == joint + 1 and row["derivative"] == key)
            tolerance = max(left["numerical_tolerance"], right["numerical_tolerance"])
            jump, threshold, margin, status = boundary_check(order, joint, left["left"], right["right"], tolerance, run["policy"])
            row = dict(category="jerk_jumps" if order == 3 else "continuity", check=f"phase boundary {key}",
                       location="positioning end -> cartesian start; assumed adjacent phases", joint=joint + 1,
                       time_s=left["time_s"], value=jump, threshold=threshold, margin=margin, status=status,
                       units=UNITS[order], source="calculated one-sided nominal derivatives; actual inter-goal dwell unverified")
            checks.append(row)
            jumps.append(dict(joint=joint + 1, derivative=key, time_s=left["time_s"], left=left["left"],
                              right=right["right"], jump=jump, numerical_tolerance=tolerance, status=status))
            run["emit"](" | ".join(f"{key}={value}" for key, value in row.items()))
    write_csv(run["directory"] / "phase_boundary_checks.csv", checks)
    write_csv(run["directory"] / "phase_boundary_jumps.csv", jumps)
    run["statuses"].append(overall(row["status"] for row in checks))


# finish even when only state or generation failure evidence is available
def finish_run(run):
    analyze_transition(run)
    statuses = run["statuses"] + [row["status"] for row in run["context_rows"]]
    status = overall(statuses or ["BLOCKED/UNVERIFIED"])
    links = [f"- [{path.parent.name} report]({path.relative_to(run['directory'])})"
             for path in sorted(run["directory"].glob("*/validation_report.md"))]
    report = [f"# Trajectory analysis: {status}", "",
              "Analysis is informational: it does not gate or change normal execution. No motion commanded.", "",
              "Only the initial JointState positions are received measurements. All trajectories, FK errors and singularity metrics are calculated references.",
              *run["metadata"], "", *links, "",
              "See terminal.log, source_snapshot.json, per-phase tables and available phase_boundary_checks.csv / phase_boundary_jumps.csv. Missing artifacts and thresholds are recorded; finite sampling is not a continuous proof."]
    (run["directory"] / "validation_report.md").write_text("\n\n".join(report) + "\n")
    run["emit"](f"RUN OVERALL {status}; output directory={run['directory']}")
    return 1 if status == "FAIL" else (2 if status == "BLOCKED/UNVERIFIED" else 0)


# close only local output resources without any controller cleanup
def close_run(run):
    run["log"].close()
