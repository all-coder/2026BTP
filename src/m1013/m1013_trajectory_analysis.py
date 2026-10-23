#!/usr/bin/env python3

import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import tempfile
import traceback

import numpy as np

from trajectory_validation import sources
from trajectory_validation.outputs import plot_results, save_data, save_report
from trajectory_validation.validation import analyze, overall
from trajectory_planning.analysis import cartesian_reference, positioning_reference
from trajectory_planning.analysis_sources import read_policy


# analyze only explicitly supplied assumed state without any ros initialization
def main(argv=None):
    parser = argparse.ArgumentParser(description="Non-moving M1013 trajectory diagnostics; never commands ROS motion.")
    parser.add_argument("--planner", choices=("quintic", "cubic_bspline"), required=True)
    parser.add_argument("--initial-joints", nargs=6, type=float, required=True)
    parser.add_argument("--initial-units", choices=("rad", "deg"), required=True)
    parser.add_argument("--initial-description", default="user-supplied assumed configuration; not measured by this command")
    parser.add_argument("--start", nargs=3, type=float, help="optional Cartesian starting xyz in base frame, metres")
    parser.add_argument("--end", nargs=3, type=float, required=True, help="Cartesian ending xyz in base frame, metres")
    parser.add_argument("--duration", type=float, default=5.0)
    parser.add_argument("--dt", type=float, default=0.02)
    parser.add_argument("--policy", type=Path, help="JSON thresholds with source provenance; missing values block PASS")
    parser.add_argument("--controller-config", type=Path, default=sources.CONTROLLER)
    parser.add_argument("--jacobian-length", type=float, help="normalization length in metres; default abs(a3)+abs(d4)+abs(d6)")
    parser.add_argument("--max-depth", type=int, default=10)
    parser.add_argument("--max-interval", type=float, default=0.05)
    parser.add_argument("--joint-resolution", type=float, default=0.02)
    parser.add_argument("--position-refinement", type=float, default=1e-5)
    parser.add_argument("--orientation-refinement", type=float, default=1e-4)
    parser.add_argument("--sigma-refinement", type=float, default=0.05)
    parser.add_argument("--plot-dt", type=float, default=0.005)
    args = parser.parse_args(argv)
    for name in ("duration", "dt", "max_interval", "joint_resolution", "position_refinement",
                 "orientation_refinement", "sigma_refinement", "plot_dt"):
        if not np.isfinite(getattr(args, name)) or getattr(args, name) <= 0:
            parser.error(f"--{name.replace('_', '-')} must be positive and finite")
    if args.dt >= args.duration or not 0 <= args.max_depth <= 20:
        parser.error("dt must be smaller than duration; max-depth must be in [0,20]")
    if args.jacobian_length is not None and (not np.isfinite(args.jacobian_length) or args.jacobian_length <= 0):
        parser.error("jacobian-length must be positive and finite")
    for values in (args.initial_joints, args.start, args.end):
        if values is not None and not np.all(np.isfinite(values)):
            parser.error("joint and Cartesian inputs must be finite")
    directory_root = sources.ROOT / "temp"
    directory_root.mkdir(exist_ok=True)
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
    directory = Path(tempfile.mkdtemp(prefix=f"trajectory_analysis_{stamp}_", dir=directory_root))
    with (directory / "terminal.log").open("w", buffering=1) as log:
        def emit(message):
            print(message, flush=True)
            log.write(str(message) + "\n")

        emit(f"output directory: {directory}")
        emit("This standalone analysis does not prevent the existing execution command from running and does not certify physical safety.")
        emit("All trajectory and kinematic results are calculated; no physical feedback is acquired. No ROS node is created.")
        try:
            policy = read_policy(args.policy)
            motion, kinematics, model = sources.load_planning()
            args.kinematics = kinematics
            plan = motion.load_planner(args.planner)
            metrics, length = sources.geometric_model(kinematics, model, args.jacobian_length)
            limits, joint_types = sources.limit_sources(motion)
            params, version = sources.controller_evidence(args.controller_config)
            evidence_paths = [sources.MOVEIT, sources.URDF, sources.INTERFACES, args.controller_config, sources.PACKAGE,
                              sources.ROOT / "src/m1013/m1013_trajectory.py",
                              sources.ROOT / "src/m1013/m1013_cartesian_line.py",
                              sources.ROOT / f"src/trajectory_planning/{args.planner}.py",
                              sources.ROOT / "src/trajectory_planning/lspb.py",
                              sources.ROOT / "src/inverse_kinematics/pieper_ik.py",
                              sources.ROOT / "src/inverse_kinematics/jacobian_ik.py",
                              sources.ROOT / "src/m1013/m1013_inverse_kinematics.py",
                              sources.ROOT / "src/m1013/m1013_mdh.py", sources.ROOT / "src/utils/mdh.py",
                              sources.ROOT / "src/utils/m1013_joint_interface.py",
                              sources.VENDOR / "dsr_hardware2/src/dsr_hw_interface2.cpp",
                              Path("/opt/ros/jazzy/include/joint_trajectory_controller/joint_trajectory_controller/trajectory.hpp"),
                              Path("/opt/ros/jazzy/include/joint_trajectory_controller/joint_trajectory_controller/interpolation_methods.hpp"),
                              Path("/opt/ros/jazzy/include/joint_trajectory_controller/joint_trajectory_controller_parameters.hpp")]
            if args.policy:
                evidence_paths.append(args.policy)
            snapshot = dict(sources=sources.fingerprints(evidence_paths), controller_parameters=params,
                            controller_version=version, policy=policy,
                            arguments={key: str(value) if isinstance(value, Path) else value
                                       for key, value in vars(args).items() if key != "kinematics"})
            (directory / "source_snapshot.json").write_text(json.dumps(snapshot, indent=2))
            initial_q = np.array(args.initial_joints, dtype=float)
            if args.initial_units == "deg":
                initial_q = np.radians(initial_q)
            initial_pose = kinematics.forward_kinematics(initial_q)
            emit(f"planner={args.planner}; assumed initial q (rad)={initial_q.tolist()}; provenance={args.initial_description}")
            emit(f"duration={args.duration} s; dt={args.dt} s; requested start={args.start}; end={args.end}")
            emit(f"policy={policy}; missing required thresholds remain BLOCKED/UNVERIFIED")
            missing_thresholds = [key for key in ("jerk_limits_rad_s3", "position_error_m", "orientation_error_rad", "min_sigma", "max_condition")
                                  if policy.get(key) is None]
            emit(f"missing required thresholds: {missing_thresholds}")
            emit(f"controller version={version}; selected YAML={args.controller_config}; parameters={params}")
            emit(f"normalization: spatial geometric J=[dp/dq; vee(dR/dq R.T)] in identified MDH base, flange origin, joint_1..joint_6; Jn=[Jv/{length} m; Jw]")
            for key, low, high, source in limits:
                emit(f"limits: {key}; lower={low.tolist()}; upper={high.tolist()}; source={source}")
            assumptions = (
                "Nominal splines use all supplied q/qd/qdd and serialized timestamps; trajectory clock speed=1. "
                "Zero first timestamp provides no positioning blend from a mismatched prior state. "
                "Final success repeats the final fields; an exterior rest extension is valid only for a rest endpoint. "
                "All six inspected URDF joints are bounded revolute, so nominal wraparound is disabled. "
                "Live parameters, active controller, prior state, clock, speed scaling and hardware tracking are unverified. "
                "Position-only configurations can receive speed-scaling changes; variable scaling is unsupported here. "
                "Controller setpoints include a one-update-period lookahead; curves are in trajectory time, not wall time. "
                "Hardware dt filtering, zero real-mode SDK acceleration and fixed virtual-mode amovej dynamics are outside reconstruction."
            )
            emit(assumptions)
            refinement = (f"adaptive policy: endpoints+midpoint per interval; width<={args.max_interval} s; "
                          f"exact joint range<={args.joint_resolution} rad; midpoint curvature position<={args.position_refinement} m, "
                          f"orientation<={args.orientation_refinement} rad, sigma<={args.sigma_refinement}*max(1e-12,abs(mid sigma)); "
                          f"condition curvature<={args.sigma_refinement}*max(1,abs(mid condition)); "
                          f"threshold crossings refine; maximum depth={args.max_depth}. Finite sampling is not a continuous proof.")
            emit(refinement)
            model_note = "Identified MDH base to flange only; URDF nominal geometry differs and no attached tool/TCP transform is applied. Frame/tool calibration is unverified."
            emit(model_note)
            start_q = initial_q.copy()
            jobs = []
            if args.start is not None:
                target_start = motion.target_pose(initial_q, args.start, None)
                start_q = motion.solve_pose(target_start, initial_q)
                at_start = (np.linalg.norm(kinematics.task_difference(args.start, initial_pose[:3, 3])) <= 1e-3
                            and np.max(np.abs(initial_q - start_q)) <= 1e-3)
                if not at_start:
                    emit("positioning: separately analyze existing 5 s joint-space planner segment; orientation preserved only at endpoints; no move")

                    positioning_intended = positioning_reference(kinematics, args.planner, initial_q, start_q)
                    jobs.append(("positioning", lambda: plan(initial_q, start_q, 5.0, min(args.dt, 0.02)), positioning_intended,
                                 "5 s positioning; dt=min(requested dt,0.02); intended FK of joint-space law, not a Cartesian line"))
            target = motion.target_pose(initial_q, args.end, None)
            intended = cartesian_reference(motion, kinematics, args.planner, start_q, target, args.duration)
            jobs.append(("cartesian", lambda: motion.cartesian_path(plan, start_q, target, args.duration, args.dt), intended,
                         "Cartesian line with existing constant-orientation law; initial configuration remains assumed"))
            statuses = []
            for name, generate, reference, description in jobs:
                output = directory / name
                output.mkdir()
                emit(f"ANALYSIS {name}: {description}; directory={output}")
                result = None
                try:
                    trajectory = generate()
                    emit(f"{name}: sample count={len(trajectory['t'])}; duration={trajectory['t'][-1]} s; initial q={trajectory['q'][0].tolist()}")
                    # save before validation so a dependent diagnostic failure cannot erase generation
                    np.savez(output / "original_arrays.npz", **trajectory)
                    result = analyze(trajectory, reference, metrics, limits, policy, args, emit)
                    if args.start is not None:
                        actual_start = kinematics.forward_kinematics(start_q)
                        for check, value, threshold, units in (
                            ("requested start position", float(np.linalg.norm(actual_start[:3, 3] - target_start[:3, 3])),
                             policy.get("position_error_m"), "m"),
                            ("requested start orientation", kinematics.orientation_error(target_start[:3, :3], actual_start[:3, :3]),
                             policy.get("orientation_error_rad"), "rad"),
                        ):
                            state = "BLOCKED/UNVERIFIED" if threshold is None else (
                                "PASS" if np.isfinite(value) and value <= threshold else "FAIL")
                            row = dict(category="cartesian", check=check, location="start pose Pieper solution", joint="all",
                                       time_s=0.0 if name == "cartesian" else 5.0, value=value,
                                       threshold="missing" if threshold is None else threshold,
                                       margin="" if threshold is None else threshold - value, status=state, units=units,
                                       source="explicit policy; requested start pose compared with existing FK")
                            result["rows"].append(row)
                            emit(" | ".join(f"{key}={value}" for key, value in row.items()))
                    reasons = []
                    if version != "4.40.1":
                        reasons.append(f"installed version {version} differs from reviewed 4.40.1")
                    if params.get("interpolation_method", "splines") != "splines":
                        reasons.append("selected interpolation is not splines; quintic curves are hypothetical")
                    if params.get("joints") != sources.JOINTS:
                        reasons.append("selected controller joint order does not match six-joint analysis")
                    if params.get("command_interfaces") not in (["position"], ["position", "velocity"]):
                        reasons.append("selected command-interface combination is outside reviewed configurations")
                    if joint_types != ["revolute"] * 6:
                        reasons.append("URDF wraparound assumptions changed")
                    scaling = params.get("speed_scaling", {})
                    factor = params.get("speed_scaling.initial_scaling_factor", scaling.get("initial_scaling_factor", 1.0))
                    scaling_state = params.get("speed_scaling.state_interface", scaling.get("state_interface", ""))
                    if factor != 1.0 or scaling_state:
                        reasons.append("selected speed scaling differs from supported unit trajectory clock")
                    reasons.extend(["live controller configuration and startup state unverified", model_note])
                    for reason in reasons:
                        row = dict(category="controller", check="model applicability", location=name, joint="all",
                                   time_s="", value=reason, threshold="verified nominal mapping required", margin="",
                                   status="BLOCKED/UNVERIFIED", units="", source=str(args.controller_config))
                        result["rows"].append(row)
                        emit(" | ".join(f"{key}={value}" for key, value in row.items()))
                    for category in result["categories"]:
                        result["categories"][category] = overall([row["status"] for row in result["rows"] if row["category"] == category])
                    result["overall"] = overall(result["categories"].values())
                    for category, category_status in result["categories"].items():
                        emit(f"FINAL CATEGORY {name}/{category}: {category_status}")
                    save_data(output, trajectory, result)
                    images = plot_results(output, trajectory, result, limits, policy)
                    metadata = (f"{description}\n\nPlanner: {args.planner}; initial q (rad): {trajectory['q'][0].tolist()}; "
                                f"duration: {trajectory['t'][-1]} s; samples: {len(trajectory['t'])}; requested dt: {args.dt} s.\n\n"
                                f"Input initial q (rad): {initial_q.tolist()}; assumed CLI source ({args.initial_description}). "
                                f"Phase initial provenance: {'calculated Pieper start, assumed reached' if name == 'cartesian' and args.start is not None else 'supplied assumed initial configuration'}. "
                                f"No positioning or measured confirmation occurs.\n\n"
                                f"Controller {version}, YAML {args.controller_config}; see ../source_snapshot.json for exact limits, arguments and hashes.\n\n"
                                f"{assumptions}\n\n{refinement}\n\n{model_note}\n\nJacobian normalization L={length} m.\n\n"
                                f"Policy: {policy}; missing required thresholds: {missing_thresholds}\n\nLimit sources: "
                                + "; ".join(sorted(set(source for key, low, high, source in limits))))
                    save_report(output, metadata, result, images)
                    statuses.append(result["overall"])
                    emit(f"{name}: OVERALL {result['overall']}; output={output}")
                except Exception as error:
                    phase_status = overall([result["overall"], "BLOCKED/UNVERIFIED"]) if result is not None else "BLOCKED/UNVERIFIED"
                    statuses.append(phase_status)
                    emit(f"{name}: {phase_status}: generation or dependent diagnostic failed: {error}")
                    emit(traceback.format_exc())
                    (output / "validation_report.md").write_text(f"# {phase_status}\n\n{description}\n\n{error}\n\nSee ../terminal.log and any available diagnostic CSVs. Known failures retain precedence over unavailable artifacts. Available original_arrays.npz is retained. No motion commanded.\n")
            status = overall(statuses)
            emit(f"RUN OVERALL {status}; output directory={directory}")
            (directory / "validation_report.md").write_text(
                f"# Standalone analysis: {status}\n\n" + "\n".join(f"- [{name} report]({name}/validation_report.md)" for name, generate, reference, description in jobs)
                + "\n\nThis standalone analysis does not prevent the existing execution command from running and does not certify physical safety.\n"
                + "\nAll results are calculated. Assumed initial state; no physical feedback. See terminal.log and source_snapshot.json.\n")
            return 1 if status == "FAIL" else (2 if status == "BLOCKED/UNVERIFIED" else 0)
        except Exception as error:
            emit(f"RUN BLOCKED/UNVERIFIED: {error}")
            emit(traceback.format_exc())
            (directory / "validation_report.md").write_text(f"# BLOCKED/UNVERIFIED\n\n{error}\n\nSee terminal.log. No motion commanded.\n")
            return 2


if __name__ == "__main__":
    raise SystemExit(main())
