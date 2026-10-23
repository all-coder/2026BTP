import csv
from pathlib import Path

import numpy as np

from trajectory_planning.polynomials import serialized_times
from trajectory_planning.validation import KEYS, UNITS


# write every row without a display or row-count cutoff
def write_csv(path, rows, fields=None):
    if fields is None:
        fields = list(rows[0]) if rows else ["status"]
    with Path(path).open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


# save original arrays separately from all reconstructed and estimated values
def save_data(directory, trajectory, result):
    np.savez(directory / "original_arrays.npz", **trajectory)
    rows = []
    if all(key in trajectory for key in ("t", "q", "qd", "qdd")):
        t = np.asarray(trajectory["t"])
        if t.ndim == 1 and all(np.shape(trajectory[key]) == (len(t), 6) for key in KEYS[:3]):
            try:
                ns = serialized_times(t) if np.all(np.isfinite(t)) else [""] * len(t)
            except (ValueError, TypeError):
                ns = [""] * len(t)
            for index, time in enumerate(t):
                row = dict(sample=index, original_time_s=float(time), serialized_time_ns=ns[index])
                for key in KEYS[:3]:
                    unit = ("rad", "rad_s", "rad_s2")[KEYS.index(key)]
                    row.update({f"{key}{joint + 1}_{unit}": value for joint, value in enumerate(trajectory[key][index])})
                estimate = result["original_jerk"]
                if estimate is not None:
                    row.update({f"estimated_jerk{joint + 1}_rad_s3": value for joint, value in enumerate(estimate[index])})
                rows.append(row)
    write_csv(directory / "original_waypoints.csv", rows)
    rows = []
    for curve in result["curves"]:
        for index, time in enumerate(curve["t"]):
            side = "right" if index == 0 else ("left" if index == len(curve["t"]) - 1 else "interior")
            row = dict(segment=curve["segment"], time_s=time, boundary_side=side)
            for order, key in enumerate(KEYS):
                unit = ("rad", "rad_s", "rad_s2", "rad_s3")[order]
                row.update({f"{key}{joint + 1}_{unit}": value for joint, value in enumerate(curve["states"][order][index])})
            rows.append(row)
    write_csv(directory / "reconstructed_trajectory.csv", rows)
    for filename, key in (("extrema.csv", "extrema"), ("boundary_jumps.csv", "boundaries"),
                          ("singularity_cartesian_errors.csv", "configurations"),
                          ("coverage.csv", "coverage"), ("checks.csv", "rows")):
        write_csv(directory / filename, result[key])
    write_csv(directory / "violations_and_unverified.csv", [row for row in result["rows"] if row["status"] != "PASS"])


# draw each segment independently so derivative jumps remain visible
def plot_results(directory, trajectory, result, limits, policy):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    if not result["curves"]:
        return []
    files = []
    t = trajectory["t"]
    waypoint_values = [trajectory[key] for key in KEYS[:3]] + [result["original_jerk"]]

    def decorate(axes):
        for order, ax in enumerate(axes.flat):
            ax.set_ylabel(f"{('position', 'velocity', 'acceleration', 'jerk')[order]} ({UNITS[order]})")
            ax.set_xlabel("nominal trajectory time (s)")
            ax.grid(alpha=0.25)

    for joint in range(6):
        fig, axes = plt.subplots(2, 2, figsize=(14, 9), sharex=True)
        for order, ax in enumerate(axes.flat):
            for index, curve in enumerate(result["curves"]):
                ax.plot(curve["t"], curve["states"][order][:, joint], color="C0",
                        label=("nominal controller spline" if order == 0 else "analytic nominal spline derivative") if index == 0 else None)
            label = "original q" if order == 0 else (result.get("derivative_label", "original planner qd/qdd") if order < 3 else "gradient of original qdd (estimate)")
            ax.plot(t, waypoint_values[order][:, joint], "x", color="C1", label=label)
            sources = [(lo[joint], hi[joint], Path(source).name) for key, lo, hi, source in limits if key == KEYS[order]]
            if order == 3 and policy.get("jerk_limits_rad_s3") is not None:
                bound = policy["jerk_limits_rad_s3"][joint]
                sources.append((-bound, bound, "explicit jerk policy"))
            elif order == 3:
                ax.text(0.02, 0.95, "jerk limit missing: BLOCKED/UNVERIFIED", transform=ax.transAxes, va="top")
            for index, (lo, hi, source) in enumerate(sources):
                color = f"C{2 + index % 7}"
                ax.axhline(lo, color=color, linestyle=":", label=f"limit: {source}")
                ax.axhline(hi, color=color, linestyle=":")
            # aggregate duplicate source checks at the same candidate
            candidates = {}
            for row in result["extrema"]:
                if row["joint"] == joint + 1 and row["derivative"] == KEYS[order]:
                    key = (row["segment"], row["u"])
                    if key not in candidates or row["status"] == "FAIL":
                        candidates[key] = row
            for index, row in enumerate(candidates.values()):
                ax.plot(row["time_s"], row["value"], ".", color="red" if row["status"] == "FAIL" else "black",
                        label="analytic candidates (red = violation)" if index == 0 else None)
            violations = [row for row in result["rows"] if row["joint"] == joint + 1
                          and row["check"] == KEYS[order] and row["status"] == "FAIL"]
            for index, row in enumerate(violations):
                ax.plot(row["time_s"], row["value"], "ro", fillstyle="none",
                        label="waypoint violation" if index == 0 else None)
            if order == 3:
                jumps = [row for row in result["boundaries"] if row["joint"] == joint + 1 and row["derivative"] == "qddd"]
                for index, row in enumerate(jumps):
                    ax.plot([row["time_s"]] * 2, [row["left"], row["right"]], "r--",
                            label="jerk jump (exterior rest assumed)" if index == 0 else None)
                    ax.plot([row["time_s"]] * 2, [row["left"], row["right"]], "ro", markersize=3)
            ax.legend(fontsize=6)
            ax.set_xlim(t[0], result["controller_t"][-1])
        decorate(axes)
        fig.suptitle(f"joint_{joint + 1}: calculated nominal curves; no physical feedback")
        fig.tight_layout()
        filename = f"joint_{joint + 1}.png"
        fig.savefig(directory / filename, dpi=160)
        plt.close(fig)
        files.append(filename)
    fig, axes = plt.subplots(2, 2, figsize=(14, 9), sharex=True)
    names = ("min_sigma", "condition", "position_error_m", "orientation_error_rad")
    labels = ("minimum singular value (normalized)", "condition number (normalized)", "FK position error (m)", "FK orientation error (rad)")
    thresholds = (policy.get("min_sigma"), policy.get("max_condition"), policy.get("position_error_m"), policy.get("orientation_error_rad"))
    for ax, name, label, bound in zip(axes.flat, names, labels, thresholds):
        for original, marker, legend in ((False, ".", "additional nominal configurations"), (True, "x", "original waypoints")):
            rows = sorted([row for row in result["configurations"] if row["location"].startswith("original") == original], key=lambda row: row["time_s"])
            ax.plot([row["time_s"] for row in rows], [row[name] for row in rows], marker, label=legend)
            if any(not np.isfinite(row[name]) for row in rows):
                ax.text(0.02, 0.95, "nonfinite values recorded in CSV", transform=ax.transAxes, va="top")
        if bound is not None:
            ax.axhline(bound, color="red", linestyle=":", label="explicit threshold")
        ax.set_ylabel(label)
        ax.set_xlabel("nominal trajectory time (s)")
        ax.grid(alpha=0.25)
        ax.legend(fontsize=7)
    fig.suptitle("sampled FK and singularity diagnostics; finite coverage is not a continuous proof")
    fig.tight_layout()
    fig.savefig(directory / "singularity.png", dpi=160)
    plt.close(fig)
    files.append("singularity.png")
    if not result["boundaries"]:
        return files
    for side in ("start", "end"):
        fig, axes = plt.subplots(2, 2, figsize=(14, 9), sharex=True)
        duration = result["controller_t"][-1]
        window = min(duration, max(duration * 0.05, 2 * (t[1] - t[0])))
        left, right = (0, window) if side == "start" else (duration - window, duration)
        for order, ax in enumerate(axes.flat):
            for joint in range(6):
                color = f"C{joint}"
                for index, curve in enumerate(result["curves"]):
                    ax.plot(curve["t"], curve["states"][order][:, joint], color=color,
                            label=f"joint_{joint + 1} nominal" if index == 0 else None)
                ax.plot(t, waypoint_values[order][:, joint], "x", color=color, markersize=3)
                boundary = 0 if side == "start" else len(t) - 1
                row = next(row for row in result["boundaries"] if row["boundary"] == boundary
                           and row["joint"] == joint + 1 and row["derivative"] == KEYS[order])
                time = row["time_s"]
                ax.plot([time, time], [row["left"], row["right"]], "--", color=color)
                rest = row["left"] if side == "start" else row["right"]
                exterior = (time - window * 0.1, time) if side == "start" else (time, time + window * 0.1)
                ax.plot(exterior, [rest, rest], ":", color=color)
            ax.set_xlim(left - (window * 0.1 if side == "start" else 0), right + (window * 0.1 if side == "end" else 0))
            ax.legend(fontsize=6)
        decorate(axes)
        fig.suptitle(f"{side} detail: x = original values; dotted exterior = assumed rest; no feedback")
        fig.tight_layout()
        filename = f"endpoint_{side}.png"
        fig.savefig(directory / filename, dpi=160)
        plt.close(fig)
        files.append(filename)
    return files


# keep the report concise while linking the complete diagnostic tables
def save_report(directory, metadata, result, images):
    violations = [row for row in result["rows"] if row["status"] == "FAIL"]
    missing = [row for row in result["rows"] if row["status"] == "BLOCKED/UNVERIFIED"]
    lines = [f"# Trajectory analysis: {result['overall']}", "", metadata, "",
             "Analysis is informational: it does not gate or change normal execution and does not certify physical safety.",
             "Trajectory and kinematic results are calculated references, not physical measurements. See initial-state provenance above.", "",
             *[f"- {key}: {value}" for key, value in result["categories"].items()], "",
             f"Recorded failures: {len(violations)}; unverified checks: {len(missing)}.",
             f"FK/singularity evaluations: {len(result['configurations'])}; adaptive leaves: {len(result['coverage'])}; "
             f"unresolved leaves: {sum(row['status'] != 'PASS' for row in result['coverage'])}.",
             "Finite adaptive sampling does not prove continuous singularity avoidance or continuous Cartesian accuracy.",
             "All limits and signed margins are in checks.csv and extrema.csv; every failure and unavailable threshold is in violations_and_unverified.csv and ../terminal.log.",
             "Original qd/qdd retain the existing analytical or finite-difference provenance. Original jerk is an additional gradient estimate. Reconstructed qd/qdd/jerk are analytic spline derivatives.",
             "Matching supplied q/qd/qdd at waypoints is an interpolation constraint, not independent verification of the trajectory or physical tracking.",
             "Boundary q/qd/qdd residual tolerances are numerical roundoff criteria, not physical tracking tolerances. Exterior rest values are assumptions.",
             "Jerk magnitude and jerk jumps are separate: jumps are informational unless an explicit jump policy was supplied.",
             "Actual controller startup state, live parameters, hardware scheduling, vendor filtering, tracking, collision, torque, payload and safety functions are unverified.",
             "Images: " + (", ".join(images) if images else "unavailable because reconstruction was blocked"), ""]
    worst = {}
    findings = {}
    for row in result["rows"]:
        if row["status"] != "PASS":
            key = (row["status"], row["category"], row["check"])
            findings[key] = findings.get(key, 0) + 1
        margin = row["margin"]
        if isinstance(margin, (int, float, np.number)) and not np.isnan(margin):
            key = (row["category"], row["check"], row["units"])
            if key not in worst or margin < worst[key]["margin"]:
                worst[key] = row
    lines.extend(["## Findings", "", *[f"- {state}: {category}, {check}: {count} records."
                                         for (state, category, check), count in findings.items()], "",
                  "## Lowest signed margins by check", "",
                  "| Category/check | Location/joint | Time (s) | Value | Threshold | Margin | Units |",
                  "| --- | --- | --- | --- | --- | --- | --- |"])
    for row in worst.values():
        lines.append(f"| {row['category']}/{row['check']} | {row['location']}/joint {row['joint']} | "
                     f"{row['time_s']} | {row['value']} | {row['threshold']} | {row['margin']} | {row['units']} |")
    lines.append("")
    (directory / "validation_report.md").write_text("\n".join(lines))
