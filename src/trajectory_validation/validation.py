import numpy as np
from numpy.polynomial import polynomial as poly

from trajectory_validation.polynomials import coefficients, derivative, extrema, serialized_times
from utils.config import CONFIG


REQUIRED = (
    "structure", "timestamps", "position", "velocity", "acceleration", "jerk",
    "jumps", "ik_branch", "continuity", "jerk_jumps", "endpoints",
    "cartesian", "singularity", "coverage", "controller",
)
KEYS = ("q", "qd", "qdd", "qddd")
UNITS = ("rad", "rad/s", "rad/s^2", "rad/s^3")


# express each joint spline span in the existing normalized polynomial format
def spline_segments(spline):
    from scipy.interpolate import PPoly

    powers = [PPoly.from_spline((spline.t, spline.c[:, joint], spline.k))
              for joint in range(6)]
    for index, (left, right) in enumerate(zip(powers[0].x[:-1], powers[0].x[1:])):
        if right <= left or left < 0.0 or right > 1.0:
            continue
        c = np.zeros((6, 6))
        for joint, power in enumerate(powers):
            values = power.c[::-1, index] * (right - left) ** np.arange(6)
            c[:, joint] = values
        yield left, right, c


# check geometric clearance adaptively without treating samples as a proof
def check_geometry(c, intended, metrics, kinematics, policy, max_width=0.125):
    cache = {}

    def evaluate(u):
        if u not in cache:
            q = poly.polyval(u, c)
            actual, target = metrics.pose(q), intended(u)
            sigma, condition = metrics(q)
            position = np.linalg.norm(actual[:3, 3] - target[:3, 3])
            orientation = kinematics.orientation_error(actual[:3, :3], target[:3, :3])
            values = np.array([position, orientation, sigma, condition])
            if not np.all(np.isfinite(values)):
                raise ValueError("nonfinite geometric clearance or jacobian metrics")
            if position > policy["position_error_m"] or orientation > policy["orientation_error_rad"]:
                raise ValueError(f"joint interpolation exceeds cartesian tolerances: {position:.6g} m, {orientation:.6g} rad")
            if sigma < policy["min_sigma"] or condition > policy["max_condition"]:
                raise ValueError(f"singularity clearance rejected: sigma={sigma:.6g}, condition={condition:.6g}")
            cache[u] = values
        return cache[u]

    def subdivide(left, right, depth):
        middle = (left + right) / 2.0
        first, mid, last = evaluate(left), evaluate(middle), evaluate(right)
        curvature = np.abs(mid - (first + last) / 2.0)
        span = max(max(v for _, v in extrema(c, 1.0, 0, j, left, right)) -
                   min(v for _, v in extrema(c, 1.0, 0, j, left, right)) for j in range(6))
        tolerances = np.array([
            min(1e-5, policy["position_error_m"] * 0.1),
            min(1e-4, policy["orientation_error_rad"] * 0.1),
            0.05 * max(1e-12, mid[2] - policy["min_sigma"]),
            0.05 * max(1e-12, policy["max_condition"] - mid[3]),
        ])
        if right - left <= max_width and span <= 0.02 and np.all(curvature <= tolerances):
            return
        if depth >= 14:
            raise ValueError("geometric refinement unresolved; trajectory rejected")
        subdivide(left, middle, depth + 1)
        subdivide(middle, right, depth + 1)

    subdivide(0.0, 1.0, 0)


# reject position violations and calculate a conservative duration scaling factor
def check_polynomial(c, duration, limits, policy, position_only=False):
    factor = 1.0
    for order, key in enumerate(KEYS):
        if position_only and order > 0:
            break
        bounds = [(lo, hi, source) for name, lo, hi, source in limits if name == key]
        if order == 3:
            bound = np.asarray(policy["jerk_limits_rad_s3"])
            bounds = [(-bound, bound, "sourced jerk policy")]
        for joint in range(6):
            values = [value for _, value in extrema(c, duration, order, joint)]
            if not np.all(np.isfinite(values)):
                raise ValueError("nonfinite polynomial extrema")
            for low, high, source in bounds:
                if order == 0 and (min(values) < low[joint] or max(values) > high[joint]):
                    raise ValueError(f"joint_{joint + 1} spline position violates {source}")
                if order > 0:
                    bound = min(-low[joint], high[joint])
                    if bound <= 0.0:
                        raise ValueError(f"nonpositive {key} limit from {source}")
                    factor = max(factor, (max(abs(v) for v in values) / bound) ** (1.0 / order))
    return factor


# validate the geometric path before duration changes can be considered
def check_joint_spline(spline, intended, metrics, kinematics, limits, policy):
    duration = 0.0
    velocity = np.min([hi for key, lo, hi, source in limits if key == "qd"], axis=0)
    acceleration = np.min([hi for key, lo, hi, source in limits if key == "qdd"], axis=0)
    jerk = np.asarray(policy["jerk_limits_rad_s3"])
    allowance = policy.get("joint_overshoot_rad", 0.0)
    for left, right, c in spline_segments(spline):
        width = right - left
        check_polynomial(c, width, limits, policy, position_only=True)
        peaks = np.zeros((3, 6))
        for joint in range(6):
            extrema_q = extrema(c, 1.0, 0, joint)
            values = np.array([value for _, value in extrema_q])
            ends = poly.polyval([0.0, 1.0], c[:, joint])
            excess = max(0.0, min(ends) - min(values), max(values) - max(ends))
            variation = np.sum(np.abs(np.diff(values)))
            if excess > allowance + 1e-10 or variation - abs(ends[1] - ends[0]) > 2.0 * allowance + 1e-10:
                raise ValueError(f"joint_{joint + 1} spline overshoot or reversal; increase --points or review the path")
            for order in range(1, 4):
                peaks[order - 1, joint] = max(abs(v) for _, v in extrema(c, width, order, joint))
        check_geometry(c, lambda u: intended(left + width * u), metrics, kinematics,
                       policy, min(0.125, 1.0 / (256.0 * width)))

        # bound products of path derivatives and quintic timing derivatives
        first, second, third = peaks
        duration = max(duration, float(np.max(first * 1.875 / velocity)),
                       float(np.sqrt(np.max((second * 1.875 ** 2 + first * 10.0 / np.sqrt(3.0)) / acceleration))),
                       float(np.cbrt(np.max((third * 1.875 ** 3 + 3.0 * second * 1.875 * 10.0 / np.sqrt(3.0)
                                           + first * 60.0) / jerk))))
    return duration


# reconstruct the actual serialized controller intervals and check their extrema
def check_controller_spline(trajectory, intended, metrics, kinematics, limits, policy):
    ns = serialized_times(trajectory["t"])
    if ns[0] != 0 or any(b <= a for a, b in zip(ns[:-1], ns[1:])):
        raise ValueError("controller timestamps must start at zero and strictly increase")
    q, qd, qdd = (trajectory[key] for key in ("q", "qd", "qdd"))
    if np.any(qd[[0, -1]] != 0.0) or np.any(qdd[[0, -1]] != 0.0):
        raise ValueError("spline trajectory requires rest positions at both boundaries")
    factor, previous_jerk = 1.0, np.zeros(6)
    waypoints = trajectory["joint_waypoints"]
    indices = trajectory["waypoint_indices"]
    variation = np.zeros((len(waypoints) - 1, 6))
    allowance = policy.get("joint_overshoot_rad", 0.0)
    jump_limits = policy.get("jerk_jump_limits_rad_s3")
    if jump_limits is not None and np.any(np.asarray(jump_limits) <= 0.0):
        raise ValueError("controller jerk jump bounds must be positive; exact jerk continuity is unsupported")
    for index, (start, end) in enumerate(zip(ns[:-1], ns[1:])):
        h = (end - start) * 1e-9
        c = coefficients(q[index], qd[index], qdd[index], q[index + 1], qd[index + 1], qdd[index + 1], h)
        factor = max(factor, check_polynomial(c, h, limits, policy))
        span = int(np.searchsorted(indices, index, side="right") - 1)
        for joint in range(6):
            values = np.array([v for _, v in extrema(c, h, 0, joint)])
            low, high = sorted(waypoints[span:span + 2, joint])
            if min(values) < low - allowance - 1e-10 or max(values) > high + allowance + 1e-10:
                raise ValueError(f"joint_{joint + 1} controller overshoot exceeds the compulsory envelope")
            variation[span, joint] += np.sum(np.abs(np.diff(values)))
        check_geometry(c, lambda u: intended((start + (end - start) * u) * 1e-9),
                       metrics, kinematics, policy)
        left, right = (poly.polyval(u, derivative(c, h, 3)) for u in (0.0, 1.0))
        if jump_limits is not None:
            factor = max(factor, float(np.cbrt(np.max(np.abs(left - previous_jerk) /
                                                     np.asarray(jump_limits)))))
        previous_jerk = right
    if jump_limits is not None:
        factor = max(factor, float(np.cbrt(np.max(np.abs(previous_jerk) / np.asarray(jump_limits)))))
    if np.any(variation - np.abs(np.diff(waypoints, axis=0)) > 2.0 * allowance + 1e-10):
        raise ValueError("controller interpolation introduces excessive joint reversals")
    return factor


# preserve every diagnostic and aggregate failure before missing evidence
def overall(statuses):
    statuses = list(statuses)
    if "FAIL" in statuses:
        return "FAIL"
    if "BLOCKED/UNVERIFIED" in statuses:
        return "BLOCKED/UNVERIFIED"
    return "PASS"


# use the same numerical continuity and optional jerk policy at every join
def boundary_check(order, joint, left, right, tolerance, policy):
    jump = float(right - left)
    if not np.isfinite(jump):
        return jump, "finite jump", "", "FAIL"
    if order == 3:
        configured = policy.get("jerk_jump_limits_rad_s3")
        if configured is None:
            return jump, "informational; no rejection policy", "", "PASS"
        threshold = configured[joint]
    else:
        threshold = tolerance
    margin = float(threshold - abs(jump))
    return jump, threshold, margin, "PASS" if np.isfinite(jump) and margin >= 0 else "FAIL"


# inspect unchanged waypoint arrays and nominal serialized-time splines
def analyze(trajectory, intended, metrics, limits, policy, args, emit):
    rows, peaks, boundaries, configurations, coverage, curves = [], [], [], [], [], []
    result = dict(rows=rows, extrema=peaks, boundaries=boundaries,
                  configurations=configurations, coverage=coverage, curves=curves,
                  categories={}, segments=[], original_jerk=None)

    def add(category, check, location, joint, time, value, threshold, margin,
            status, units="", source=""):
        row = dict(category=category, check=check, location=location, joint=joint,
                   time_s=time, value=value, threshold=threshold, margin=margin,
                   status=status, units=units, source=source)
        rows.append(row)
        emit(" | ".join(f"{key}={value}" for key, value in row.items()))
        return status

    def upper(category, check, location, joint, time, value, threshold, units="", source=""):
        if threshold is None:
            return add(category, check, location, joint, time, value, "missing", "",
                       "BLOCKED/UNVERIFIED", units, source)
        margin = float(threshold - value)
        status = "PASS" if np.isfinite(value) and margin >= 0 else "FAIL"
        return add(category, check, location, joint, time, value, threshold, margin, status, units, source)

    def finish():
        for category in REQUIRED:
            found = [row["status"] for row in rows if row["category"] == category]
            if not found:
                add(category, "dependent check unavailable", "run", "all", "", "", "", "",
                    "BLOCKED/UNVERIFIED")
                found = ["BLOCKED/UNVERIFIED"]
            result["categories"][category] = overall(found)
        result["overall"] = overall(result["categories"].values())
        for category, status in result["categories"].items():
            emit(f"CATEGORY {category}: {status}")
        emit(f"OVERALL: {result['overall']}")
        return result

    def bounded(key, values, location, time):
        category = dict(q="position", qd="velocity", qdd="acceleration", qddd="jerk")[key]
        sources = [(lo, hi, source) for name, lo, hi, source in limits if name == key]
        if key == "qddd":
            bound = policy.get("jerk_limits_rad_s3")
            sources = [(None if bound is None else -np.array(bound), bound, "explicit policy")]
        for lo, hi, source in sources:
            for joint, value in enumerate(values):
                if hi is None:
                    upper(category, key, location, joint + 1, time, abs(value), None, UNITS[KEYS.index(key)], source)
                else:
                    margin = float(min(value - lo[joint], hi[joint] - value))
                    add(category, key, location, joint + 1, time, float(value),
                        f"[{lo[joint]}, {hi[joint]}]", margin,
                        "PASS" if np.isfinite(value) and margin >= 0 else "FAIL",
                        UNITS[KEYS.index(key)], source)

    valid = True
    arrays = {}
    for key in ("t", "q", "qd", "qdd"):
        try:
            arrays[key] = np.asarray(trajectory[key], dtype=float)
            good = np.all(np.isfinite(arrays[key]))
        except (KeyError, ValueError, TypeError):
            good = False
        valid = valid and good
        add("structure", f"finite {key}", "all waypoints", "all", "", bool(good), True, "",
            "PASS" if good else "FAIL")
        if key in arrays and not good:
            for index in np.argwhere(~np.isfinite(arrays[key])):
                location = tuple(int(item) for item in index)
                sample_time = ""
                if location and "t" in arrays and arrays["t"].ndim == 1 and location[0] < len(arrays["t"]):
                    sample_time = arrays["t"][location[0]]
                add("structure", f"nonfinite {key}", f"array index {location}",
                    location[1] + 1 if len(location) == 2 else "all", sample_time,
                    arrays[key][location], "finite", "", "FAIL")
    if not valid:
        return finish()
    t, q, qd, qdd = (arrays[key] for key in ("t", "q", "qd", "qdd"))
    shapes = t.ndim == 1 and len(t) >= 3 and all(a.shape == (len(t), 6) for a in (q, qd, qdd))
    add("structure", "six joints and at least three samples", "all waypoints", "all", "",
        str({key: value.shape for key, value in arrays.items()}), "t=(n,), q/qd/qdd=(n,6)", "",
        "PASS" if shapes else "FAIL")
    joint_names = getattr(args, "joint_names", CONFIG["joint_names"])
    units = getattr(args, "units", ("s", "rad", "rad/s", "rad/s^2"))
    contract_ok = list(joint_names) == CONFIG["joint_names"] and tuple(units) == ("s", "rad", "rad/s", "rad/s^2")
    add("structure", "joint order and units", "generation contract", "1..6", "",
        str((joint_names, units)), "joint_1..joint_6; seconds, rad, rad/s, rad/s^2", "",
        "PASS" if contract_ok else "FAIL", source="state interface and shared planner/Pieper contract")
    if not shapes:
        return finish()
    reference_q = getattr(args, "reference_q", None)
    if reference_q is not None:
        for joint in range(6):
            upper("ik_branch", "initial joint reference residual", "waypoint 0", joint + 1, t[0],
                  abs(q[0, joint] - reference_q[joint]), 1e-3, "rad",
                  "m1013_cartesian_line.validate_motion initial branch tolerance")
    cartesian = getattr(args, "cartesian_waypoints", None)
    cartesian_shape = False
    if cartesian is not None:
        same_times = np.array_equal(t, cartesian["t"])
        add("timestamps", "intended Cartesian and joint timestamps", "all waypoints", "all", "",
            same_times, True, "", "PASS" if same_times else "FAIL")
        cartesian_shape = np.shape(cartesian["q"]) == (len(t), 3) and np.all(np.isfinite(cartesian["q"]))
        add("structure", "intended Cartesian waypoints", "all waypoints", "all", "",
            str(np.shape(cartesian["q"])), "finite (n,3) metres", "", "PASS" if cartesian_shape else "FAIL")
    time_ok = np.all(t >= 0) and np.all(np.diff(t) > 0) and t[0] == 0.0
    add("timestamps", "original ordering and zero start", "all waypoints", "all", "",
        t.tolist(), "nonnegative, strictly increasing, first=0", "", "PASS" if time_ok else "FAIL")
    ns, serial_ok = [], True
    for index, time in enumerate(t):
        delta = time if index == 0 else time - t[index - 1]
        good = time == 0.0 if index == 0 else delta > 0 and time >= 0
        add("timestamps", "original interval", f"waypoint {index}", "all", time, delta,
            "first=0; subsequent interval>0", delta, "PASS" if good else "FAIL", "s")
        try:
            nanoseconds = serialized_times([time])[0]
            previous = ns[-1] if index > 0 else -1
            increasing = previous is not None and nanoseconds > previous
            add("timestamps", "serialized interval", f"waypoint {index}", "all", time,
                nanoseconds, ">previous serialized timestamp", "" if previous is None else nanoseconds - previous,
                "PASS" if increasing else "FAIL", "ns")
            serial_ok = serial_ok and increasing
            ns.append(nanoseconds)
        except ValueError as error:
            serial_ok = False
            ns.append(None)
            add("timestamps", "serialized ROS range", f"waypoint {index}", "all", time,
                str(error), "nonnegative int32 sec + uint32 nanosec", "", "FAIL")
    for index in range(len(t)):
        for key, values in (("q", q), ("qd", qd), ("qdd", qdd)):
            bounded(key, values[index], f"waypoint {index}", t[index])
    if not time_ok:
        return finish()
    # retain analytical jerk supplied by the planner for the new joint spline
    jerk = np.asarray(trajectory["qddd"], dtype=float) if "qddd" in trajectory else np.gradient(qdd, t, axis=0, edge_order=2)
    if jerk.shape != q.shape:
        add("structure", "jerk shape", "all samples", "all", "", jerk.shape, q.shape, "", "FAIL")
        return finish()
    jerk_label = "analytical jerk" if "qddd" in trajectory else "estimated jerk"
    result["original_jerk"] = jerk
    for index in range(len(t)):
        for joint in np.flatnonzero(~np.isfinite(jerk[index])):
            add("structure", f"finite {jerk_label}", f"waypoint {index}", int(joint) + 1,
                t[index], jerk[index, joint], "finite", "", "FAIL", "rad/s^3")
        bounded("qddd", jerk[index], f"waypoint {jerk_label} {index}", t[index])
    velocity_limits = np.min(np.array([hi for key, lo, hi, source in limits if key == "qd"]), axis=0)
    acceleration_limits = np.min(np.array([hi for key, lo, hi, source in limits if key == "qdd"]), axis=0)
    for index, h in enumerate(np.diff(t)):
        for joint in range(6):
            delta = q[index + 1, joint] - q[index, joint]
            upper("jumps", "absolute joint step", f"segment {index}", joint + 1, t[index + 1],
                  abs(delta), min(velocity_limits[joint] * h, np.pi / 2), "rad",
                  "existing validate_trajectory step policy and independent velocity bounds")
            wrapped = np.arctan2(np.sin(delta), np.cos(delta))
            turns = int(round((delta - wrapped) / (2 * np.pi)))
            upper("jumps", "extra full turns in step", f"segment {index}", joint + 1,
                  t[index + 1], abs(turns), 0, "turns")
            upper("acceleration", "waypoint velocity secant", f"segment {index}", joint + 1,
                  t[index + 1], abs((qd[index + 1, joint] - qd[index, joint]) / h),
                  acceleration_limits[joint], "rad/s^2", "existing derivative-step policy")
    identifiers = trajectory.get("branch_ids")
    if identifiers is None and trajectory.get("ik_branch_locked"):
        add("ik_branch", "compulsory shoulder, elbow, wrist branch lock", "ik waypoints", "all", "",
            True, True, "", "PASS", source="pieper_ik.solve(lock_branch=True); interpolated clearance checked separately")
    elif identifiers is None:
        add("ik_branch", "branch identifiers", "all waypoints", "all", "",
            "Pieper returns solution, iterations, converged; no branch IDs", "unavailable", "",
            "BLOCKED/UNVERIFIED", source="pieper_ik.solve:119-139; distance continuity checked separately")
    elif np.shape(identifiers) != (len(t),):
        add("ik_branch", "branch identifier shape", "all waypoints", "all", "", np.shape(identifiers),
            (len(t),), "", "FAIL")
    else:
        for index in range(1, len(t)):
            same = identifiers[index] == identifiers[index - 1]
            add("ik_branch", "branch identity", f"segment {index - 1}", "all", t[index],
                str((identifiers[index - 1], identifiers[index])), "unchanged branch", "",
                "PASS" if same else "BLOCKED/UNVERIFIED", source="changed branch requires an explicit transition policy")
    for index in (0, len(t) - 1):
        for key, values in (("qd", qd), ("qdd", qdd)):
            for joint in range(6):
                upper("endpoints", f"original rest {key}", f"waypoint {index}", joint + 1,
                      t[index], abs(values[index, joint]), 0.0, UNITS[KEYS.index(key)],
                      "selected planners have rest endpoints; exact generated values")

    def configuration(values, time, location, segment="", u="", waypoint_index=None):
        status = []
        try:
            orientation = getattr(args, "waypoint_orientation", None)
            if waypoint_index is not None and cartesian_shape and orientation is not None:
                expected = np.eye(4)
                expected[:3, 3] = cartesian["q"][waypoint_index]
                expected[:3, :3] = orientation
            else:
                expected = np.array(intended(time), dtype=float, copy=True)
            actual = args.kinematics.forward_kinematics(values)
            position_error = float(np.linalg.norm(actual[:3, 3] - expected[:3, 3]))
            orientation_error = args.kinematics.orientation_error(expected[:3, :3], actual[:3, :3])
            waypoint = location.startswith("original waypoint")
            tolerances = getattr(args, "waypoint_tolerances", (None, None)) if waypoint else (None, None)
            position_limit = tolerances[0] if tolerances[0] is not None else policy.get("position_error_m")
            orientation_limit = tolerances[1] if tolerances[1] is not None else policy.get("orientation_error_rad")
            status.extend([
                upper("cartesian", "FK position error", location, "all", time, position_error,
                      position_limit, "m", "check_pose tolerance at waypoints; explicit policy between waypoints"),
                upper("cartesian", "FK orientation error", location, "all", time, orientation_error,
                      orientation_limit, "rad"),
            ])
        except (ValueError, FloatingPointError, np.linalg.LinAlgError) as error:
            position_error, orientation_error = float("nan"), float("nan")
            status.append(add("cartesian", "reference/FK evaluation", location, "all", time, str(error),
                              "required", "", "BLOCKED/UNVERIFIED"))
        try:
            sigma, condition = metrics(values)
        except (ValueError, FloatingPointError, np.linalg.LinAlgError) as error:
            sigma, condition = float("nan"), float("nan")
            status.append(add("singularity", "Jacobian evaluation", location, "all", time, str(error),
                              "required", "", "BLOCKED/UNVERIFIED"))
        status.append(upper("singularity", "condition number", location, "all", time, condition,
                            policy.get("max_condition"), "dimensionless"))
        threshold = policy.get("min_sigma")
        margin = "" if threshold is None else sigma - threshold
        state = "BLOCKED/UNVERIFIED" if threshold is None else (
            "PASS" if np.isfinite(sigma) and margin >= 0 else "FAIL")
        status.append(add("singularity", "minimum singular value", location, "all", time,
                          sigma, "missing" if threshold is None else threshold, margin, state,
                          "dimensionless", "J_normalized=[Jv/L; Jw]"))
        row = dict(location=location, segment=segment, u=u, time_s=time,
                   position_error_m=position_error, orientation_error_rad=orientation_error,
                   min_sigma=sigma, condition=condition, status=overall(status))
        row.update({f"q{joint + 1}_rad": float(value) for joint, value in enumerate(values)})
        configurations.append(row)
        return np.array([position_error, orientation_error, sigma, condition])

    for index in range(len(t)):
        configuration(q[index], t[index], f"original waypoint {index}", waypoint_index=index)
    if not serial_ok:
        return finish()
    controller_t = np.array(ns, dtype=float) * 1e-9
    if np.any(np.diff(controller_t) <= 0):
        add("timestamps", "floating reconstruction resolution", "all segments", "all", "",
            "serialized times collapse in float64 seconds", "positive intervals", "", "FAIL")
        return finish()
    result["controller_t"] = controller_t
    durations = np.array([(b - a) * 1e-9 for a, b in zip(ns[:-1], ns[1:])])
    result["durations"] = durations
    for index, h in enumerate(durations):
        c = coefficients(q[index], qd[index], qdd[index], q[index + 1], qd[index + 1], qdd[index + 1], h)
        if not np.all(np.isfinite(c)):
            add("continuity", "finite interpolation coefficients", f"segment {index}", "all", controller_t[index],
                "nonfinite", "finite", "", "FAIL")
            return finish()
        result["segments"].append(c)
        if not all(np.all(np.isfinite(derivative(c, h, order))) for order in range(4)):
            add("structure", "finite reconstructed derivatives", f"segment {index}", "all", controller_t[index],
                "nonfinite analytic derivative", "finite", "", "FAIL")
            return finish()
        # report every candidate as well as its signed margin to every source
        for order, key in enumerate(KEYS):
            for joint in range(6):
                candidates = extrema(c, h, order, joint)
                minimum = min(value for u, value in candidates)
                maximum = max(value for u, value in candidates)
                emit(f"EXTREMA segment={index}; joint={joint + 1}; derivative={key}; min={minimum}; max={maximum}; units={UNITS[order]}")
                for u, value in candidates:
                    time = controller_t[index] + h * u
                    sources = [(lo[joint], hi[joint], source) for name, lo, hi, source in limits if name == key]
                    if order == 3:
                        bound = policy.get("jerk_limits_rad_s3")
                        sources = [(None, None, "missing jerk limit")] if bound is None else [(-bound[joint], bound[joint], "explicit policy")]
                    for low, high, source in sources:
                        margin = "" if high is None else min(value - low, high - value)
                        state = "BLOCKED/UNVERIFIED" if high is None else ("PASS" if np.isfinite(value) and margin >= 0 else "FAIL")
                        row = dict(segment=index, joint=joint + 1, derivative=key, u=u, time_s=time,
                                   value=value, segment_min=minimum, segment_max=maximum,
                                   is_min=value == minimum, is_max=value == maximum,
                                   lower=low, upper=high, margin=margin, status=state, source=source)
                        peaks.append(row)
                        add(("position", "velocity", "acceleration", "jerk")[order],
                            "nominal interpolation extrema", f"segment {index}; u={u}", joint + 1,
                            time, value, f"[{low}, {high}]", margin, state, UNITS[order], source)
                if order < 3:
                    supplied = (q, qd, qdd)[order]
                    low, high = sorted([supplied[index, joint], supplied[index + 1, joint]])
                    overshoot = max(0.0, low - min(value for u, value in candidates),
                                    max(value for u, value in candidates) - high)
                    add(("position", "velocity", "acceleration")[order], f"{key} beyond segment endpoint envelope", f"segment {index}",
                        joint + 1, "", overshoot, "informational; limits checked at extrema", "", "PASS", UNITS[order])
        # plot sampling has no role in analytic peak detection
        plot_u = np.linspace(0, 1, max(3, int(np.ceil(h / args.plot_dt)) + 1))
        states = [poly.polyval(plot_u, derivative(c, h, order)).T for order in range(4)]
        curves.append(dict(segment=index, t=controller_t[index] + h * plot_u, states=states))
        cache = {}

        def evaluate(u):
            if u not in cache:
                values = poly.polyval(u, c)
                cache[u] = configuration(values, controller_t[index] + h * u,
                                         f"interpolated segment {index}; u={u}", index, u)
            return cache[u]

        def subdivide(left, right, depth):
            middle = (left + right) / 2
            first, mid, last = evaluate(left), evaluate(middle), evaluate(right)
            span = max(max(value for u, value in extrema(c, h, 0, joint, left, right)) -
                       min(value for u, value in extrema(c, h, 0, joint, left, right)) for joint in range(6))
            curvature = np.abs(mid - (first + last) / 2)
            near_boundary = False
            for component, threshold in ((0, policy.get("position_error_m")),
                                         (1, policy.get("orientation_error_rad")),
                                         (2, policy.get("min_sigma")),
                                         (3, policy.get("max_condition"))):
                if threshold is not None:
                    values = np.array([first[component], mid[component], last[component]])
                    near_boundary |= bool(np.min(values) < threshold < np.max(values))
            resolved = (np.all(np.isfinite([first, mid, last])) and h * (right - left) <= args.max_interval
                        and span <= args.joint_resolution and curvature[0] <= args.position_refinement
                        and curvature[1] <= args.orientation_refinement
                        and curvature[2] <= args.sigma_refinement * max(1e-12, abs(mid[2]))
                        and curvature[3] <= args.sigma_refinement * max(1.0, abs(mid[3]))
                        and not near_boundary)
            unavailable = not np.all(np.isfinite([first, mid, last]))
            if resolved or depth >= args.max_depth or unavailable:
                state = "PASS" if resolved else "BLOCKED/UNVERIFIED"
                row = dict(segment=index, start_s=controller_t[index] + h * left,
                           end_s=controller_t[index] + h * right, depth=depth,
                           joint_span_rad=span, position_curvature_m=curvature[0],
                           orientation_curvature_rad=curvature[1], sigma_curvature=curvature[2],
                           condition_curvature=curvature[3],
                           threshold_crossing=near_boundary, unavailable_evaluation=unavailable, status=state)
                coverage.append(row)
                add("coverage", "adaptive leaf", f"segment {index}; [{left}, {right}]", "all",
                    row["start_s"], str(row), "documented subdivision policy", "", state)
            else:
                subdivide(left, middle, depth + 1)
                subdivide(middle, right, depth + 1)

        subdivide(0.0, 1.0, 0)
    # check left and right derivatives at every join and at the assumed rest boundaries
    for boundary in range(len(controller_t)):
        for order, key in enumerate(KEYS):
            if boundary == 0:
                left = q[0] if order == 0 else np.zeros(6)
            else:
                left = poly.polyval(1.0, derivative(result["segments"][boundary - 1],
                                                  durations[boundary - 1], order))
            if boundary == len(controller_t) - 1:
                right = q[-1] if order == 0 else np.zeros(6)
            else:
                right = poly.polyval(0.0, derivative(result["segments"][boundary],
                                                   durations[boundary], order))
            for joint in range(6):
                # scale roundoff tolerance by the evaluated polynomial coefficients
                scale = max(1.0, abs(left[joint]), abs(right[joint]))
                for segment in (boundary - 1, boundary):
                    if 0 <= segment < len(result["segments"]):
                        d = derivative(result["segments"][segment], durations[segment], order)
                        scale = max(scale, float(np.sum(np.abs(d[:, joint]))))
                tolerance = 256 * np.finfo(float).eps * scale
                jump, threshold, margin, state = boundary_check(order, joint, left[joint], right[joint], tolerance, policy)
                add("jerk_jumps" if order == 3 else "continuity", f"{key} right minus left",
                    f"boundary {boundary}", joint + 1, controller_t[boundary], jump, threshold, margin,
                    state, UNITS[order], "optional jerk policy; otherwise numerical continuity only")
                boundaries.append(dict(boundary=boundary, joint=joint + 1, derivative=key,
                                       time_s=controller_t[boundary], left=float(left[joint]), right=float(right[joint]),
                                       jump=jump, numerical_tolerance=tolerance, status=state))
                if boundary in (0, len(controller_t) - 1):
                    inside = right[joint] if boundary == 0 else left[joint]
                    if order in (1, 2):
                        upper("endpoints", f"reconstructed rest {key}", f"boundary {boundary}", joint + 1,
                              controller_t[boundary], abs(inside), tolerance, UNITS[order], "numerical residual only")
                    if order == 3:
                        bound = policy.get("jerk_limits_rad_s3")
                        upper("endpoints", "endpoint jerk magnitude", f"boundary {boundary}", joint + 1,
                              controller_t[boundary], abs(inside), None if bound is None else bound[joint], UNITS[order])
    add("controller", "startup and hold assumptions", "run", "all", "",
        "pre-start rest assumed; first point t=0; post-end rest extension shown for diagnostics",
        "actual prior state and live controller parameters unavailable", "", "BLOCKED/UNVERIFIED")
    return finish()
