import hashlib
import importlib
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import sympy as sp
import yaml


ROOT = Path(__file__).resolve().parents[2]
VENDOR = ROOT / "src/doosan-robot2"
JOINTS = [f"joint_{index}" for index in range(1, 7)]
MOVEIT = VENDOR / "dsr_moveit2/dsr_moveit_config_m1013/config/joint_limits.yaml"
URDF = VENDOR / "dsr_description2/urdf/m1013.urdf"
INTERFACES = VENDOR / "dsr_description2/ros2_control/m1013.ros2_control.xacro"
CONTROLLER = ROOT / "install/dsr_controller2/share/dsr_controller2/config/dsr_controller2.yaml"
PACKAGE = Path("/opt/ros/jazzy/share/joint_trajectory_controller/package.xml")


# reuse the existing import guard and generation functions without node creation
def load_planning():
    from m1013.m1013_cartesian_line import load_motion

    motion = load_motion()
    kinematics = importlib.import_module("m1013.m1013_inverse_kinematics")
    model = importlib.import_module("m1013.m1013_mdh")
    return motion, kinematics, model


# differentiate the existing fk into a spatial geometric jacobian
def geometric_model(kinematics, model, length):
    transform = model.T.subs(kinematics.MDH_VALUES)
    rotation = transform[:3, :3]
    columns = []
    for joint in kinematics.JOINTS:
        skew = rotation.diff(joint) * rotation.T
        columns.append(transform[:3, 3].diff(joint).col_join(
            sp.Matrix([skew[2, 1], skew[0, 2], skew[1, 0]])
        ))
    jacobian = sp.Matrix.hstack(*columns)
    evaluate = sp.lambdify(kinematics.JOINTS, jacobian, "numpy", cse=True)
    pose = sp.lambdify(kinematics.JOINTS, transform, "numpy", cse=True)
    if length is None:
        length = sum(abs(kinematics.MDH_VALUES[key])
                     for key in (model.a3, model.d4, model.d6))

    def metrics(q):
        matrix = np.array(evaluate(*q), dtype=float)
        matrix[:3] /= length
        singular = np.linalg.svd(matrix, compute_uv=False)
        smallest = float(singular[-1])
        condition = float(singular[0] / smallest) if smallest > 0.0 else float("inf")
        return smallest, condition

    metrics.pose = lambda q: np.asarray(pose(*q), dtype=float)
    return metrics, length


# evaluate the continuous scalar law used by the two existing planners
def progress_value(planner, time, duration):
    u = float(time) / duration
    if planner == "quintic":
        from trajectory_planning.quintic import time_scaling

        return float(time_scaling(time, duration)[0])
    if planner != "cubic_bspline":
        raise ValueError(f"continuous reference adapter is unavailable for {planner}; nominal joint reconstruction remains available")
    from trajectory_planning.cubic_bspline import _basis_values

    knots = np.array([0, 0, 0, 0, 1 / 3, 2 / 3, 1, 1, 1, 1], dtype=float)
    return float(_basis_values(u, knots, 3) @ np.array([0, 0, 0, 1, 1, 1]))


# retain independent configuration bounds with their precise provenance
def limit_sources(motion):
    moveit = yaml.safe_load(MOVEIT.read_text())["joint_limits"]
    joints = {joint.attrib["name"]: joint for joint in ET.parse(URDF).getroot().findall("joint")}
    lower = np.array([float(joints[name].find("limit").get("lower")) for name in JOINTS])
    upper = np.array([float(joints[name].find("limit").get("upper")) for name in JOINTS])
    velocity = np.array([float(joints[name].find("limit").get("velocity")) for name in JOINTS])
    limits = [
        ("q", lower, upper, str(URDF)),
        ("qd", -velocity, velocity, str(URDF)),
        ("q", -motion.MOVEIT_POSITION_LIMITS, motion.MOVEIT_POSITION_LIMITS,
         "m1013_trajectory.py:MOVEIT_POSITION_LIMITS (custom validator constants)"),
        ("q", np.full(6, -2.0 * np.pi), np.full(6, 2.0 * np.pi), "custom ros2_control position cap"),
        ("qd", -np.minimum(motion.MOVEIT_VELOCITY_LIMITS, 3.2),
         np.minimum(motion.MOVEIT_VELOCITY_LIMITS, 3.2), "custom velocity caps"),
        ("qdd", -motion.MOVEIT_ACCELERATION_LIMITS, motion.MOVEIT_ACCELERATION_LIMITS,
         "m1013_trajectory.py:MOVEIT_ACCELERATION_LIMITS"),
    ]
    for key, low, high, enabled in (
        ("q", "min_position", "max_position", None),
        ("qd", None, "max_velocity", "has_velocity_limits"),
        ("qdd", None, "max_acceleration", "has_acceleration_limits"),
    ):
        if enabled and not all(moveit[name].get(enabled) is True for name in JOINTS):
            raise ValueError(f"required MoveIt {key} bounds are disabled or absent")
        hi = np.array([moveit[name][high] for name in JOINTS], dtype=float)
        lo = np.array([moveit[name][low] for name in JOINTS], dtype=float) if low else -hi
        limits.append((key, lo, hi, str(MOVEIT)))
    # interpret only the inspected xacro expressions rather than evaluating code
    root = ET.parse(INTERFACES).getroot()
    properties = {node.get("name"): node.get("value").replace(" ", "")
                  for node in root.iter() if node.tag.endswith("property")}
    if properties.get("double_pi") != "${2.0*pi}" or properties.get("neg_double_pi") != "${-2.0*pi}":
        raise ValueError("unrecognized ros2_control xacro bound expressions")
    symbols = {"${double_pi}": 2 * np.pi, "${neg_double_pi}": -2 * np.pi}
    controls = {node.get("name"): node for node in root.iter("joint")}
    for key, interface in (("q", "position"), ("qd", "velocity")):
        lo, hi = [], []
        for name in JOINTS:
            node = controls[name].find(f"command_interface[@name='{interface}']")
            values = {p.get("name"): p.text.strip() for p in node.findall("param")}
            lo.append(symbols[values["min"]] if values["min"] in symbols else float(values["min"]))
            hi.append(symbols[values["max"]] if values["max"] in symbols else float(values["max"]))
        limits.append((key, np.array(lo), np.array(hi), str(INTERFACES)))
    for key, lo, hi, source in limits:
        if lo.shape != (6,) or hi.shape != (6,) or not np.all(np.isfinite([lo, hi])) or np.any(lo > hi):
            raise ValueError(f"invalid {key} bounds from {source}")
    return limits, [joints[name].get("type") for name in JOINTS]


# inspect the selected configuration without querying or starting ros
def controller_evidence(path):
    data = yaml.safe_load(Path(path).read_text())

    def find(node):
        if isinstance(node, dict):
            if "dsr_moveit_controller" in node and "ros__parameters" in node["dsr_moveit_controller"]:
                return node["dsr_moveit_controller"]["ros__parameters"]
            for value in node.values():
                result = find(value)
                if result is not None:
                    return result
        return None

    params = find(data)
    if params is None:
        raise ValueError("selected YAML has no dsr_moveit_controller parameters")
    version = ET.parse(PACKAGE).getroot().findtext("version")
    return params, version


# fingerprint sources so each future run identifies its configuration snapshot
def fingerprints(paths):
    return {str(path): hashlib.sha256(Path(path).read_bytes()).hexdigest() for path in paths}


# accept only documented explicit thresholds and retain their provenance
def read_policy(path):
    import json

    if path is None:
        return {}
    data = json.loads(Path(path).read_text())
    scalar = ("position_error_m", "orientation_error_rad", "min_sigma", "max_condition",
              "joint_overshoot_rad", "max_ik_step_rad")
    vectors = ("jerk_limits_rad_s3", "jerk_jump_limits_rad_s3")
    if not isinstance(data, dict) or set(data) - set((*scalar, *vectors, "source")):
        raise ValueError("policy must be an object with only documented keys")
    if not isinstance(data.get("source"), str) or not data["source"].strip():
        raise ValueError("policy requires a nonempty source description")
    for key in scalar + vectors:
        value = data.get(key)
        if value is None:
            continue
        items = [value] if key in scalar else value
        if not isinstance(items, list) or any(type(item) not in (int, float) for item in items):
            raise ValueError(f"{key} requires JSON numbers")
        values = np.asarray(value, dtype=float)
        shape = () if key in scalar else (6,)
        if values.shape != shape or not np.all(np.isfinite(values)) or np.any(values < 0):
            raise ValueError(f"invalid nonnegative finite threshold: {key}; expected {shape}")
        if key == "max_condition" and value < 1:
            raise ValueError("max_condition must be at least one")
    return data


# require sourced thresholds without inferring unavailable hardware specifications
def execution_policy(path):
    data = read_policy(path)
    data = {key: value for key, value in data.items() if value is not None}
    required = ("jerk_limits_rad_s3", "position_error_m", "orientation_error_rad",
                "min_sigma", "max_condition")
    missing = [key for key in required if data.get(key) is None]
    if missing:
        raise ValueError(f"--safety-policy requires verified values for {', '.join(missing)}")
    if any(np.any(np.asarray(data[key]) <= 0.0) for key in required):
        raise ValueError("required safety thresholds must be strictly positive")
    if not 0.0 < data.get("max_ik_step_rad", np.pi / 2.0) <= np.pi / 2.0:
        raise ValueError("max_ik_step_rad must be in (0, pi/2]")
    if "jerk_jump_limits_rad_s3" in data and np.any(np.asarray(data["jerk_jump_limits_rad_s3"]) <= 0.0):
        raise ValueError("jerk jump bounds must be positive; exact controller jerk continuity is unsupported")
    return data
