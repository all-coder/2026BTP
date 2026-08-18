#!/usr/bin/env python3

import argparse
import math
import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np


PROJECT_ROOT = Path(__file__).resolve().parent
ALGORITHMIC_MDH_PATH = PROJECT_ROOT / "repos" / "AlgorithmicMDH" / "Python"
DSR_DESCRIPTION_PATH = PROJECT_ROOT / "src" / "doosan-robot2" / "dsr_description2"
URDF_PATH = (
    PROJECT_ROOT
    / "src"
    / "doosan-robot2"
    / "dsr_description2"
    / "urdf"
    / "m1013.urdf"
)
TABLE_IMAGE_PATH = PROJECT_ROOT / "m1013_modified_dh_table.png"
FRAMES_IMAGE_PATH = PROJECT_ROOT / "m1013_mdh_frames.png"
FRAMES_XY_IMAGE_PATH = PROJECT_ROOT / "m1013_mdh_frames_xy.png"
FRAMES_XZ_IMAGE_PATH = PROJECT_ROOT / "m1013_mdh_frames_xz.png"
FRAMES_YZ_IMAGE_PATH = PROJECT_ROOT / "m1013_mdh_frames_yz.png"

LINE_GEOMETRY_EPSILON = 1e-8
SNAP_RIGHT_ANGLE_TOLERANCE = 1e-3
TYPE_NAMES = {
    0: "COLLINEAR",
    1: "DISTANT",
    2: "INTERSECTED",
    3: "SKEWED",
}


# Add the authors' Python implementation to the import path.
sys.path.insert(0, str(ALGORITHMIC_MDH_PATH))
from AlgorithmicMDH import AlgorithmicMDH  # noqa: E402
from ForwardKinematics import ForwardKinematics  # noqa: E402
from Line import Line  # noqa: E402
from LineGeometry import LineGeometry  # noqa: E402


def load_robot():
    return ET.parse(URDF_PATH).getroot()


def parse_bool(value):
    normalized = value.lower()
    if normalized == "true":
        return True
    if normalized == "false":
        return False
    raise argparse.ArgumentTypeError("--viewer must be either true or false")


def parse_args():
    parser = argparse.ArgumentParser(description="Generate the Doosan M1013 Modified DH table.")
    parser.add_argument("--viewer", type=parse_bool, default=False, help="Open PyBullet viewer: true or false")
    return parser.parse_args()


def parse_vector(text, default):
    if text is None:
        return np.array(default, dtype=float)
    return np.array([float(value) for value in text.split()], dtype=float)


def snapped_rpy(rpy):
    snapped = []
    for angle in rpy:
        value = angle
        for multiple in range(-4, 5):
            target = multiple * math.pi / 2.0
            if abs(angle - target) < SNAP_RIGHT_ANGLE_TOLERANCE:
                value = target
                break
        snapped.append(value)
    return np.array(snapped, dtype=float)


def rotation_from_rpy(rpy):
    # The Doosan URDF writes intended right angles as 1.571, so snap them for stability.
    roll, pitch, yaw = snapped_rpy(rpy)
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)

    rotation_x = np.array(
        [[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]],
        dtype=float,
    )
    rotation_y = np.array(
        [[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]],
        dtype=float,
    )
    rotation_z = np.array(
        [[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]],
        dtype=float,
    )
    return rotation_z @ rotation_y @ rotation_x


def transform_from_origin(origin_element):
    transform = np.eye(4)
    if origin_element is None:
        return transform

    transform[:3, :3] = rotation_from_rpy(
        parse_vector(origin_element.get("rpy"), [0.0, 0.0, 0.0])
    )
    transform[:3, 3] = parse_vector(origin_element.get("xyz"), [0.0, 0.0, 0.0])
    return transform


def rotation_about_axis(axis, angle):
    axis = normalize(axis)
    x, y, z = axis
    c = math.cos(angle)
    s = math.sin(angle)
    one_minus_c = 1.0 - c
    return np.array(
        [
            [
                c + x * x * one_minus_c,
                x * y * one_minus_c - z * s,
                x * z * one_minus_c + y * s,
            ],
            [
                y * x * one_minus_c + z * s,
                c + y * y * one_minus_c,
                y * z * one_minus_c - x * s,
            ],
            [
                z * x * one_minus_c - y * s,
                z * y * one_minus_c + x * s,
                c + z * z * one_minus_c,
            ],
        ],
        dtype=float,
    )


def motion_transform(axis, joint_type, value):
    transform = np.eye(4)
    if joint_type in ("revolute", "continuous"):
        transform[:3, :3] = rotation_about_axis(axis, value)
    elif joint_type == "prismatic":
        transform[:3, 3] = normalize(axis) * value
    return transform


def normalize(vector):
    norm = np.linalg.norm(vector)
    if norm == 0.0:
        raise ValueError(f"Cannot normalize zero vector: {vector}")
    return vector / norm


def get_serial_chain(robot):
    links = {link.get("name") for link in robot.findall("link")}
    child_links = {joint.find("child").get("link") for joint in robot.findall("joint")}
    base_link = "base_link" if "base_link" in links else sorted(links - child_links)[0]

    joints_by_parent = {}
    for joint in robot.findall("joint"):
        parent_link = joint.find("parent").get("link")
        joints_by_parent.setdefault(parent_link, []).append(joint)

    chain = []
    current_link = base_link
    while current_link in joints_by_parent:
        next_joints = joints_by_parent[current_link]
        if len(next_joints) != 1:
            names = [joint.get("name") for joint in next_joints]
            raise ValueError(f"Expected a serial chain at {current_link}, got {names}")
        joint = next_joints[0]
        chain.append(joint)
        current_link = joint.find("child").get("link")

    return base_link, current_link, chain


def get_joint_axes_in_base_frame(chain):
    transform = np.eye(4)
    p_list = [transform[:3, 3].copy()]
    z_list = [np.array([0.0, 0.0, 1.0])]
    x_0 = np.array([1.0, 0.0, 0.0])

    joint_records = []
    joint_names = []
    joint_types = []
    child_links = []
    zero_urdf_transforms = [transform.copy()]

    for joint in chain:
        origin_transform = transform_from_origin(joint.find("origin"))
        transform = transform @ origin_transform

        joint_type = joint.get("type")
        axis_element = joint.find("axis")
        axis_local = normalize(
            parse_vector(
                axis_element.get("xyz") if axis_element is not None else None,
                [1.0, 0.0, 0.0],
            )
        )
        child_link = joint.find("child").get("link")

        joint_records.append(
            {
                "name": joint.get("name"),
                "type": joint_type,
                "child_link": child_link,
                "axis_local": axis_local,
                "origin_transform": origin_transform,
            }
        )

        if joint_type != "fixed":
            # Transform the local joint axis into the base coordinate frame.
            axis_base = transform[:3, :3] @ axis_local
            p_list.append(transform[:3, 3].copy())
            z_list.append(normalize(axis_base))
            joint_names.append(joint.get("name"))
            joint_types.append(0 if joint_type in ("revolute", "continuous") else 1)
            child_links.append(child_link)
            zero_urdf_transforms.append(transform.copy())

    p_tcf = transform[:3, 3].copy()
    z_tcf = normalize(transform[:3, :3] @ np.array([0.0, 0.0, 1.0]))
    x_tcf = normalize(transform[:3, :3] @ np.array([1.0, 0.0, 0.0]))

    return {
        "p_list": p_list,
        "z_list": z_list,
        "p_tcf": p_tcf,
        "z_tcf": z_tcf,
        "x_tcf": x_tcf,
        "x_0": x_0,
        "joint_names": joint_names,
        "joint_types": joint_types,
        "child_links": child_links,
        "joint_records": joint_records,
        "zero_urdf_transforms": zero_urdf_transforms,
    }


def run_algorithmic_mdh(axis_data):
    # AlgorithmicMDH mutates the input lists by appending the TCF line, so pass copies.
    z_list = [axis.copy() for axis in axis_data["z_list"]]
    p_list = [point.copy() for point in axis_data["p_list"]]
    return AlgorithmicMDH(
        z_list,
        p_list,
        axis_data["z_tcf"].copy(),
        axis_data["p_tcf"].copy(),
        axis_data["x_tcf"].copy(),
        axis_data["x_0"].copy(),
    )


def compute_line_geometries(axis_data):
    p_all = axis_data["p_list"] + [axis_data["p_tcf"]]
    z_all = axis_data["z_list"] + [axis_data["z_tcf"]]
    geometries = []
    for index in range(len(z_all) - 1):
        line_1 = Line(z_all[index], p_all[index])
        line_2 = Line(z_all[index + 1], p_all[index + 1])
        geometries.append(LineGeometry(line_1, line_2, LINE_GEOMETRY_EPSILON))
    return geometries


def mdh_frame_origins(axis_data, geometries):
    origins = [axis_data["p_list"][0]]
    for index in range(1, len(axis_data["z_list"])):
        # The origin of frame {i} is the foot on L_i from LG(L_i, L_{i+1}).
        origins.append(geometries[index].t1)
    return origins


def make_mdh_rows(algorithmic_mdh, joint_names):
    rows = []
    for index, joint_name in enumerate(joint_names):
        alpha = clean_scalar(algorithmic_mdh.MDH.alpha[index])
        a = clean_scalar(algorithmic_mdh.MDH.a[index])
        d = clean_scalar(algorithmic_mdh.MDH.d[index])
        theta = clean_scalar(algorithmic_mdh.MDH.theta[index])
        rows.append(
            {
                "i": index + 1,
                "joint": joint_name,
                "alpha": alpha,
                "a": a,
                "d": d,
                "theta": theta,
                "alpha_deg": math.degrees(alpha),
                "theta_deg": math.degrees(theta),
                "joint_variable": f"theta{index + 1} = theta{index + 1}0 + q{index + 1}",
            }
        )
    return rows


def clean_scalar(value, tolerance=1e-10):
    value = float(value)
    return 0.0 if abs(value) < tolerance else value


def format_vector(vector):
    return "[" + ", ".join(f"{clean_scalar(value): .6f}" for value in vector) + "]"


def print_extracted_axes(axis_data, base_link, terminal_link):
    print("\nDetected serial chain")
    print(f"  base frame: {base_link}")
    print(f"  terminal/tool frame: {terminal_link}")
    for index, name in enumerate(axis_data["joint_names"], start=1):
        print(f"  {index}: {name} -> {axis_data['child_links'][index - 1]}")

    print("\nExtracted joint-axis lines in the base frame")
    print("  i  name             p_i [m]                         z_i")
    for index, (point, axis) in enumerate(zip(axis_data["p_list"], axis_data["z_list"])):
        name = "base_z" if index == 0 else axis_data["joint_names"][index - 1]
        print(f"  {index:<2d} {name:<16s} {format_vector(point):<32s} {format_vector(axis)}")
    print(
        f"  {len(axis_data['z_list']):<2d} {'tcf_z':<16s} "
        f"{format_vector(axis_data['p_tcf']):<32s} {format_vector(axis_data['z_tcf'])}"
    )


def print_line_relations(geometries):
    print("\nAdjacent line-geometry classifications from the repository")
    for index, geometry in enumerate(geometries):
        print(
            f"  L{index}-L{index + 1}: {TYPE_NAMES[geometry.type]:<11s} "
            f"alpha={clean_scalar(geometry.alpha): .8f} rad  "
            f"a={clean_scalar(geometry.a): .8f} m"
        )


def print_mdh_table(rows):
    print("\nM1013 Modified DH table")
    print(
        "  i  joint       alpha_i [rad]  alpha_i [deg]  "
        "a_i [m]      d_i0 [m]     theta_i0 [rad]  theta_i0 [deg]  joint variable"
    )
    for row in rows:
        print(
            f"  {row['i']:<2d} {row['joint']:<11s}"
            f"{row['alpha']:>14.8f} {row['alpha_deg']:>14.4f} "
            f"{row['a']:>11.8f} {row['d']:>12.8f} "
            f"{row['theta']:>16.8f} {row['theta_deg']:>16.4f}  "
            f"{row['joint_variable']}"
        )


def save_mdh_table_image(rows):
    os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib")
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    headers = [
        "i",
        "joint",
        "alpha_i [rad]",
        "alpha_i [deg]",
        "a_i [m]",
        "d_i0 [m]",
        "theta_i0 [rad]",
        "theta_i0 [deg]",
        "Joint variable",
    ]
    cells = [
        [
            row["i"],
            row["joint"],
            f"{row['alpha']:.8f}",
            f"{row['alpha_deg']:.4f}",
            f"{row['a']:.8f}",
            f"{row['d']:.8f}",
            f"{row['theta']:.8f}",
            f"{row['theta_deg']:.4f}",
            row["joint_variable"],
        ]
        for row in rows
    ]

    fig, ax = plt.subplots(figsize=(16.0, 4.0))
    ax.axis("off")
    ax.set_title("Doosan M1013 Modified DH Table", fontsize=15, weight="bold", pad=18)
    table = ax.table(cellText=cells, colLabels=headers, cellLoc="center", loc="center")
    table.auto_set_font_size(False)
    table.set_fontsize(10)
    table.scale(1.0, 1.55)

    for (row_index, _), cell in table.get_celld().items():
        cell.set_edgecolor("#d5d8de")
        if row_index == 0:
            cell.set_facecolor("#243447")
            cell.set_text_props(color="white", weight="bold")
        else:
            cell.set_facecolor("#f7f8fa" if row_index % 2 == 0 else "white")

    fig.tight_layout()
    fig.savefig(TABLE_IMAGE_PATH, dpi=200, bbox_inches="tight")
    plt.close(fig)


def save_mdh_frame_image(axis_data, algorithmic_mdh, frame_origins):
    os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib")
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D

    views = [
        (FRAMES_IMAGE_PATH, "Perspective", 22, -58),
        (FRAMES_XY_IMAGE_PATH, "XY View", 90, -90),
        (FRAMES_XZ_IMAGE_PATH, "XZ View", 0, -90),
        (FRAMES_YZ_IMAGE_PATH, "YZ View", 0, 0),
    ]

    for image_path, view_name, elev, azim in views:
        fig = plt.figure(figsize=(9.5, 8.0))
        ax = fig.add_subplot(111, projection="3d")
        title = "Doosan M1013 Modified DH Frame Assignments"
        if view_name != "Perspective":
            title = f"{title} - {view_name}"
        ax.set_title(title, fontsize=13, pad=14)
        draw_mdh_frame_scene(ax, axis_data, algorithmic_mdh, frame_origins, Line2D)
        ax.view_init(elev=elev, azim=azim)
        fig.tight_layout()
        fig.savefig(image_path, dpi=200, bbox_inches="tight")
        plt.close(fig)


def draw_mdh_frame_scene(ax, axis_data, algorithmic_mdh, frame_origins, line_2d):
    axis_length = 0.14
    frame_length = 0.09
    z_axes = axis_data["z_list"]
    skeleton_points = np.vstack(frame_origins)

    ax.plot(
        skeleton_points[:, 0],
        skeleton_points[:, 1],
        skeleton_points[:, 2],
        color="#d9822b",
        linewidth=2.8,
        marker="o",
        markersize=4.0,
        alpha=0.95,
    )

    for index, (point, axis) in enumerate(zip(axis_data["p_list"], z_axes)):
        start = point - axis_length * axis
        end = point + axis_length * axis
        color = "#4a4a4a" if index == 0 else "#111111"
        ax.plot(
            [start[0], end[0]],
            [start[1], end[1]],
            [start[2], end[2]],
            color=color,
            linewidth=1.7,
            alpha=0.75,
        )
        ax.scatter(point[0], point[1], point[2], color="#111111", s=13)

    for index, origin in enumerate(frame_origins):
        z_axis = normalize(z_axes[index])
        x_axis = normalize(algorithmic_mdh.x_list[index])
        y_axis = normalize(np.cross(z_axis, x_axis))

        ax.quiver(*origin, *x_axis, length=frame_length, color="#c7352f", linewidth=1.8)
        ax.quiver(*origin, *y_axis, length=frame_length, color="#238443", linewidth=1.8)
        ax.quiver(*origin, *z_axis, length=frame_length, color="#2369c9", linewidth=1.8)
        label_offsets = [
            np.array([0.035, -0.030, 0.000]),
            np.array([0.050, 0.000, 0.025]),
            np.array([-0.050, 0.035, 0.020]),
            np.array([0.055, -0.010, 0.025]),
            np.array([-0.060, 0.045, 0.000]),
            np.array([0.050, -0.060, 0.030]),
            np.array([-0.030, 0.060, 0.045]),
        ]
        label_offset = label_offsets[index] if index < len(label_offsets) else np.zeros(3)
        label_point = origin + label_offset
        ax.text(
            label_point[0],
            label_point[1],
            label_point[2],
            f"{{{index}}}",
            fontsize=10,
            color="#111111",
            weight="bold",
        )

    legend_handles = [
        line_2d([0], [0], color="#d9822b", lw=3, marker="o", label="frame skeleton"),
        line_2d([0], [0], color="#111111", lw=2, label="joint axes"),
        line_2d([0], [0], color="#c7352f", lw=2, label="x_i"),
        line_2d([0], [0], color="#238443", lw=2, label="y_i"),
        line_2d([0], [0], color="#2369c9", lw=2, label="z_i"),
    ]
    ax.legend(handles=legend_handles, loc="upper left", frameon=False)

    all_points = np.vstack(frame_origins + axis_data["p_list"] + [axis_data["p_tcf"]])
    set_axes_equal(ax, all_points)
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_zlabel("z [m]")


def set_axes_equal(ax, points):
    center = points.mean(axis=0)
    span = np.ptp(points, axis=0)
    radius = max(float(span.max()) * 0.6, 0.2)
    ax.set_xlim(center[0] - radius, center[0] + radius)
    ax.set_ylim(center[1] - radius, center[1] + radius)
    ax.set_zlim(center[2] - radius, center[2] + radius)
    ax.set_box_aspect([1, 1, 1])


def urdf_fk_for_config(axis_data, joint_values):
    transform = np.eye(4)
    transforms = [transform.copy()]
    movable_index = 0

    for record in axis_data["joint_records"]:
        transform = transform @ record["origin_transform"]
        if record["type"] != "fixed":
            transform = transform @ motion_transform(
                record["axis_local"], record["type"], joint_values[movable_index]
            )
            transforms.append(transform.copy())
            movable_index += 1

    return transforms


def validate(axis_data, algorithmic_mdh, frame_origins):
    print("\nValidation")
    axis_norm_errors = [abs(np.linalg.norm(axis) - 1.0) for axis in axis_data["z_list"]]
    finite_values = np.array(
        [
            *algorithmic_mdh.MDH.alpha,
            *algorithmic_mdh.MDH.a,
            *algorithmic_mdh.MDH.d,
            *algorithmic_mdh.MDH.theta,
        ],
        dtype=float,
    )

    frame_errors = []
    for index, z_axis in enumerate(axis_data["z_list"]):
        x_axis = normalize(algorithmic_mdh.x_list[index])
        z_axis = normalize(z_axis)
        y_axis = normalize(np.cross(z_axis, x_axis))
        frame_errors.extend(
            [
                abs(np.dot(x_axis, y_axis)),
                abs(np.dot(y_axis, z_axis)),
                abs(np.dot(z_axis, x_axis)),
                abs(np.linalg.norm(x_axis) - 1.0),
                abs(np.linalg.norm(y_axis) - 1.0),
                abs(np.linalg.norm(z_axis) - 1.0),
            ]
        )

    fk_errors = validate_fk(axis_data, algorithmic_mdh)

    print(f"  actuated joints: {len(axis_data['joint_names'])}")
    print(f"  max axis norm error: {max(axis_norm_errors):.3e}")
    print(f"  MDH values finite: {np.all(np.isfinite(finite_values))}")
    print(f"  max frame orthogonality/norm error: {max(frame_errors):.3e}")
    print(f"  max FK agreement error over samples: {max(fk_errors):.3e}")
    print(f"  zero-configuration end-frame origin: {format_vector(frame_origins[-1])}")


def validate_fk(axis_data, algorithmic_mdh):
    joint_count = len(axis_data["joint_names"])
    joint_types = axis_data["joint_types"]
    fk = ForwardKinematics(algorithmic_mdh.MDH)
    zero_mdh = fk.calc_T_list(np.zeros(joint_count), joint_types)
    urdf_zero = axis_data["zero_urdf_transforms"]
    mdh_to_urdf = [np.linalg.inv(zero_mdh[index]) @ urdf_zero[index] for index in range(joint_count + 1)]

    samples = [
        np.zeros(joint_count),
        np.array([0.2, -0.3, 0.4, -0.5, 0.6, -0.7])[:joint_count],
        np.array([-1.0, 0.5, -0.2, 0.8, -0.4, 0.3])[:joint_count],
    ]
    errors = []

    for joint_values in samples:
        mdh_transforms = fk.calc_T_list(joint_values, joint_types)
        urdf_transforms = urdf_fk_for_config(axis_data, joint_values)
        for index in range(joint_count + 1):
            predicted_urdf = mdh_transforms[index] @ mdh_to_urdf[index]
            errors.append(float(np.linalg.norm(predicted_urdf - urdf_transforms[index])))

    return errors


def make_pybullet_urdf_copy():
    # PyBullet does not reliably resolve ROS package:// mesh paths outside ROS.
    viewer_urdf_path = Path("/tmp/m1013_pybullet_viewer.urdf")
    urdf_text = URDF_PATH.read_text()
    urdf_text = urdf_text.replace("package://dsr_description2", str(DSR_DESCRIPTION_PATH))
    viewer_urdf_path.write_text(urdf_text)
    return viewer_urdf_path


def show_pybullet_viewer(axis_data, algorithmic_mdh, frame_origins):
    try:
        import pybullet
        import time
    except ImportError:
        print("\nPyBullet viewer requested, but pybullet is not installed.")
        print("Install pybullet to use: python3 generate_m1013_mdh.py --viewer true")
        return

    viewer_urdf_path = make_pybullet_urdf_copy()
    client_id = pybullet.connect(pybullet.GUI)
    if client_id < 0:
        print("\nPyBullet viewer requested, but the GUI connection could not be opened.")
        return

    pybullet.configureDebugVisualizer(pybullet.COV_ENABLE_GUI, 0)
    pybullet.resetDebugVisualizerCamera(2.2, 65, -20, [0.0, 0.03, 0.8])
    robot_id = pybullet.loadURDF(str(viewer_urdf_path), useFixedBase=True)

    for joint_index in range(pybullet.getNumJoints(robot_id)):
        pybullet.resetJointState(robot_id, joint_index, 0.0)

    frame_length = 0.12
    for index, origin in enumerate(frame_origins):
        z_axis = normalize(axis_data["z_list"][index])
        x_axis = normalize(algorithmic_mdh.x_list[index])
        y_axis = normalize(np.cross(z_axis, x_axis))

        for axis, color in [(x_axis, [1, 0, 0]), (y_axis, [0, 1, 0]), (z_axis, [0, 0, 1])]:
            pybullet.addUserDebugLine(
                origin,
                origin + frame_length * axis,
                lineColorRGB=color,
                lineWidth=3,
                lifeTime=0,
            )
        pybullet.addUserDebugText(
            f"{{{index}}}",
            origin + np.array([0.025, 0.025, 0.025]),
            textColorRGB=[0, 0, 0],
            textSize=1.2,
            lifeTime=0,
        )

    print("\nPyBullet viewer is open. Close the window or interrupt the script to exit.")
    while pybullet.isConnected():
        pybullet.stepSimulation()
        time.sleep(1.0 / 60.0)


def main():
    args = parse_args()
    robot = load_robot()
    base_link, terminal_link, chain = get_serial_chain(robot)
    axis_data = get_joint_axes_in_base_frame(chain)

    algorithmic_mdh = run_algorithmic_mdh(axis_data)
    geometries = compute_line_geometries(axis_data)
    frame_origins = mdh_frame_origins(axis_data, geometries)
    rows = make_mdh_rows(algorithmic_mdh, axis_data["joint_names"])

    print_extracted_axes(axis_data, base_link, terminal_link)
    print_line_relations(geometries)
    print_mdh_table(rows)

    save_mdh_table_image(rows)
    save_mdh_frame_image(axis_data, algorithmic_mdh, frame_origins)
    validate(axis_data, algorithmic_mdh, frame_origins)

    print(f"\nSaved table image: {TABLE_IMAGE_PATH}")
    print(f"Saved frame image: {FRAMES_IMAGE_PATH}")
    print(f"Saved XY frame image: {FRAMES_XY_IMAGE_PATH}")
    print(f"Saved XZ frame image: {FRAMES_XZ_IMAGE_PATH}")
    print(f"Saved YZ frame image: {FRAMES_YZ_IMAGE_PATH}")

    if args.viewer:
        show_pybullet_viewer(axis_data, algorithmic_mdh, frame_origins)


if __name__ == "__main__":
    main()
