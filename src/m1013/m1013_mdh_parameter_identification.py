#!/usr/bin/env python3

# import required libraries
import argparse
import numpy as np
import sympy as sp
import rclpy

from utils.config import CONFIG
from utils.joint_controller import JointController
from m1013_mdh import (
    T,
    theta1,
    theta2,
    theta3,
    theta4,
    theta5,
    theta6,
    d1,
    d2,
    a3,
    d4,
    d6,
)

# define the five mdh parameters used for identification
joint_symbols = [theta1, theta2, theta3, theta4, theta5, theta6]
unknowns = [d1, d2, a3, d4, d6]
parameter_names = [r"d_1", r"d_2", r"a_3", r"d_4", r"d_6"]

# extract the symbolic end effector position
position = sp.Matrix([T[0, 3], T[1, 3], T[2, 3]])

# build the linear parameter model p = A(q)u + c(q)
A = sp.simplify(position.jacobian(unknowns))
zero_parameters = {parameter: 0 for parameter in unknowns}
c = sp.simplify(position.subs(zero_parameters))

# verify that the selected parameters enter the model linearly
reconstructed_position = sp.simplify(A * sp.Matrix(unknowns) + c)
linearity_error = sp.simplify(position - reconstructed_position)

if any(sp.simplify(value) != 0 for value in linearity_error):
    raise RuntimeError("m1013 position model is not linear in the selected parameters")

# create numerical functions from the symbolic model
A_func = sp.lambdify(joint_symbols, A, modules="numpy")
c_func = sp.lambdify(joint_symbols, c, modules="numpy")
T_func = sp.lambdify(joint_symbols + unknowns, T, modules="numpy")

# format one numerical calibration equation
def make_equation(row, value):
    row = [0.0 if abs(number) < 1e-12 else float(number) for number in row]
    value = 0.0 if abs(value) < 1e-12 else float(value)

    terms = []

    for coefficient, name in zip(row, parameter_names):
        if not terms:
            terms.append(f"{coefficient:.12g} {name}")
        elif coefficient >= 0:
            terms.append(f"+ {coefficient:.12g} {name}")
        else:
            terms.append(f"- {abs(coefficient):.12g} {name}")

    return " ".join(terms) + f" = {value:.12g}"

# write the symbolic model and collected equations to a markdown file
def write_equations(filename, samples, A_all, b_all):
    with open(filename, "w", encoding="utf-8") as file:
        file.write("# M1013 MDH Parameter Identification\n\n")
        file.write("The identified parameter vector is\n\n")
        file.write("$$\n")
        file.write(
            r"\mathbf{u} = "
            r"\begin{bmatrix}d_1 & d_2 & a_3 & d_4 & d_6\end{bmatrix}^{T}"
        )
        file.write("\n$$\n\n")
        file.write("The symbolic end-effector position is\n\n")
        file.write("$$\n")
        file.write(sp.latex(position))
        file.write("\n$$\n\n")
        file.write("The linear model is\n\n")
        file.write("$$\n")
        file.write(r"\mathbf{p}=A(\mathbf{q})\mathbf{u}+\mathbf{c}(\mathbf{q})")
        file.write("\n$$\n\n")
        file.write("The symbolic coefficient matrix is\n\n")
        file.write("$$\n")
        file.write(sp.latex(A))
        file.write("\n$$\n\n")
        file.write("The symbolic constant term is\n\n")
        file.write("$$\n")
        file.write(sp.latex(c))
        file.write("\n$$\n\n")
        file.write("The numerical system below is solved as $A\\mathbf{u}=\\mathbf{b}$.\n\n")

        for sample_index, sample in enumerate(samples):
            start = sample_index * 3
            joints = sample["joints"]
            measured_position = sample["position"]

            file.write(f"## Pose {sample_index + 1}\n\n")
            file.write("Measured joint angles in radians:\n\n")
            file.write("$$\n")
            file.write(
                r"\begin{bmatrix}"
                + " & ".join(f"{value:.12g}" for value in joints)
                + r"\end{bmatrix}"
            )
            file.write("\n$$\n\n")
            file.write("Measured end-effector position in metres:\n\n")
            file.write("$$\n")
            file.write(
                r"\begin{bmatrix}"
                + " & ".join(f"{value:.12g}" for value in measured_position)
                + r"\end{bmatrix}^{T}"
            )
            file.write("\n$$\n\n")

            for axis_index, axis_name in enumerate(["x", "y", "z"]):
                row = A_all[start + axis_index]
                value = b_all[start + axis_index]

                file.write(f"${axis_name}$ equation:\n\n")
                file.write("$$\n")
                file.write(make_equation(row, value))
                file.write("\n$$\n\n")

# build the three calibration equations for one pose
def build_sample_equations(joint_angles, measured_position):
    A_i = np.asarray(A_func(*joint_angles), dtype=float).reshape(3, len(unknowns))
    c_i = np.asarray(c_func(*joint_angles), dtype=float).reshape(3)
    b_i = measured_position - c_i

    if not np.all(np.isfinite(A_i)):
        raise RuntimeError("non-finite values found in the coefficient matrix")

    if not np.all(np.isfinite(b_i)):
        raise RuntimeError("non-finite values found in the measurement vector")

    return A_i, b_i

# solve the stacked linear least-squares system
def solve_parameters(A_all, b_all):
    rank = np.linalg.matrix_rank(A_all)
    condition_number = np.linalg.cond(A_all)

    print(f"\nmatrix rank: {rank}/{len(unknowns)}")
    print(f"condition number: {condition_number:.6g}")

    if rank < len(unknowns):
        raise RuntimeError(
            "collected poses do not independently identify all five mdh parameters"
        )

    solution, residuals, solved_rank, singular_values = np.linalg.lstsq(
        A_all,
        b_all,
        rcond=None,
    )

    prediction_error = A_all @ solution - b_all
    rmse = np.sqrt(np.mean(prediction_error ** 2))

    return solution, residuals, solved_rank, singular_values, rmse

# verify the identified mdh parameters using forward kinematics
def verify_forward_kinematics(samples, solution):
    squared_errors = []
    squared_orientation_errors = []
    matrix_comparisons = []

    print("\nforward kinematics verification")
    print("-" * 72)

    for sample_index, sample in enumerate(samples):
        joints = sample["joints"]
        measured_position = sample["position"]
        measured_matrix = sample["matrix"]

        matrix = np.asarray(
            T_func(*(list(joints) + list(solution))),
            dtype=float,
        ).reshape(4, 4)

        fk_position = matrix[:3, 3]
        error = fk_position - measured_position
        error_norm = np.linalg.norm(error)

        rotation_error = measured_matrix[:3, :3].T @ matrix[:3, :3]
        cos_angle = (np.trace(rotation_error) - 1.0) / 2.0
        orientation_error = np.arccos(np.clip(cos_angle, -1.0, 1.0))

        squared_errors.extend(error ** 2)
        squared_orientation_errors.append(orientation_error ** 2)
        matrix_comparisons.append((matrix, measured_matrix))

        print(f"pose {sample_index + 1}")
        print(
            "  measured xyz (m): "
            + ", ".join(f"{value:.9f}" for value in measured_position)
        )
        print(
            "  fk xyz       (m): "
            + ", ".join(f"{value:.9f}" for value in fk_position)
        )
        print(
            "  error xyz    (m): "
            + ", ".join(f"{value:.9f}" for value in error)
        )
        print(f"  position error   : {error_norm:.9f} m")
        print(
            f"  orientation error: {orientation_error:.9f} rad "
            f"({np.degrees(orientation_error):.6f} deg)"
        )

    verification_rmse = np.sqrt(np.mean(squared_errors))
    orientation_rmse = np.sqrt(np.mean(squared_orientation_errors))

    print("-" * 72)
    print(f"position verification rmse   : {verification_rmse:.12g} m")
    print(
        f"orientation verification rmse: {orientation_rmse:.12g} rad "
        f"({np.degrees(orientation_rmse):.9f} deg)"
    )

    print("\ntransformation matrix comparison")
    print("-" * 144)

    for sample_index, (calculated_matrix, actual_matrix) in enumerate(
        matrix_comparisons
    ):
        print(f"pose {sample_index + 1}")
        print(
            "  calculated transformation matrix              "
            "actual transformation matrix (ros)"
        )

        for calculated_row, actual_row in zip(calculated_matrix, actual_matrix):
            calculated_text = (
                "[" + " ".join(f"{value: .9f}" for value in calculated_row) + "]"
            )
            actual_text = (
                "[" + " ".join(f"{value: .9f}" for value in actual_row) + "]"
            )
            print(f"  {calculated_text}    {actual_text}")

        print()

    return verification_rmse

# collect robot poses and identify the mdh parameters
def main(args=None):
    parser = argparse.ArgumentParser(
        description="identify the five geometric mdh parameters of the doosan m1013"
    )

    parser.add_argument("--samples", type=int, default=10)
    parser.add_argument("--duration", type=float, default=5.0)
    parser.add_argument("--base-frame", default=CONFIG["frames"]["base"])
    parser.add_argument("--end-effector-frame", default=CONFIG["frames"]["end_effector"])
    parser.add_argument(
        "--equations-file",
        default="/home/niranjanm/main/btp/2026BTP/materials/m1013_mdh_parameter_identification_equations.md",
    )

    parsed_args, ros_args = parser.parse_known_args()

    # validate command line inputs
    if parsed_args.samples < 2:
        raise ValueError("samples must be at least 2")

    if parsed_args.duration <= 0:
        raise ValueError("duration must be greater than zero")

    # start ros and create the joint controller
    rclpy.init(args=ros_args)
    node = JointController(parsed_args.base_frame, parsed_args.end_effector_frame)

    samples = []
    A_rows = []
    b_rows = []

    try:
        # collect random calibration poses
        for sample_index in range(parsed_args.samples):
            print(f"\ncollecting pose {sample_index + 1}/{parsed_args.samples}")

            # generate and command a random joint target
            joint_target = node.generate_random_joint_angles()
            node.move_robot(joint_target, parsed_args.duration)

            # wait for the commanded motion to finish
            node.wait_for_motion(parsed_args.duration + 0.5)

            # read the measured joint angles
            joint_angles = node.get_joint_angles()

            if len(joint_angles) != 6:
                raise RuntimeError("expected six measured joint angles")

            # read the measured end effector transformation
            matrix = np.asarray(
                node.get_end_effector_matrix(),
                dtype=float,
            ).reshape(4, 4)
            node.print_matrix(matrix)

            # extract the measured end effector position
            measured_position = matrix[:3, 3].copy()

            if not np.all(np.isfinite(measured_position)):
                raise RuntimeError("non-finite end effector position received from tf")

            # build the three linear equations for this pose
            A_i, b_i = build_sample_equations(joint_angles, measured_position)

            A_rows.append(A_i)
            b_rows.append(b_i)
            samples.append(
                {
                    "joints": np.array(joint_angles, dtype=float),
                    "position": measured_position,
                    "matrix": matrix.copy(),
                }
            )

            print(
                "measured joints (rad): "
                + ", ".join(f"{value:.6f}" for value in joint_angles)
            )
            print(
                "measured position (m): "
                + ", ".join(f"{value:.6f}" for value in measured_position)
            )

        # stack all pose equations into one system
        A_all = np.vstack(A_rows)
        b_all = np.concatenate(b_rows)

        # write the equations used for identification
        write_equations(parsed_args.equations_file, samples, A_all, b_all)
        print(f"\nequations written to {parsed_args.equations_file}")

        # solve the five mdh parameters
        solution, residuals, rank, singular_values, rmse = solve_parameters(
            A_all,
            b_all,
        )

        d1_value, d2_value, a3_value, d4_value, d6_value = solution

        # print the identified mdh parameters
        print("\nidentified m1013 mdh parameters")
        print(f"d1 = {d1_value:.12g} m")
        print(f"d2 = {d2_value:.12g} m")
        print(f"a3 = {a3_value:.12g} m")
        print(f"d4 = {d4_value:.12g} m")
        print(f"d6 = {d6_value:.12g} m")
        print(f"rmse = {rmse:.12g} m")
        print(f"singular values = {singular_values}")

        if residuals.size > 0:
            print(f"least-squares residual sum = {residuals[0]:.12g}")

        # verify the identified parameters against all collected poses
        verify_forward_kinematics(samples, solution)

    except Exception as error:
        node.get_logger().error(str(error))
        raise

    finally:
        # shut down the ros node
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
