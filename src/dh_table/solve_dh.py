#!/usr/bin/env python3

# import required libraries
import argparse
import numpy as np
import sympy as sp
import rclpy

from getEndEffector import EndEffectorReader
from getMDH_M1013 import (
    position,
    A,
    c,
    A_func,
    c_func,
    unknowns,
    parameter_names,
)


# format one numerical linear equation as latex
def make_latex_equation(row, value):
    row = [0.0 if abs(number) < 1e-12 else number for number in row]
    value = 0.0 if abs(value) < 1e-12 else value

    terms = []
    for coefficient, name in zip(row, parameter_names):
        if not terms:
            terms.append(f"{coefficient:.12g} {name}")
        elif coefficient >= 0:
            terms.append(f"+ {coefficient:.12g} {name}")
        else:
            terms.append(f"- {abs(coefficient):.12g} {name}")

    return " ".join(terms) + f" = {value:.12g}"


# write every collected linear equation before solving the system
def write_equations(filename, samples, A_all, b_all):
    with open(filename, "w", encoding="utf-8") as file:
        file.write("# Linear MDH Calibration Equations\n\n")

        file.write("The unknown parameter vector is\n\n")
        file.write("$$\n")
        file.write(
            r"\mathbf{u} = "
            r"\begin{bmatrix}d_1 & \Delta_{23} & a_3 & d_4 & d_5 & d_6\end{bmatrix}^{T}"
        )
        file.write("\n$$\n\n")
        file.write("where $\\Delta_{23}=d_3-d_2$ and the table uses $d_2=0$.\n\n")

        file.write("The symbolic end-effector position is\n\n")
        file.write("$$\n")
        file.write(sp.latex(position))
        file.write("\n$$\n\n")

        file.write("The symbolic coefficient matrix is\n\n")
        file.write("$$\n")
        file.write(sp.latex(A))
        file.write("\n$$\n\n")

        file.write("The constant term is\n\n")
        file.write("$$\n")
        file.write(sp.latex(c))
        file.write("\n$$\n\n")

        file.write("The numerical system below is solved as $A\\mathbf{u}=b$.\n\n")

        for sample_index, sample in enumerate(samples):
            start = sample_index * 3
            q = sample["joints"]
            p = sample["position"]

            file.write(f"## Pose {sample_index + 1}\n\n")

            file.write("Measured joint angles in radians:\n\n")
            file.write("$$\n")
            file.write(
                r"\begin{bmatrix} "
                + " & ".join(f"{value:.12g}" for value in q)
                + r" \end{bmatrix}"
            )
            file.write("\n$$\n\n")

            file.write("Measured end-effector position:\n\n")
            file.write("$$\n")
            file.write(
                r"\begin{bmatrix} "
                + " & ".join(f"{value:.12g}" for value in p)
                + r" \end{bmatrix}^{T}"
            )
            file.write("\n$$\n\n")

            for axis_index, axis_name in enumerate(["x", "y", "z"]):
                row = A_all[start + axis_index]
                value = b_all[start + axis_index]
                equation = make_latex_equation(row, value)

                file.write(f"${axis_name}$ equation:\n\n")
                file.write("$$\n")
                file.write(equation)
                file.write("\n$$\n\n")


# run the robot measurements and solve the mdh parameters
def main(args=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--samples", type=int, default=20)
    parser.add_argument("--duration", type=float, default=5.0)
    parser.add_argument("--base-frame", default="base_link")
    parser.add_argument("--end-effector-frame", default="link_6")
    parser.add_argument("--equations-file", default="solve_dh_equations.md")
    parsed_args, ros_args = parser.parse_known_args()

    if parsed_args.samples < 2:
        raise ValueError("samples must be at least 2")

    rclpy.init(args=ros_args)
    node = EndEffectorReader(
        parsed_args.base_frame,
        parsed_args.end_effector_frame
    )

    samples = []
    A_rows = []
    b_rows = []

    try:
        for sample_index in range(parsed_args.samples):
            print(f"\ncollecting pose {sample_index + 1}/{parsed_args.samples}")

            # generate and publish a random joint target
            joint_target = node.generate_random_joint_angles()
            node.move_robot(joint_target, parsed_args.duration)

            # wait for the commanded motion to finish
            node.wait_for_motion(parsed_args.duration + 0.5)

            # read the actual measured joint state after the motion
            joint_angles = node.get_joint_angles()

            # read and print the final end effector transformation matrix
            matrix = node.get_end_effector_matrix()
            node.print_matrix(matrix)

            measured_position = np.array([
                matrix[0][3],
                matrix[1][3],
                matrix[2][3],
            ], dtype=float)

            # evaluate the linear model at the measured joint angles
            A_i = np.asarray(
                A_func(*joint_angles),
                dtype=float
            ).reshape(3, len(unknowns))

            c_i = np.asarray(
                c_func(*joint_angles),
                dtype=float
            ).reshape(3)

            b_i = measured_position - c_i

            A_rows.append(A_i)
            b_rows.append(b_i)
            samples.append({
                "joints": np.array(joint_angles, dtype=float),
                "position": measured_position,
            })

            print(
                "measured joints (rad): "
                + ", ".join(f"{value:.6f}" for value in joint_angles)
            )

        A_all = np.vstack(A_rows)
        b_all = np.concatenate(b_rows)

        write_equations(
            parsed_args.equations_file,
            samples,
            A_all,
            b_all,
        )
        print(f"\nequations written to {parsed_args.equations_file}")

        rank = np.linalg.matrix_rank(A_all)
        condition_number = np.linalg.cond(A_all)

        print(f"matrix rank: {rank}")
        print(f"condition number: {condition_number:.6g}")

        if rank < len(unknowns):
            raise RuntimeError(
                f"collected poses do not give rank {len(unknowns)}; "
                "collect better-spread poses"
            )

        solution, residuals, rank, singular_values = np.linalg.lstsq(
            A_all,
            b_all,
            rcond=None,
        )

        d1_value, delta23_value, a3_value, d4_value, d5_value, d6_value = solution

        error = A_all @ solution - b_all
        rmse = np.sqrt(np.mean(error ** 2))

        print("\nsolved mdh parameters")
        print(f"d1 = {d1_value:.12g}")
        print("d2 = 0")
        print(f"d3 = {delta23_value:.12g}")
        print(f"a3 = {a3_value:.12g}")
        print(f"d4 = {d4_value:.12g}")
        print(f"d5 = {d5_value:.12g}")
        print(f"d6 = {d6_value:.12g}")
        print(f"delta23 = d3 - d2 = {delta23_value:.12g}")
        print(f"rmse = {rmse:.12g}")
        print(f"singular values = {singular_values}")

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()