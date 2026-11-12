import math
import numpy as np


# move an angle to the equivalent value nearest to the reference
def _nearest_angle(angle, reference):
    return angle + 2.0 * math.pi * round((reference - angle) / (2.0 * math.pi))


# build the first three joint rotation from the modified dh model
def _rotation_03(theta1, theta2, theta3):
    c1 = math.cos(theta1)
    s1 = math.sin(theta1)
    c23 = math.cos(theta2 + theta3)
    s23 = math.sin(theta2 + theta3)

    return np.array([
        [c1 * c23, -c1 * s23, -s1],
        [s1 * c23, -s1 * s23,  c1],
        [-s23,      -c23,       0.0],
    ])


# solve the spherical wrist from r36
def _wrist_solutions(R36, reference, tol):
    s5 = math.hypot(R36[0, 2], R36[2, 2])
    c5 = float(np.clip(-R36[1, 2], -1.0, 1.0))

    if s5 > tol:
        theta5 = math.atan2(s5, c5)
        theta4 = math.atan2(R36[2, 2], R36[0, 2])
        theta6 = math.atan2(-R36[1, 1], R36[1, 0])

        return [
            [theta4, theta5, theta6],
            [theta4 + math.pi, -theta5, theta6 + math.pi],
        ]

    # resolve the wrist singularity using the reference fourth joint
    theta4 = reference[3]

    if c5 >= 0.0:
        theta5 = 0.0
        angle = math.atan2(R36[2, 0], R36[0, 0])
        theta6 = angle - theta4
    else:
        theta5 = math.pi
        angle = math.atan2(-R36[2, 0], R36[2, 1])
        theta6 = theta4 - angle

    return [[theta4, theta5, theta6]]


# solve the m1013 pieper inverse kinematics from craig's modified dh formulation
def solve(target, initial_q, d1, d2, a3, d4, d6, tol=1e-9, lock_branch=False):
    target = np.asarray(target, dtype=float)
    reference = np.asarray(initial_q, dtype=float)

    if target.shape != (4, 4):
        raise ValueError("pieper_ik requires a 4x4 target transformation matrix.")

    if reference.size != 6:
        raise ValueError("pieper_ik requires six reference joint angles.")

    R06 = target[:3, :3]
    p06 = target[:3, 3]

    # remove the final d6 offset to obtain the common wrist center
    wrist = p06 - d6 * R06[:, 2]
    x, y, z = wrist

    # eliminate theta1 using x^2 + y^2 = g1^2 + d2^2
    g1_squared = x * x + y * y - d2 * d2

    if g1_squared < -tol:
        return reference.tolist(), 0, False

    g1_abs = math.sqrt(max(0.0, g1_squared))
    g1_values = [g1_abs]

    if g1_abs > tol:
        g1_values.append(-g1_abs)

    solutions = []
    reference_g1 = a3 * math.sin(reference[1]) + d4 * math.sin(reference[1] + reference[2])

    for g1 in g1_values:
        # recover theta1 from the planar rotation of [g1, d2]
        theta1 = math.atan2(y, x) - math.atan2(d2, g1)
        z1 = z - d1

        # craig's a1 = 0 case reduces the theta3 equation to a quadratic
        c3 = (
            g1 * g1 + z1 * z1 - a3 * a3 - d4 * d4
        ) / (2.0 * a3 * d4)

        if c3 < -1.0 - tol or c3 > 1.0 + tol:
            continue

        c3 = float(np.clip(c3, -1.0, 1.0))
        s3_abs = math.sqrt(max(0.0, 1.0 - c3 * c3))
        s3_values = [s3_abs]

        if s3_abs > tol:
            s3_values.append(-s3_abs)

        for s3 in s3_values:
            theta3 = math.atan2(s3, c3)

            # recover theta2 from the two-link wrist-center geometry
            theta2 = (
                math.atan2(g1, z1)
                - math.atan2(d4 * s3, a3 + d4 * c3)
            )

            # isolate the spherical wrist orientation with r36 = r03^t r06
            R03 = _rotation_03(theta1, theta2, theta3)
            R36 = R03.T @ R06

            for wrist_angles in _wrist_solutions(R36, reference, tol):
                # retain the reference shoulder, elbow, and wrist assembly modes
                if lock_branch and (
                    g1 * reference_g1 <= 0.0
                    or s3 * math.sin(reference[2]) <= 0.0
                    or math.sin(wrist_angles[1]) * math.sin(reference[4]) <= 0.0
                ):
                    continue
                solution = [theta1, theta2, theta3] + wrist_angles

                # choose the equivalent six-angle solution nearest to the reference
                solution = [
                    _nearest_angle(angle, current)
                    for angle, current in zip(solution, reference)
                ]

                solutions.append(solution)

    if not solutions:
        return reference.tolist(), 0, False

    # select the closed-form branch nearest to the current robot configuration
    solution = min(
        solutions,
        key=lambda q: np.linalg.norm(np.asarray(q) - reference),
    )

    return solution, 0, True
