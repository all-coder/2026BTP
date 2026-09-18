import numpy as np


# compute the numerical position Jacobian
def _jacobian(task, q, difference, step=1e-6):
    q = np.asarray(q, dtype=float)
    J = np.zeros((3, len(q)))

    for i in range(len(q)):
        dq = np.zeros(len(q))
        dq[i] = step
        J[:, i] = difference(task(q + dq), task(q - dq)) / (2.0 * step)

    return J


# solve position-only IK with the Jacobian pseudoinverse method
def solve(task, target, initial_q, difference, tol=1e-5, max_iter=20):
    target = np.asarray(target, dtype=float)

    if target.size != 3:
        raise ValueError("jacobian_ik supports position-only targets [x, y, z].")

    q = np.asarray(initial_q, dtype=float)

    for iteration in range(max_iter + 1):
        current = task(q)
        error = difference(target, current)

        if np.linalg.norm(error) <= tol:
            return q.tolist(), iteration, True

        J = _jacobian(task, q, difference)
        J_pseudo = J.T @ np.linalg.pinv(J @ J.T)
        q = q + J_pseudo @ error

    return q.tolist(), max_iter, False
