import sympy as sp
from mdh import ModifiedDHLink as MDL

# joint angle inputs
theta1, theta2, theta3, theta4, theta5, theta6 = sp.symbols(
    "theta1 theta2 theta3 theta4 theta5 theta6", real=True
)

# identifiable geometric constants to be solved for
d1, delta23, a3, d4, d5, d6 = sp.symbols(
    "d1 delta23 a3 d4 d5 d6", real=True
)

# delta23 represents d3 - d2; use d2 = 0 and d3 = delta23
unknowns = [d1, delta23, a3, d4, d5, d6]
parameter_names = [r"d_1", r"\Delta_{23}", r"a_3", r"d_4", r"d_5", r"d_6"]

# [alpha_i, a_i, theta_i, d_i]
dh_table = [
    [0,         0,  theta1,             d1],
    [sp.pi/2,   0,  sp.pi/2 - theta2,   0],
    [-sp.pi,    a3, sp.pi/2 + theta3,   delta23],
    [sp.pi/2,   0,  theta4,             d4],
    [sp.pi/2,   0, -theta5,             d5],
    [-sp.pi/2,  0,  theta6,             d6],
]

# building each transformation matrix for each link
links = [
    MDL(alpha=alpha, a=a, theta=theta, d=d)
    for alpha, a, theta, d in dh_table
]

# forward kinematics
T = sp.eye(4)

for link in links:
    T = T * link.matrix()

T = sp.simplify(T)

# end effector position
position = sp.Matrix(T[:3, 3])

# linear system p = A(q)u + c(q)
parameters = sp.Matrix(unknowns)
A = sp.simplify(position.jacobian(parameters))
c = sp.simplify(position - A * parameters)

if sp.simplify(position - A * parameters - c) != sp.zeros(3, 1):
    raise RuntimeError("position model is not linear in the selected parameters")

joints = (theta1, theta2, theta3, theta4, theta5, theta6)
A_func = sp.lambdify(joints, A, modules="numpy")
c_func = sp.lambdify(joints, c, modules="numpy")