import sympy as sp
from utils.config import CONFIG
from utils.mdh import MDHLink as MDL

# joint angle inputs
theta1, theta2, theta3, theta4, theta5, theta6 = sp.symbols(
    "theta1 theta2 theta3 theta4 theta5 theta6", real=True
)

# identifiable geometric constants to be solved for
d1, d2, a3, d4, d6 = sp.symbols(
    "d1 d2 a3 d4 d6", real=True
)

unknowns = [d1, d2, a3, d4, d6]
parameter_names = [r"d_1", r"d_2", r"a_3", r"d_4", r"d_6"]

# [alpha_i, a_i, dtheta_i, d_i]
parameters = {str(parameter): parameter for parameter in unknowns}
dh_table = [
    [sp.sympify(alpha), parameters.get(a, a),
     theta + sp.sympify(offset), parameters.get(d, d)]
    for theta, (alpha, a, offset, d) in zip(
        [theta1, theta2, theta3, theta4, theta5, theta6],
        CONFIG["mdh"]["table"],
    )
]

# build each transformation matrix for each link
links = [
    MDL(alpha=alpha, a=a, theta=theta, d=d)
    for alpha, a, theta, d in dh_table
]

# compute forward kinematics
T = sp.eye(4)

for link in links:
    T = T * link.matrix()

T = sp.simplify(T)

# write the simplified transformation matrix as latex
output_path = r"/home/niranjanm/main/btp/2026BTP/materials/m1013_mdh.md"

with open(output_path, "w") as f:
    f.write("$$\n")
    f.write(sp.latex(T))
    f.write("\n$$\n")
