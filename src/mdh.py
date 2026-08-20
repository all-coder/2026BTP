import sympy as sp


class ModifiedDHLink:
    # create one modified dh link using alpha, a, theta, and d
    def __init__(self, alpha, a, theta, d):
        self.alpha = alpha
        self.a = a
        self.theta = theta
        self.d = d

    # build the rotation matrix about the x-axis
    def rotation_x(self):
        return sp.Matrix([
            [1, 0, 0, 0],
            [0, sp.cos(self.alpha), -sp.sin(self.alpha), 0],
            [0, sp.sin(self.alpha),  sp.cos(self.alpha), 0],
            [0, 0, 0, 1]
        ])

    # build the translation matrix along the x-axis
    def translation_x(self):
        return sp.Matrix([
            [1, 0, 0, self.a],
            [0, 1, 0, 0],
            [0, 0, 1, 0],
            [0, 0, 0, 1]
        ])

    # build the rotation matrix about the z-axis
    def rotation_z(self):
        return sp.Matrix([
            [sp.cos(self.theta), -sp.sin(self.theta), 0, 0],
            [sp.sin(self.theta),  sp.cos(self.theta), 0, 0],
            [0, 0, 1, 0],
            [0, 0, 0, 1]
        ])

    # build the translation matrix along the z-axis
    def translation_z(self):
        return sp.Matrix([
            [1, 0, 0, 0],
            [0, 1, 0, 0],
            [0, 0, 1, self.d],
            [0, 0, 0, 1]
        ])

    # combine the matrices using the modified dh convention
    def matrix(self):
        Rx = self.rotation_x()
        Tx = self.translation_x()
        Rz = self.rotation_z()
        Tz = self.translation_z()

        return sp.simplify(Rx * Tx * Rz * Tz)

# symbolic usage
# alpha, a, theta, d = sp.symbols('alpha a theta d',real=True)
# link = ModifiedDHLink(
#     alpha=alpha,
#     a=a,
#     theta=theta,
#     d=d
# )
# T = link.matrix()
# sp.pprint(T)
