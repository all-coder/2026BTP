# M1013 MDH Parameter Identification

The identified parameter vector is

$$
\mathbf{u} = \begin{bmatrix}d_1 & d_2 & a_3 & d_4 & d_6\end{bmatrix}^{T}
$$

The symbolic end-effector position is

$$
\left[\begin{matrix}a_{3} \sin{\left(\theta_{2} \right)} \cos{\left(\theta_{1} \right)} - d_{2} \sin{\left(\theta_{1} \right)} + d_{4} \sin{\left(\theta_{2} + \theta_{3} \right)} \cos{\left(\theta_{1} \right)} + d_{6} \left(- \left(\sin{\left(\theta_{1} \right)} \sin{\left(\theta_{4} \right)} - \cos{\left(\theta_{1} \right)} \cos{\left(\theta_{4} \right)} \cos{\left(\theta_{2} + \theta_{3} \right)}\right) \sin{\left(\theta_{5} \right)} + \sin{\left(\theta_{2} + \theta_{3} \right)} \cos{\left(\theta_{1} \right)} \cos{\left(\theta_{5} \right)}\right)\\a_{3} \sin{\left(\theta_{1} \right)} \sin{\left(\theta_{2} \right)} + d_{2} \cos{\left(\theta_{1} \right)} + d_{4} \sin{\left(\theta_{1} \right)} \sin{\left(\theta_{2} + \theta_{3} \right)} + d_{6} \left(\left(\sin{\left(\theta_{1} \right)} \cos{\left(\theta_{4} \right)} \cos{\left(\theta_{2} + \theta_{3} \right)} + \sin{\left(\theta_{4} \right)} \cos{\left(\theta_{1} \right)}\right) \sin{\left(\theta_{5} \right)} + \sin{\left(\theta_{1} \right)} \sin{\left(\theta_{2} + \theta_{3} \right)} \cos{\left(\theta_{5} \right)}\right)\\a_{3} \cos{\left(\theta_{2} \right)} + d_{1} + d_{4} \cos{\left(\theta_{2} + \theta_{3} \right)} - d_{6} \left(\sin{\left(\theta_{5} \right)} \sin{\left(\theta_{2} + \theta_{3} \right)} \cos{\left(\theta_{4} \right)} - \cos{\left(\theta_{5} \right)} \cos{\left(\theta_{2} + \theta_{3} \right)}\right)\end{matrix}\right]
$$

The linear model is

$$
\mathbf{p}=A(\mathbf{q})\mathbf{u}+\mathbf{c}(\mathbf{q})
$$

The symbolic coefficient matrix is

$$
\left[\begin{matrix}0 & - \sin{\left(\theta_{1} \right)} & \sin{\left(\theta_{2} \right)} \cos{\left(\theta_{1} \right)} & \sin{\left(\theta_{2} + \theta_{3} \right)} \cos{\left(\theta_{1} \right)} & - \left(\sin{\left(\theta_{1} \right)} \sin{\left(\theta_{4} \right)} - \cos{\left(\theta_{1} \right)} \cos{\left(\theta_{4} \right)} \cos{\left(\theta_{2} + \theta_{3} \right)}\right) \sin{\left(\theta_{5} \right)} + \sin{\left(\theta_{2} + \theta_{3} \right)} \cos{\left(\theta_{1} \right)} \cos{\left(\theta_{5} \right)}\\0 & \cos{\left(\theta_{1} \right)} & \sin{\left(\theta_{1} \right)} \sin{\left(\theta_{2} \right)} & \sin{\left(\theta_{1} \right)} \sin{\left(\theta_{2} + \theta_{3} \right)} & \left(\sin{\left(\theta_{1} \right)} \cos{\left(\theta_{4} \right)} \cos{\left(\theta_{2} + \theta_{3} \right)} + \sin{\left(\theta_{4} \right)} \cos{\left(\theta_{1} \right)}\right) \sin{\left(\theta_{5} \right)} + \sin{\left(\theta_{1} \right)} \sin{\left(\theta_{2} + \theta_{3} \right)} \cos{\left(\theta_{5} \right)}\\1 & 0 & \cos{\left(\theta_{2} \right)} & \cos{\left(\theta_{2} + \theta_{3} \right)} & - \sin{\left(\theta_{5} \right)} \sin{\left(\theta_{2} + \theta_{3} \right)} \cos{\left(\theta_{4} \right)} + \cos{\left(\theta_{5} \right)} \cos{\left(\theta_{2} + \theta_{3} \right)}\end{matrix}\right]
$$

The symbolic constant term is

$$
\left[\begin{matrix}0\\0\\0\end{matrix}\right]
$$

The numerical system below is solved as $A\mathbf{u}=\mathbf{b}$.

## Pose 1

Measured joint angles in radians:

$$
\begin{bmatrix}0.818364036372 & -0.765954490858 & 0.148995041269 & -1.05690630469 & 1.39002121832 & -0.839596753953\end{bmatrix}
$$

Measured end-effector position in metres:

$$
\begin{bmatrix}-0.440440668514 & -0.571175066191 & 1.10695123762\end{bmatrix}^{T}
$$

$x$ equation:

$$
0 d_1 - 0.730028762733 d_2 - 0.473761510188 a_3 - 0.395395928855 d_4 + 0.823835137406 d_6 = -0.440440668514
$$

$y$ equation:

$$
0 d_1 + 0.683416421798 d_2 - 0.506074361226 a_3 - 0.422363864146 d_4 - 0.373454445467 d_6 = -0.571175066191
$$

$z$ equation:

$$
1 d_1 + 0 d_2 + 0.720721008694 a_3 + 0.815641358508 d_4 + 0.4264122929 d_6 = 1.10695123762
$$

## Pose 2

Measured joint angles in radians:

$$
\begin{bmatrix}-0.446508850735 & -0.118480524854 & 0.477196555845 & 1.19072688709 & 0.919494449554 & -1.18597088086\end{bmatrix}
$$

Measured end-effector position in metres:

$$
\begin{bmatrix}0.200081521561 & 0.0456056194706 & 1.34949079256\end{bmatrix}^{T}
$$

$x$ equation:

$$
0 d_1 + 0.431819294553 d_2 - 0.106614865092 a_3 + 0.316653203987 d_4 + 0.7600568326 d_6 = 0.200081521561
$$

$y$ equation:

$$
0 d_1 + 0.901960141498 d_2 + 0.0510425613224 a_3 - 0.151599784594 d_4 + 0.454936819832 d_6 = 0.0456056194706
$$

$z$ equation:

$$
1 d_1 + 0 d_2 + 0.992989389407 a_3 + 0.936348361303 d_4 + 0.4640539852 d_6 = 1.34949079256
$$

## Pose 3

Measured joint angles in radians:

$$
\begin{bmatrix}-0.286545813543 & 0.658908531105 & -0.27432767987 & 0.287440702249 & 1.46818512947 & -0.470052825958\end{bmatrix}
$$

Measured end-effector position in metres:

$$
\begin{bmatrix}0.691896043861 & -0.132272254037 & 1.1289969998\end{bmatrix}^{T}
$$

$x$ equation:

$$
0 d_1 + 0.282640572766 d_2 + 0.587290113014 a_3 + 0.359873388236 d_4 + 0.964764087299 d_6 = 0.691896043861
$$

$y$ equation:

$$
0 d_1 + 0.95922588926 d_2 - 0.173047887657 a_3 - 0.106038443825 d_4 + 0.00972263876204 d_6 = -0.132272254037
$$

$z$ equation:

$$
1 d_1 + 0 d_2 + 0.790660958777 a_3 + 0.926955766404 d_4 - 0.262936734128 d_6 = 1.1289969998
$$

## Pose 4

Measured joint angles in radians:

$$
\begin{bmatrix}-0.965076915034 & 1.01361109511 & -0.00127228632967 & 0.224519859649 & -0.307540011759 & 0.970420880657\end{bmatrix}
$$

Measured end-effector position in metres:

$$
\begin{bmatrix}0.636071573517 & -0.872286363557 & 0.867841416657\end{bmatrix}^{T}
$$

$x$ equation:

$$
0 d_1 + 0.822092710697 d_2 + 0.483237153324 a_3 + 0.482853710245 d_4 + 0.315759621135 d_6 = 0.636071573517
$$

$y$ equation:

$$
0 d_1 + 0.569353646708 d_2 - 0.697748655133 a_3 - 0.697194999665 d_4 - 0.574299706767 d_6 = -0.872286363557
$$

$z$ equation:

$$
1 d_1 + 0 d_2 + 0.528799269958 a_3 + 0.529878690782 d_4 + 0.755298423452 d_6 = 0.867841416657
$$

## Pose 5

Measured joint angles in radians:

$$
\begin{bmatrix}-0.62996995691 & 1.18375752768 & 0.176279176571 & 0.188221856163 & -1.02430901321 & -0.693393404586\end{bmatrix}
$$

Measured end-effector position in metres:

$$
\begin{bmatrix}0.947029736158 & -0.67186844344 & 0.615807246536\end{bmatrix}^{T}
$$

$x$ equation:

$$
0 d_1 + 0.589120482033 d_2 + 0.748274764125 a_3 + 0.790165010967 d_4 + 0.174589256006 d_6 = 0.947029736158
$$

$y$ equation:

$$
0 d_1 + 0.808045207677 d_2 - 0.545543721498 a_3 - 0.576084589976 d_4 - 0.325123667283 d_6 = -0.67186844344
$$

$z$ equation:

$$
1 d_1 + 0 d_2 + 0.377447910722 a_3 + 0.209202773966 d_4 + 0.929415511308 d_6 = 0.615807246536
$$

