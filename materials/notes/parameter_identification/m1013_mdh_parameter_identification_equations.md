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
\begin{bmatrix}-0.425455596922 & 1.18054455698 & 0.380339217922 & -0.135765946679 & -1.07817484179 & 0.341906174835\end{bmatrix}
$$

Measured end-effector position in metres:

$$
\begin{bmatrix}1.08229869502 & -0.420405355917 & 0.59107140556\end{bmatrix}^{T}
$$

$x$ equation:

$$
0 d_1 + 0.412735805379 d_2 + 0.842366931148 a_3 + 0.910806037196 d_4 + 0.472093279179 d_6 = 1.08229869502
$$

$y$ equation:

$$
0 d_1 + 0.91085078633 d_2 - 0.381703566567 a_3 - 0.412715528107 d_4 - 0.0829928533659 d_6 = -0.420405355917
$$

$z$ equation:

$$
1 d_1 + 0 d_2 + 0.380421267254 a_3 + 0.00991238956169 d_4 + 0.877633250307 d_6 = 0.59107140556
$$

## Pose 2

Measured joint angles in radians:

$$
\begin{bmatrix}0.963834816702 & -1.19839479366 & 0.969107010133 & 0.654866318623 & -0.833305035878 & -0.0273857869126\end{bmatrix}
$$

Measured end-effector position in metres:

$$
\begin{bmatrix}-0.435166603963 & -0.616582287019 & 1.02490880022\end{bmatrix}^{T}
$$

$x$ equation:

$$
0 d_1 - 0.821384883498 d_2 - 0.531278718513 a_3 - 0.129636961172 d_4 - 0.0429655587919 d_6 = -0.435166603963
$$

$y$ equation:

$$
0 d_1 + 0.570374327229 d_2 - 0.765084064059 a_3 - 0.18668764558 d_4 - 0.852224137241 d_6 = -0.616582287019
$$

$z$ equation:

$$
1 d_1 + 0 d_2 + 0.363853402042 a_3 + 0.973828517392 d_4 + 0.521409609292 d_6 = 1.02490880022
$$

## Pose 3

Measured joint angles in radians:

$$
\begin{bmatrix}-0.152804143931 & -0.905837226851 & -0.823713927528 & -0.390024735332 & -0.969992910669 & -1.01147796966\end{bmatrix}
$$

Measured end-effector position in metres:

$$
\begin{bmatrix}-1.0890665593 & 0.199045589951 & 0.367982453262\end{bmatrix}^{T}
$$

$x$ equation:

$$
0 d_1 + 0.152210197725 d_2 - 0.777772687881 a_3 - 0.975919564908 d_4 - 0.384749195947 d_6 = -1.0890665593
$$

$y$ equation:

$$
0 d_1 + 0.988348144992 d_2 + 0.119780600801 a_3 + 0.150296138756 d_4 + 0.376579945974 d_6 = 0.199045589951
$$

$z$ equation:

$$
1 d_1 + 0 d_2 + 0.617026947271 a_3 - 0.158088815243 d_4 - 0.842707304174 d_6 = 0.367982453262
$$

## Pose 4

Measured joint angles in radians:

$$
\begin{bmatrix}-0.958181724656 & -0.280657830689 & -0.00689856354232 & -0.0728310475823 & 0.891612817416 & -0.133305368924\end{bmatrix}
$$

Measured end-effector position in metres:

$$
\begin{bmatrix}-0.127583355511 & 0.230144686639 & 1.38382440004\end{bmatrix}^{T}
$$

$x$ equation:

$$
0 d_1 + 0.818147397451 d_2 - 0.15927035436 a_3 - 0.163078062694 d_4 + 0.279136814696 d_6 = -0.127583355511
$$

$y$ equation:

$$
0 d_1 + 0.575008553018 d_2 + 0.226616848092 a_3 + 0.232034622571 d_4 - 0.495633986912 d_6 = 0.230144686639
$$

$z$ equation:

$$
1 d_1 + 0 d_2 + 0.960873435153 a_3 + 0.958939768388 d_4 + 0.822453396673 d_6 = 1.38382440004
$$

## Pose 5

Measured joint angles in radians:

$$
\begin{bmatrix}-0.699497835858 & -0.0320737993137 & 1.14438601991 & -0.550123693608 & -0.292661330223 & -0.210862487144\end{bmatrix}
$$

Measured end-effector position in metres:

$$
\begin{bmatrix}0.466402254222 & -0.328332579706 & 1.10404903941\end{bmatrix}^{T}
$$

$x$ equation:

$$
0 d_1 + 0.643833529707 d_2 - 0.0245375601125 a_3 + 0.686142693188 d_4 + 0.670787463016 d_6 = 0.466402254222
$$

$y$ equation:

$$
0 d_1 + 0.765165593858 d_2 + 0.0206466470323 a_3 - 0.57734126519 d_4 - 0.367304850597 d_6 = -0.328332579706
$$

$z$ equation:

$$
1 d_1 + 0 d_2 + 0.999485679792 a_3 + 0.442589276976 d_4 + 0.644306857163 d_6 = 1.10404903941
$$

