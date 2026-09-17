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
\begin{bmatrix}1.43472490722 & -0.656585056212 & -0.803620377103 & 0.396246512139 & 0.312587567552 & 1.07379767022\end{bmatrix}
$$

Measured end-effector position in metres:

$$
\begin{bmatrix}-0.191864632525 & -1.02795183141 & 0.752723702674\end{bmatrix}^{T}
$$

$x$ equation:

$$
0 d_1 - 0.99075655979 d_2 - 0.0828040256201 a_3 - 0.134823214908 d_4 - 0.241636084832 d_6 = -0.191864632525
$$

$y$ equation:

$$
0 d_1 + 0.13565190464 d_2 - 0.604773163915 a_3 - 0.984704084594 d_4 - 0.889865087061 d_6 = -1.02795183141
$$

$z$ equation:

$$
1 d_1 + 0 d_2 + 0.792081380635 a_3 + 0.110365603816 d_4 + 0.386978202665 d_6 = 0.752723702674
$$

## Pose 2

Measured joint angles in radians:

$$
\begin{bmatrix}-0.320420223924 & -0.101500567606 & 0.0908723910381 & -0.477762610734 & -1.1251292347 & -0.940313578217\end{bmatrix}
$$

Measured end-effector position in metres:

$$
\begin{bmatrix}-0.314079587095 & 0.0985292293544 & 1.36314428425\end{bmatrix}^{T}
$$

$x$ equation:

$$
0 d_1 + 0.314965424262 d_2 - 0.0961691809951 a_3 - 0.0100870459106 d_4 - 0.634135061859 d_6 = -0.314079587095
$$

$y$ equation:

$$
0 d_1 + 0.94910314588 d_2 + 0.0319143045985 a_3 + 0.00334744512078 d_4 + 0.647572379918 d_6 = 0.0985292293544
$$

$z$ equation:

$$
1 d_1 + 0 d_2 + 0.994853238316 a_3 + 0.999943521463 d_4 + 0.422519509713 d_6 = 1.36314428425
$$

## Pose 3

Measured joint angles in radians:

$$
\begin{bmatrix}0.595853731503 & -0.686583501942 & -0.986810440058 & 1.33822792828 & -0.784217650665 & 0.29800975664\end{bmatrix}
$$

Measured end-effector position in metres:

$$
\begin{bmatrix}-0.827240016407 & -0.619378743128 & 0.546532577522\end{bmatrix}^{T}
$$

$x$ equation:

$$
0 d_1 - 0.56121556661 d_2 - 0.524658574101 a_3 - 0.82331735544 d_4 - 0.183362271023 d_6 = -0.827240016407
$$

$y$ equation:

$$
0 d_1 + 0.827669673115 d_2 - 0.355753712508 a_3 - 0.558264403229 d_4 - 0.954683776525 d_6 = -0.619378743128
$$

$z$ equation:

$$
1 d_1 + 0 d_2 + 0.773416237649 a_3 - 0.102417714871 d_4 - 0.234429444407 d_6 = 0.546532577522
$$

## Pose 4

Measured joint angles in radians:

$$
\begin{bmatrix}-0.891226459321 & -0.768933303116 & -0.730384712128 & -0.879445766502 & -0.463581743983 & 1.27128284953\end{bmatrix}
$$

Measured end-effector position in metres:

$$
\begin{bmatrix}-0.724427201573 & 0.825338084624 & 0.597576312992\end{bmatrix}^{T}
$$

$x$ equation:

$$
0 d_1 + 0.777843111143 d_2 - 0.437010594441 a_3 - 0.626853745883 d_4 - 0.305536846041 d_6 = -0.724427201573
$$

$y$ equation:

$$
0 d_1 + 0.628458506543 d_2 + 0.540888024974 a_3 + 0.775856898829 d_4 + 0.926300252236 d_6 = 0.825338084624
$$

$z$ equation:

$$
1 d_1 + 0 d_2 + 0.718652826325 a_3 + 0.0714174615403 d_4 - 0.220488272746 d_6 = 0.597576312992
$$

## Pose 5

Measured joint angles in radians:

$$
\begin{bmatrix}0.796399881598 & 0.435593219217 & -0.333758433217 & 0.29247334434 & -0.841262960689 & -0.120518142693\end{bmatrix}
$$

Measured end-effector position in metres:

$$
\begin{bmatrix}0.162197294894 & 0.178230820567 & 1.35972498008\end{bmatrix}^{T}
$$

$x$ equation:

$$
0 d_1 - 0.714843220904 d_2 + 0.295062013821 a_3 + 0.0710884961782 d_4 - 0.295552609822 d_6 = 0.162197294894
$$

$y$ equation:

$$
0 d_1 + 0.699284755681 d_2 + 0.301626881772 a_3 + 0.0726701521297 d_4 - 0.609498794139 d_6 = 0.178230820567
$$

$z$ equation:

$$
1 d_1 + 0 d_2 + 0.906619893998 a_3 + 0.994819317615 d_4 + 0.735635694329 d_6 = 1.35972498008
$$

