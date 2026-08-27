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
\begin{bmatrix}-0.754238579432 & 1.05926326883 & 1.3322552569 & 0.506916401635 & 0.765629585205 & 0.629190116764\end{bmatrix}
$$

Measured end-effector position in metres:

$$
\begin{bmatrix}0.72725560351 & -0.580416658894 & -0.0668711049023\end{bmatrix}^{T}
$$

$x$ equation:

$$
0 d_1 + 0.684733949127 d_2 + 0.635504018042 a_3 + 0.496813169277 d_4 + 0.265500513906 d_6 = 0.72725560351
$$

$y$ equation:

$$
0 d_1 + 0.728793124908 d_2 - 0.597084633606 a_3 - 0.466778337708 d_4 + 0.212184576786 d_6 = -0.580416658894
$$

$z$ equation:

$$
1 d_1 + 0 d_2 + 0.489514640603 a_3 - 0.731638338443 d_4 - 0.940471787184 d_6 = -0.0668711049023
$$

## Pose 2

Measured joint angles in radians:

$$
\begin{bmatrix}-0.980548016755 & -1.15372865533 & 0.994427213934 & -0.209379755562 & -0.0924242649395 & -0.464106553165\end{bmatrix}
$$

Measured end-effector position in metres:

$$
\begin{bmatrix}-0.350543732629 & 0.590009971176 & 1.07282266603\end{bmatrix}^{T}
$$

$x$ equation:

$$
0 d_1 + 0.830802503457 d_2 - 0.5088587745 a_3 - 0.0882874594012 d_4 - 0.121582147502 d_6 = -0.350543732629
$$

$y$ equation:

$$
0 d_1 + 0.556567336672 d_2 + 0.759586694915 a_3 + 0.131788981245 d_4 + 0.215956073871 d_6 = 0.590009971176
$$

$z$ equation:

$$
1 d_1 + 0 d_2 + 0.405081227067 a_3 + 0.987338335595 d_4 + 0.968803775574 d_6 = 1.07282266603
$$

## Pose 3

Measured joint angles in radians:

$$
\begin{bmatrix}1.2359349787 & -0.208901601633 & 0.670373106703 & -0.598670823304 & -0.871295095407 & 0.740421433907\end{bmatrix}
$$

Measured end-effector position in metres:

$$
\begin{bmatrix}-0.0535897196939 & 0.110421583494 & 1.36330996361\end{bmatrix}^{T}
$$

$x$ equation:

$$
0 d_1 - 0.944455885027 d_2 - 0.0681548042952 a_3 + 0.146331483152 d_4 - 0.499039859735 d_6 = -0.0535897196939
$$

$y$ equation:

$$
0 d_1 + 0.328638222423 d_2 - 0.195866462321 a_3 + 0.420534256205 d_4 - 0.122070864384 d_6 = 0.110421583494
$$

$z$ equation:

$$
1 d_1 + 0 d_2 + 0.978259296705 a_3 + 0.895398255748 d_4 + 0.857938181027 d_6 = 1.36330996361
$$

## Pose 4

Measured joint angles in radians:

$$
\begin{bmatrix}1.13396693478 & -1.21617179341 & -0.838693609448 & -0.978748319069 & 0.474967490012 & -0.836848038813\end{bmatrix}
$$

Measured end-effector position in metres:

$$
\begin{bmatrix}-0.491561375032 & -1.07925961264 & 0.0850445672397\end{bmatrix}^{T}
$$

$x$ equation:

$$
0 d_1 - 0.906097600406 d_2 - 0.396744082309 a_3 - 0.374461746411 d_4 - 0.0394176815349 d_6 = -0.491561375032
$$

$y$ equation:

$$
0 d_1 + 0.423068716095 d_2 - 0.849717427169 a_3 - 0.801994751583 d_4 - 0.981380749207 d_6 = -1.07925961264
$$

$z$ equation:

$$
1 d_1 + 0 d_2 + 0.347238285789 a_3 - 0.46538459247 d_4 - 0.187984231967 d_6 = 0.0850445672397
$$

## Pose 5

Measured joint angles in radians:

$$
\begin{bmatrix}-0.379787311075 & -1.1399213635 & -0.319216974454 & -0.0900009131832 & 0.271768714958 & -0.721538489935\end{bmatrix}
$$

Measured end-effector position in metres:

$$
\begin{bmatrix}-1.13150867633 & 0.486013805708 & 0.519014256101\end{bmatrix}^{T}
$$

$x$ equation:

$$
0 d_1 + 0.370722944342 d_2 - 0.843856957322 a_3 - 0.922959960029 d_4 - 0.870362532555 d_6 = -1.13150867633
$$

$y$ equation:

$$
0 d_1 + 0.928743505247 d_2 + 0.336839110104 a_3 + 0.36841434902 d_4 + 0.321441288904 d_6 = 0.486013805708
$$

$z$ equation:

$$
1 d_1 + 0 d_2 + 0.417665954423 a_3 + 0.111426117313 d_4 + 0.37302085694 d_6 = 0.519014256101
$$

