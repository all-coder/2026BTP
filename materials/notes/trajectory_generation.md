# Trajectory Generation

## Introduction
Trajectory = time history of position, velocity and acceleration for every single DOF.

So for one revolute joint, a trajectory means knowing theta_t, theta_dot_t, theta_dot_dot_t.

Suppose the robot is currently at configuration A, and we want it to reach configuration B we don't want to manually give the controller thousands of values.

The robot system should work out the
    - path shape
    - motion duration
    - velocity profile

Planning vs generation?

Planning - decies what the trajectory should look like
Generation - while the robot is actually running, repeatedley evaluate the planned trajectory.

At time t, calculate theta_t, theta_dot_t, theta_dot_dot_t, and then at a short time later, calculate them again.

The rate at which these trajectory points are computed -> path-updated rate.

So our ultimate goal is -> Give the robot a simple motion request and generate smooth q, q_dot and q_dot_dot over time.

## General Considerations in Path Description and Generation

How should we describe the desired motion in the first place?

Describe the motion of the robot's tool frame {T} relative to the stationary frame {S}.
This is done as to separate the task description from the particular robot geometry.

At a minimum, reqwuire the initial configuration and the desired final configuration, and these usually refers to the initial and the final tool frames relative to the station frame (base frame).


Craig's intermediate points are actually frames ; as they comprise of both cartesian coordinates and orientation.

There are two constraints -> spatial vs temporal constraints.

Spatial - Where should the robot go?
Temporal - When/how fast should it get here?

geometric path + timing information = trajectory.

Smoothness is also another important factor. Robot's motion to look like this

move -> instantaneously change speed -> move.

And for the robot to possess smooth function, we define a smooth function, and it has to be C^1 / C^2 continuity.


This naturally leads to polynomial trajectories. Although there are many possibly smooth functions that could connect the path points.

We deliberately choose simple ones -> Cubic Polynomial Trajectory. 

And since there are four coefficients, and to solve for those four coefficients, we impose four boundary or initial conditions and solve for them.

So the goal remains
(Start + Goal + Via Points + Timing) -> Choose smooth interpolation -> (q_t, q_dot_t, q_dot_dot_t) -> controller.

## Joint Space Schemes

Central Idea : Plan the motion directly in terms of the joint variables, rather than in the Cartesian Space.

Cartesian Path Points ->IK -> Joint-Angle Path Points.
And then for each joint independently,  theta_i_t is constructed as a smooth function of time, all joints use the same segment duration so they arrive at each via point simultaneously.


At starting tool pose, we get the joint angles and as well as at the end of the desired final tool pose.

Instead of planning a curve for the end-effector in Cartesian space, we INDEPENDENTLY plan for

theta_1_t, theta_2_t, theta_3_t.
If all three finish at the same time t_f, the robot reaches the desired final pose.

### Cubic Polynomial Trajectories
Suppose one joint must move from 
theta(initial)  = theta_naught -> theta(tf)= theta_tf

The simplest choice is a cubic function and it contains exactly four unknowns, this is the first basic joint-space interpolation scheme.

$$
\dot{\theta}(t) = a_1 + 2a_2 t + 3a_3 t^2
$$

$$
\ddot{\theta}(t) = 2a_2 + 6a_3 t
$$

$$
\theta(t) \rightarrow \text{cubic}
$$

$$
\dot{\theta}(t) \rightarrow \text{quadratic / parabola}
$$

$$
\ddot{\theta}(t) \rightarrow \text{linear}
$$

We then apply the boundary conditions, to derive the full trajectory equation.

Note :- We build the a separate cubic polynomial for each joint. Each path point is converted by inverse kinematics into a set of desired joint angles, and then a smooth function is found for each of the n joints.

These joints share the same segment duration, so they reach the goal point at the same time.

Now what if the endpoint velocities aren't zero and suppose we don't want the joint to stop at the end of the segment?

Cubic Polynomials are still sufficients, we still impose the four (updated) constraints and solve for the coefficients for the cubic polynomial.

The general cubic connects any desired start/end positions and velocities. This is quite important for multi-segment trajectories.


Suppose the robot muse move from A->B->C, where A is the start, B is via point, and C is the final point.

The easy case is when the robot is allowed to stop at B, then we can simply impose theta_dot_B = 0.

We simply create one cubic polynoimal for A->B and another cubic polynomial for B->C.

But what if we want the robot to pass through B without stopping?



