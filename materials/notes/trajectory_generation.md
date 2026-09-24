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

so we need to determine the theta_dot_B. Craig specifies three ways to do that

- User specifies the via-point velocity
- System chooses it heuristically
- System chooses velocities to make acceleration continous


### Heuristic Method

At each via point, look at the slop before and after it, if the slope changes sign, then the joint is changing direction, so craig chooses theta_dot=0 at that via point.

If both the slopes have the same signs, then the robot is continuing in the same direction, then simple heuristic is to choose the average of the two neighbouring slopes via-point velocity.

A more sophisticated choice is to require not only the velocity continuity but also the joint acceleration at the via point.

Craig shows that for many cubic segments, the resulting equations form a tridiagonal linear system, which can be solved efficiently to determine the required via-point velocities.

Conceptually,

Continous Position + Continous Velocity + Continous acceleration.


Suppose if we want more control, if we want to specify theta_dot_dot as well, we will have size constraints, which means we require six coefficients, which therefore corresponds to a quintic polynomial.

This is for the case, where position, velocity, acceleration are specified at both ends.

The six constraints 
    - initial and final : (position, velocity, acceleration)
Quintics are very common in robotics trajectory planning.


For smooth acceleration transitions, quintics are very attractive.

### Linear Trajectories with Parabolic Blends

Using simple linear interpolation would be problematic for different trajectory segments.
We combine Linear Segment + Parabolic Blends which is called LSPB Trajectory.

Splining the linear and parabolic sections so the complete path is continous in position and velocity.

### LSPB With Mutiple Via Points

Craig connects the points with straight joint-space segments. But at each via point, changing instantly from one segment velocity to another would cause a velocity discontinuity.

So place a parabolic blend around each via point.

linear -> blend -> linear -> blend -> linear. The users can specify the via points and the segment durations.

## Cartesian-Space Schemes

Let the end-effector follow a prescribed cartesian path.

Why do we require cartesian-space planning?
If we use joint-space interpolation, each joint may move smoothly, but the end-effector path in space is generally some curved shape determined by the robot kinematics.

So even if A-> is a straight line geometrically, joint-space interpolation does not gurantee the end-effector follows that straight line. 

Cartesian-space planning fixes that.

Instead of planning theta_i_t, we initially plan cartesian variables x(t), y(t), z(t).

A cartesian trajectory is built as a function of time, where x(t) represents the end-effector pose.

Craig describes this path in terms of the tool frame {T} relative to the base frame/ station frame {S}.

We use x(t) = [position orientation], and using IK, we convert the desired Cartesian Pose into joint angles.

So pipeline becomes
    x(t) -> inverse kinematics -> q(t).

### Why Cartesian schemes are computationally heavier
In joint-space planning, you can typically do inverse kinematics at the path points first.
Then interpolate directly in joint space.

But in Cartesian planning, the planner generates a new Cartesian pose at every path-update instant.
So at every update:

$$ x(t_k) $$

must be converted into

$$ q(t_k). $$

That means inverse kinematics may need to be solved repeatedly at the path-update rate.
Craig explicitly says this makes Cartesian schemes more computationally expensive to execute.


The most common cartesian path Craig discusses is straight line motion.

P_A = [x_A y_A z_A]
P_B = [x_B y_B z_B]

LERP can be written as P(t) = P_A + s(t)(P_B-P_A), where 0<s(t)<1 ;nwhere s(t) ==0 || s(t) ==1.

We still use linear segments with parabolic blends. We reuse the same idea linear interpolation + parabolic blends.

But orientation interpolation is tricky, and rotation matrices cannot be interpolated, but an orientation can be represented as rotation of angle about an unit axis k_cap.

K = theta * k_cap.
The full cartesian pose can be represented by six numbers that is
x = [P K].

Once both the orientation and the position are represented as 6 scalar quantities, we can easily apply interpolation machinery to all of them.

We do LSPB on the via points, and this gives us a smooth change in linear and angular velocity.

### Angle-axis representation is not unique.

The same physical orientation can be represented by multiple angle-axis values. Our primary goal is always to minimize, therefore we would like to choose the equivalent angle-axis representation of the next pose that produces the smallest rotation from the current one.

Always choose the shortest reasonable orientation change.

Always impose the same blend time for every Cartesian degree of freedom. So we choose a common blend time, and then compute the required acceleration for each component.


## Geometric Problems with Cartesian Paths

Very high joint velocities near a singularity. If a robot approaches a singular configuration, J becomes poorly conditioned or singular, then a modest cartesian velocity can require extremely large joint velocity.

Proposed remedy:- If desired end-effector velocity produces excessive joint rates, then scale it down to preserve the spatial path.

### Start and goal require different IK solution branches.

Is there one continous IK solution that connects the entire path?

And we cannot simply switch IK solutions halfway, because different IK solutions usually correspond to physically different robot postures, and the robot cannot normally jump instantaneously from one to the other.

And this would require discontinous joint motion.

The three problems side by side

| Problem    | What goes wrong?                                                                                              |
| ---------- | ------------------------------------------------------------------------------------------------------------- |
| **Type 1** | Some intermediate Cartesian point has **no IK solution**                                                      |
| **Type 2** | IK exists, but near a singularity the required **joint velocities become too large**                          |
| **Type 3** | Individual points have IK solutions, but there is **no single continuous IK branch** connecting start to goal |


## Path Generation at Run Time

This section elaborates on how the robot software takes the trajectory plan we already computed and turns it into actual desired values at every updated instant.


