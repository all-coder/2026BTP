# Jacobians Velocities and Static Forces

Inverse kinematics allows us to calculate the joint angles for where we want to go.

This chapter asks a much practical question ; how does the robot move right now?
If joint 1 rotates at 2 rad/s and joint 2 at 1 rad/s, how fast and in what direction is the end-effector moving?

This relationship is described via a Jacobian

V = J(theta)*theta_dot
where theta_dot contains the joint velocities and V contains the Cartesian linear/angular velocity of the end-effector.

Craig introduces this jacobian precisely as the mapping between the joint-space velocities and the Cartesian-space velocities

Joint Space -> theta, theta_dot , tau

Cartesian/Task Space -> x, V, F

V = J * theta_dot
tau = J_transpose * F

We also discuss when J stops behaving nicely and approaches singularity

A rigid body's motion has two components
 - linear velocity v
 - angular velocity w

They are normally stacked into a six-dimensional velocity
    V = [v, w]^T

These are sometimes called a spaial velocity or twist, depending on convention

The key rigid-body formula is 
v_p = v_o + w x r_op

"The velocity of some point P on a rigid body equals the velocity of another point O, plus the velocity caused by the body's rotation".


## Introduction

Knowing only the position of the end-effector isn't enough, we want to know things such as 
    - how fast the hand is moving?
    - in what direction?
    - how fast the hand is rotating?

We are also introduced the topic of static forces. The end-effector might be applying a force.

Therefore we are looking at a completely different question --
    "What torques must the individual robot joints must generate in order for the hand to apply that force?"

end-effector force <-> joint torques

The Jacobian is simply the mapping from velocities in the joint space to velocities in Cartesian Space.


Since this is a .md file, iI will be maintaining some conventions

B_Q - refers to point Q with respect to coordinate frame B.
B_V_Q - refers to velocity of point Q with respect to B.

A_(B_V_Q) - Velocity of Q relative to B, expressed in coordinates of A.

These are two completely different questions 
    - Relative to which frame was velocity was measured?
    - In which frame are its coordinates expressed?


A_R_B - converts a vector represented in B into a representation in A.

A_(B_V_Q) = (A_R_B) * B_V_Q.

Its not changing the physical velocity , just changing the coordinate description.

### Special Notation

Velocity of the origin of a moving coordinate frame, suppose a frame {C} is attached to something moving.

The shortcut therefore is -> v_c = U_V_corg
CORG - origin of frame C
U - understood as universal / reference frame


## Angular Velocity

A_omega_B -> Angular Velocity of Frame B relative to A.

Angular velocity concerns an entire body/frame, whereas linear velocity is normally associated with a point.

A_omega_B -> Gives the instantaneous axis about B which is rotating relative to A, and and its magnitude gives the speed of rotation.

Angular velocity has also has the same two-frame issue.

C_(A_omega_B) - express angular velocit of B relative to A in terms of C.

a_omega_c -> angular velocity of C relative to the universe, but expressed in frame A.


## Linear and Rotational Velocity of Rigid Bodies.
{A} -> reference frame
{B} -> attached to a moving body
Q -> some point associated with that body.

A_V_Q -> velocity of point Q, observed in frame A, expressed in A.

A_R_B = constant (when a frame is only translating, not rotating).

Position of Q
 - position of B + position of Q relative to B
 - A_V_Q = A_V_BORG + (A_R_B) * (B_V_Q) (absolute velocity = frame velocity +     relative velocity).


Now consider a case where, 
O_A = O_B (these origins are coinciding), and there is no translational motion of one origin relative to the other.

but frame B rotates relative to A, and the angular velocity is  A_omega_B.
now attach point Q rigidly to frame B.

B_V_Q = 0 (because Q is fixed in B) (it says for an observer sitting inside frame B, point Q isn't moving).

But does not mean Q has zero velocity as seen from A, because the entire frame B is rotating.


V = omega * Q

If a point is attached to a rotating rigid body, its linear velocity is determined by the body's angular velocity crossed with the point's position from the rotation origin.

A_V_Q = (A_R_B) * (B_V_Q) + (A_omega_B) x (A_R_B * B_Q) ; for rotation

Finally, for a generalized equation for both translation and rotation.

A_V_Q = A_V_BORG + (A_R_B * B_V_Q) + (A_omega_B x (A_R_B * B_Q))
general result for the velocity of a vector in a moving frame as viewed from a stationary frame.

In robotics Q (if we pick a point on the robot link) is rigidly attached to B, therfroce B_V_Q = 0.


## Motion of the Links of a Robot

Every robot link has a linear velocity and an angular velocity

When we ask -> How fast is link i moving ? - we are fundamentally mean its motion relative to the robot base.

A link requires two velocity vectors and its motion is defined by v_i and w_i.

Craig defines v_i as the linear velocity of the origin frame {i}.

v_i = velocity of O_i ; this is actually refers to "linear velocity of the origin of coordinate frame attached to link i"

Angular Velocity - w_i ; this is actually the angular velocity of the entire frame/link i.

i_v_i => linear velocity of frame i's origin, expressed in frame i.
i_w_i => angular velocity of link i, expressed in frame i.

Since we already know the MDH table, we can recursively calculate the velocity from one link to the next -> this is known as velocity propagation.

link 2 motion <= motion inherited from link 1 + motion added by joint 2


## Velocity Propagation (from Link to Link)

The idea is simple -> Start at the base and compute each link's velocity from the previous link.

{0} -> {1} -> {2} -> ... -> {N}.

The link i+1's velocity equal the velocity inherited from link i, and plus whatever the motion joint i+1 adds.

For revolute joint,

For angular velocity
i+1_w_i+1 = i+1_R_i * i_w_i + theta_(i+1)_dot * Z_(i+1)_cap.
            (inherited rotation)  (joint rotation)

For linear velocity,
i_v_i+1 = i_v_i + i_w_i x i_P_i+1 (for frame i)
i+1_v_i+1 = i+1_R_i (i_v_i+1)

## Jacobians

Jacobian is a multidimensional form of the derivative

V = J(theta) * theta_dot (end-effector cartesian velocity & joint velocity mapping)


[v w] = J(theta)[theta_1_dot theta_2_dot theta_3_dot theta_4_dot theta_5_dot theta_6_dot ]



A_J = [[A_R_B 0],[0 A_R_B]] *  B_J
 

## Singularities

Can we invert the jacobian? The reason is to find out the exact the joint velocities required to command the required end-effector cartesian velocity.

Two types of singularities
- Workspace-boundary singularity (arm fully stretched out or arm completely folded back on itself)
- Workspace-interior singularity (two rotational joints suddenly produce essentially the same end-effector action).

The dangerous part about the singularity is that, as the jacobian approaches singularity, the joint speeds becomes quite large.

Positions may be reachable, while certain instantaneous velocity directions are unavailable


## Static Forces in Manipulators

We will be discussing about how forces and moments propagate through the robot.

What forces must the joint generate so that the whole manipulator remains in static equilibrium?

For each link, we define two quanitites, force exerted on link i by link i-1.
and torque (n_i) the moment/torque exerted on the link i by link i-1.

The force entering on side of the lnk must balance the force transmitted through the other side.

i_n_i = i_n_i+1 + i_P_i+1 x i_f_i+1

The upstream joint must resist, whatever moment is already transmitted from the next link, plus the additional moment created because the force acts some distance away.


Force propagation goes backward, this is a major pattern to remember, velocity is propagated from base -> hand.

For forces, craig does the opposite, hand->base

So craig rotates the force from frame i+1 into frame i

i_f_i = i_R_i+1 * i+1_f_i+1 (force)

i_n_i = i_R_i+1 * i+1_n_i+1 + i_P_i+1 x i_f_i


The important thing to note is that, the transmitted moment vector n_i may have components in several directions, but the actuator only needs to generate torque about the joint axis and in craig's convention, this axis is Z_i.

Thereforce we take the component of n_i along Z_i.

Note :: joint torque = component of transmitted moment along the joint axis.
The reason is, any forces or moments trying to bend it sideaways are resisted mechanically by the joint structure and bearings.

But the actuator must specifically oppose the moment that tries to rotate the joint about its allowed axis.

## Jacobians in the Force Domain

If a cartesian force acts on the robot hand, what joint torques correspond to it?

tau = J_transpose * F.



## Cartesians Transformation of Velocities and Static Forces

V = [v w] (6x1)

F = [F N] (6x1)

b_V = b_T_a * a_V (takes the description of a body's velocity in frame A and gives it description with respect to frame B).

This transformation matrix contains both the rotation between frames and position offfset between their origins.

a_F = a_T_b * b_F (this is the force-moment transformation)



