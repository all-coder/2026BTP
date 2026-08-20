# ROS 2 Joint Control Setup — Work Completed So Far

## 1. System Architecture

The working control chain is:

```text
RViz / MoveIt
    ↓
dsr_moveit_controller
    ↓
robot / ros2_control
    ↓
joint_state_broadcaster
    ↓
/joint_states
    ↓
robot_state_publisher
    ↓
/tf
    ↓
RViz
```

The key idea is that **commands travel toward the robot**, while **joint states travel back from the robot**.

---

## 2. Nodes We Identified

The active ROS 2 nodes included:

```text
/controller_manager
/dsr_controller2
/dsr_moveit_controller
/joint_state_broadcaster
/m1013
/robot_state_publisher
/virtual_node
```

These are not all controllers.

Important nodes:

- `controller_manager` manages ros2_control controllers.
- `robot_state_publisher` converts joint positions and the URDF into TF transforms.
- `joint_state_broadcaster` publishes the robot's actual joint state.
- `dsr_moveit_controller` accepts joint trajectories.
- `dsr_controller2` exposes Doosan-specific robot control interfaces.

---

## 3. Active Controllers

Running:

```bash
ros2 control list_controllers
```

showed:

```text
dsr_moveit_controller
    joint_trajectory_controller/JointTrajectoryController
    active

dsr_controller2
    dsr_controller2/RobotController
    active

joint_state_broadcaster
    joint_state_broadcaster/JointStateBroadcaster
    active
```

### `dsr_moveit_controller`

This is the main controller used for joint-space motion.

It accepts desired joint positions and executes a trajectory toward them.

### `joint_state_broadcaster`

This does not command motion.

It publishes the actual robot state to:

```text
/joint_states
```

### `dsr_controller2`

This is the Doosan-specific controller and exposes lower-level interfaces such as servo, speed and torque streams.

For the current work, we are using `dsr_moveit_controller` instead of directly calling these lower-level interfaces.

---

## 4. Joint-State Feedback

We verified:

```bash
ros2 topic echo /joint_states
```

The message contains:

```text
joint_1
joint_2
joint_3
joint_4
joint_5
joint_6
```

with current:

```text
position
velocity
effort
```

When a motion was executed from RViz, the position values changed.

This confirmed that the robot/controller feedback path is working.

The `.nan` values in `effort` simply mean effort/torque feedback is not currently being provided through this message.

---

## 5. RViz and MoveIt

Moving a target in RViz alone does not necessarily change `/joint_states`.

The important distinction is:

```text
change goal in RViz
    ↓
planning target only

Plan & Execute
    ↓
controller receives trajectory
    ↓
robot moves
    ↓
/joint_states changes
```

Using MoveIt's random valid state and executing it confirmed that the complete motion chain worked.

---

## 6. Trajectory Interfaces

We found the action:

```text
/dsr_moveit_controller/follow_joint_trajectory
```

with:

```bash
ros2 action info /dsr_moveit_controller/follow_joint_trajectory
```

showing:

```text
client: /moveit_simple_controller_manager
server: /dsr_moveit_controller
```

This means MoveIt sends trajectory goals to the controller.

We also found the trajectory topic:

```text
/dsr_moveit_controller/joint_trajectory
```

with type:

```text
trajectory_msgs/msg/JointTrajectory
```

This is the topic used by the Python publisher we created.

---

## 7. Topics vs Actions

A topic is primarily message-based communication:

```text
publisher
    ↓
topic
    ↓
subscriber
```

An action is used for longer-running commands and provides execution status:

```text
send goal
    ↓
goal accepted
    ↓
execution
    ↓
success / failure
```

We first tested motion through the `FollowJointTrajectory` action because it returned explicit confirmation:

```text
Goal successfully reached!
```

After that, we used the trajectory topic for the simpler publisher node.

---

## 8. How We Know What to Publish or Subscribe To

In ROS 2, we normally do not publish directly to a node.

We communicate through topics, services or actions.

Useful commands:

```bash
ros2 topic list
```

Shows available topics.

```bash
ros2 topic type <topic>
```

Shows the required message type.

```bash
ros2 topic info <topic> --verbose
```

Shows publishers, subscribers and QoS information.

```bash
ros2 node info <node>
```

Shows what a node publishes, subscribes to, and what services/actions it exposes.

### Example

To read robot state:

```text
/joint_states
```

So a program would **subscribe** to it.

To send a trajectory:

```text
/dsr_moveit_controller/joint_trajectory
```

So a program can **publish** a `JointTrajectory` message to it.

---

## 9. Joint Units

For these ROS trajectory interfaces, revolute joint positions are in:

```text
radians
```

Examples:

```text
0.1 rad ≈ 5.7°
0.5 rad ≈ 28.6°
1.0 rad ≈ 57.3°
```

The Doosan native API may use degrees in some places, but the ROS trajectory controller interface used here works in radians.

---

## 10. Absolute Joint Positions

The commands sent so far are **absolute joint targets**, not increments.

Example:

```text
current joint_1 = 0.2 rad
command joint_1 = 0.5 rad
```

means:

```text
move joint_1 to 0.5 rad
```

It does not mean:

```text
0.2 + 0.5
```

For incremental motion, the correct logic is:

```text
read current joint state
    ↓
add desired increment
    ↓
send new absolute target
```

---

## 11. Successful Direct Motion Test

We sent a target such as:

```text
joint_1 = 0.1 rad
```

through:

```text
/dsr_moveit_controller/follow_joint_trajectory
```

The controller returned:

```text
SUCCEEDED
```

Then `/joint_states` reported approximately:

```text
joint_1 = 0.0999985 rad
```

This confirmed that:

```text
commanded target
    ↓
controller
    ↓
robot motion
    ↓
joint-state feedback
```

is working correctly.

---

## 12. Python Joint Publisher

We created:

```text
joint_angle_publisher.py
```

Its main exposed function is:

```python
move_robot(joint_angles, duration)
```

Example:

```python
node.move_robot(
    [0.3, -0.5, 0.6, 0.2, -0.3, 0.4],
    5.0
)
```

The six values are:

```text
[joint_1, joint_2, joint_3, joint_4, joint_5, joint_6]
```

and are absolute angles in radians.

The node publishes:

```text
trajectory_msgs/msg/JointTrajectory
```

to:

```text
/dsr_moveit_controller/joint_trajectory
```

Current command path:

```text
joint_angle_publisher.py
    ↓
/dsr_moveit_controller/joint_trajectory
    ↓
dsr_moveit_controller
    ↓
robot
```

---

## 13. Current Status

The following have now been verified:

- ros2_control controllers are active.
- RViz and MoveIt can execute robot motion.
- `/joint_states` reports actual joint positions.
- Joint order is `joint_1` through `joint_6`.
- Joint trajectory positions are in radians.
- `FollowJointTrajectory` works correctly.
- Direct multi-joint commands execute successfully.
- Actual feedback matches commanded positions.
- The correct trajectory topic and message type were identified.
- A reusable Python `move_robot()` function was created.

The basic joint-space control pipeline is therefore working.

The next logical step is to test the Python publisher repeatedly and then, if needed, create a separate subscriber node for reading current joint states and implementing incremental motion.