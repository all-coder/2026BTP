# -*- coding: utf-8 -*-
"""
Created on Thu Aug 20 13:59:45 2026

@author: Tanvi
"""

#!/usr/bin/env python3
#!/usr/bin/env python3
from Forward_Kinematics import FK
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class ForwardKinematicsNode(Node):

    def __init__(self):
        super().__init__("fk_node")
        self.num_joints = 6

        self.subscription = self.create_subscription(
            JointState,
            "/dsr01/joint_states",
            self.joint_state_callback,
            10,
        )
        self.get_logger().info("Forward Kinematics Node has started.")

    def joint_state_callback(self, msg: JointState):
        if len(msg.position) >= self.num_joints:
            q = list(msg.position[: self.num_joints])
            T_final = FK(q)

            # Slicing rows 0, 1, 2 of column 3 for full 3D coordinates [X, Y, Z]
            EE_pos = T_final[:3, 3]

            self.get_logger().info(
                f"EE Position: X={EE_pos[0]:.4f}, Y={EE_pos[1]:.4f}, Z={EE_pos[2]:.4f}"
            )


def main(args=None):
    rclpy.init(args=args)
    node = ForwardKinematicsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()