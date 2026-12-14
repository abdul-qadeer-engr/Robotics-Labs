#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectoryPoint
from control_msgs.action import FollowJointTrajectory


class PickPlaceDemo(Node):
    def __init__(self):
        super().__init__('pick_place_demo')
        # use simulation time
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.arm = ActionClient(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        self.gripper = ActionClient(self, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory')

    def send(self, client, joints, positions, sec=3.0):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = joints
        pt = JointTrajectoryPoint()
        pt.positions = positions
        pt.time_from_start = Duration(sec=int(sec), nanosec=int((sec % 1) * 1e9))
        goal.trajectory.points = [pt]
        self.get_logger().info(f'Sending: {joints} -> {positions}')
        future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        goal_handle = future.result()
        if not goal_handle or not goal_handle.accepted:
            self.get_logger().error('Goal rejected')
            return False
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=20.0)
        result = result_future.result()
        self.get_logger().info(f'Result: {result.status if result else "none"}')
        return True

    def wait_for_servers(self):
        self.get_logger().info('Waiting for arm controller action server...')
        self.arm.wait_for_server()
        self.get_logger().info('Waiting for gripper controller action server...')
        self.gripper.wait_for_server()
        self.get_logger().info('Action servers ready.')


def main():
    rclpy.init()
    node = PickPlaceDemo()
    node.wait_for_servers()

    arm_joints = ['joint1', 'joint2', 'joint3']
    grip_joints = ['left_finger_joint', 'right_finger_joint']

    # 1. Home
    node.send(node.arm, arm_joints, [0.0, 0.0, 0.0], 3.0)
    node.send(node.gripper, grip_joints, [0.025, 0.025], 2.0)  # open

    # 2. Move above object on the left (x~0.15, y~0.35)
    node.send(node.arm, arm_joints, [0.67, 1.13, 0.02], 3.0)

    # 3. Lower to pick height
    node.send(node.arm, arm_joints, [0.67, 1.13, 0.115], 2.0)

    # 4. Close gripper
    node.send(node.gripper, grip_joints, [0.002, 0.002], 2.0)

    # 5. Lift
    node.send(node.arm, arm_joints, [0.67, 1.13, 0.02], 2.0)

    # 6. Return to initial/home position
    node.send(node.arm, arm_joints, [0.0, 0.0, 0.0], 3.0)

    # 7. Open gripper (release back at home area)
    node.send(node.gripper, grip_joints, [0.025, 0.025], 2.0)

    node.get_logger().info('Pick and return sequence complete.')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
