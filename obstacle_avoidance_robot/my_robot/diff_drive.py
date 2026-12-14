import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan


class ObstacleAvoider(Node):
    """Vehicle-like patrolling and obstacle avoidance using a laser scanner.

    The car follows the middle of the road, steers away from obstacles that
    come close to its path, and slows down when the way ahead gets tight.
    At the end of the road it stops and turns around in place instead of
    swinging wide off the lane.  Steering is low-pass filtered so the motion
    stays smooth rather than twitching left and right on every scan.
    """

    def __init__(self):
        super().__init__('obstacle_avoider')
        self.publisher = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

        self.max_speed = 0.35        # m/s
        self.max_turn = 0.9          # rad/s
        self.stop_distance = 0.55    # no forward motion below this distance
        self.look_distance = 1.6     # obstacles further away are ignored

        self.steer = 0.0             # filtered steering angle (rad)
        self.turn_sign = 0           # latched side for dead-ahead obstacles

        # Pose feedback from odometry.
        self.x = None
        self.y = 0.0
        self.yaw = None

        # Patrolling state: direction of travel along the road (+x / -x).
        self.direction = 1           # +1 drives towards +x, -1 towards -x
        self.state = 'drive'         # 'drive' or 'uturn'
        self.turn_target = 0.0

        self._last_state = None
        self._last_log_time = 0.0

        self.get_logger().info(
            f'Obstacle avoider started (stop_distance={self.stop_distance}m, '
            f'look_distance={self.look_distance}m, max_speed={self.max_speed}m/s)'
        )

    # ------------------------------------------------------------------ #
    # Helpers
    # ------------------------------------------------------------------ #
    @staticmethod
    def _clean(ranges):
        cleaned = []
        for r in ranges:
            if not math.isfinite(r) or r <= 0.0:
                cleaned.append(99.0)
            else:
                cleaned.append(min(max(r, 0.2), 3.5))
        return cleaned

    def _window(self, ranges, angle_min, angle_increment, center_deg, half_deg):
        n = len(ranges)
        lo = int(round((math.radians(center_deg - half_deg) - angle_min) / angle_increment))
        hi = int(round((math.radians(center_deg + half_deg) - angle_min) / angle_increment))
        lo = max(0, min(n - 1, lo))
        hi = max(0, min(n - 1, hi))
        if hi < lo:
            lo, hi = hi, lo
        return ranges[lo:hi + 1]

    @staticmethod
    def _wrap(angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    def _publish(self, linear, angular):
        cmd = Twist()
        cmd.linear.x = float(linear)
        cmd.angular.z = float(angular)
        self.publisher.publish(cmd)

    # ------------------------------------------------------------------ #
    # Odometry: end-of-road detection
    # ------------------------------------------------------------------ #
    def odom_callback(self, msg: Odometry):
        pose = msg.pose.pose
        self.x = pose.position.x
        self.y = pose.position.y
        q = pose.orientation
        self.yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

        # Start the in-place turn before the car reaches the road ends.
        if self.state == 'drive':
            if self.direction > 0 and self.x > 6.0:
                self.state = 'uturn'
                self.turn_target = math.pi
                self.get_logger().info('End of road: turning around')
            elif self.direction < 0 and self.x < -3.2:
                self.state = 'uturn'
                self.turn_target = 0.0
                self.get_logger().info('Start of road: turning around')

    # ------------------------------------------------------------------ #
    # Main control law
    # ------------------------------------------------------------------ #
    def scan_callback(self, msg: LaserScan):
        ranges = self._clean(msg.ranges)
        n = len(ranges)
        if n < 10 or msg.angle_increment == 0.0:
            return

        # Turn around in place, then resume driving the other way.
        if self.state == 'uturn':
            if self.yaw is None:
                self._publish(0.0, 0.0)
                return
            error = self._wrap(self.turn_target - self.yaw)
            if abs(error) < 0.15:
                self.direction = 1 if self.turn_target == 0.0 else -1
                self.state = 'drive'
                self.steer = 0.0
                self.turn_sign = 0
                cruise = 0.0 if self.direction > 0 else math.pi
                self.get_logger().info(
                    f'Turn complete, now driving heading={math.degrees(cruise):.0f}deg'
                )
                self._publish(0.0, 0.0)
            else:
                self._publish(0.0, math.copysign(self.max_turn, error))
            self._last_state = 'uturn'
            self._last_log_time = self.get_clock().now().nanoseconds / 1e9
            return

        cruise = 0.0 if self.direction > 0 else math.pi

        # Nearest obstacle inside the driving corridor (a little wider than
        # the body) is what limits the forward speed.
        path_min = 99.0
        for idx in range(n):
            angle = msg.angle_min + idx * msg.angle_increment
            if abs(angle) > math.radians(18.0):
                continue
            lateral = ranges[idx] * math.sin(angle)
            if abs(lateral) < 0.4:
                path_min = min(path_min, ranges[idx])

        # Repulsion field: obstacles close to the path push the steering
        # away from their bearing.  This changes smoothly as the car moves,
        # unlike a hard left/right decision on every scan.
        sum_dir = 0.0
        sum_weight = 0.0
        for idx in range(n):
            angle = msg.angle_min + idx * msg.angle_increment
            if abs(angle) > math.radians(70.0):
                continue
            distance = ranges[idx]
            if distance >= self.look_distance:
                continue
            lateral = distance * math.sin(angle)
            if abs(lateral) > 0.5:
                continue
            weight = (self.look_distance - distance) / self.look_distance
            sum_dir += (-angle) * weight
            sum_weight += weight

        if sum_weight > 1e-6:
            avoid = sum_dir / sum_weight
        else:
            avoid = 0.0
            self.turn_sign = 0
        avoid = max(-math.radians(40.0), min(math.radians(40.0), avoid))

        # If something sits squarely ahead, the repulsion field cancels out.
        # Commit to the side with more room until the corridor opens up.
        if path_min < 1.2 and abs(avoid) < math.radians(10.0):
            left_clear = min(
                self._window(ranges, msg.angle_min, msg.angle_increment, 50.0, 30.0)
            )
            right_clear = min(
                self._window(ranges, msg.angle_min, msg.angle_increment, -50.0, 30.0)
            )
            if self.turn_sign == 0:
                self.turn_sign = 1 if left_clear >= right_clear else -1
            elif self.turn_sign > 0 and right_clear > left_clear * 1.6:
                self.turn_sign = -1
            elif self.turn_sign < 0 and left_clear > right_clear * 1.6:
                self.turn_sign = 1
            avoid += self.turn_sign * math.radians(30.0)
        elif path_min > 1.2:
            self.turn_sign = 0

        # Lane keeping: stay on the centre of the road while cruisin.
        heading_error = 0.0
        lane_error = 0.0
        if self.yaw is not None:
            heading_error = self._wrap(cruise - self.yaw)
            lane_error = self.direction * self.y

        target = 1.1 * heading_error - 0.6 * lane_error + avoid
        target = max(-math.radians(40.0), min(math.radians(40.0), target))

        # Low-pass filter so the car follows a curve instead of twitching.
        self.steer += 0.3 * (target - self.steer)

        # Speed: stop for very close obstacles, slow down near obstacles and
        # while turning.
        if path_min < self.stop_distance:
            speed = 0.0
        else:
            span = max(1e-3, 1.3 - self.stop_distance)
            speed = self.max_speed * min(1.0, (path_min - self.stop_distance) / span)
        speed *= max(0.35, 1.0 - 0.7 * min(1.0, abs(self.steer) / 0.6))

        self._publish(
            speed,
            max(-self.max_turn, min(self.max_turn, self.steer * 1.7)),
        )

        # Status log about twice per second at most.
        now = self.get_clock().now().nanoseconds / 1e9
        state = 'avoiding' if abs(avoid) > math.radians(3.0) else 'cruising'
        if state != self._last_state or (now - self._last_log_time) > 2.0:
            self.get_logger().info(
                f'{state}: front={path_min:.2f}m speed={speed:.2f}m/s '
                f'steer={math.degrees(self.steer):+.0f}deg '
                f'yaw={math.degrees(self.yaw or 0.0):+.0f}deg y={self.y:+.2f}m'
            )
            self._last_state = state
            self._last_log_time = now


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleAvoider()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.publisher.publish(Twist())
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
