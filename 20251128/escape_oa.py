import math
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf_transformations import euler_from_quaternion


class EscapeObstacleAvoider(Node):
    def __init__(self):
        super().__init__('escape_obstacle_avoider')

        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

        self.state = "MOVE"

        self.front_threshold = 0.25
        self.linear_speed = 0.2
        self.angular_speed = 0.5
        self.yaw_tolerance = 0.05
        self.rotation_angle = math.pi / 6

        self.critical_dist = 0.15
        self.max_turns = 4
        self.turn_window = 8.0
        self.progress_window = 5.0
        self.min_progress = 0.05
        self.backup_speed = 0.1
        self.backup_dist = 0.15
        self.backup_timeout = 3.0
        self.rear_threshold = 0.15
        self.escape_angular_speed = 0.8

        self.current_yaw = 0.0
        self.target_yaw = 0.0
        self.x = 0.0
        self.y = 0.0
        self.odom_ready = False

        self.turn_times = []
        self.checkpoint = (0.0, 0.0)
        self.checkpoint_time = self.now()
        self.backup_start = (0.0, 0.0)
        self.backup_start_time = self.now()

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def normalize_angle(self, angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    def sector(self, scan, center, half_width, fill_inf=False):
        n = len(scan.ranges)
        steps = int(half_width / scan.angle_increment)
        c = int(round((center - scan.angle_min) / scan.angle_increment))
        vals = []
        for k in range(c - steps, c + steps + 1):
            d = scan.ranges[k % n]
            if math.isfinite(d):
                vals.append(d)
            elif fill_inf and d > 0:
                vals.append(scan.range_max)
        return vals

    def best_direction(self, scan):
        best_angle = math.pi
        best_score = -1.0
        for deg in range(-180, 180, 10):
            if abs(deg) <= 30:
                continue
            vals = self.sector(scan, math.radians(deg), math.radians(15), fill_inf=True)
            score = sum(vals) / len(vals) if vals else 0.0
            if score > best_score:
                best_angle = math.radians(deg)
                best_score = score
        return best_angle

    def dist_from(self, p):
        return math.hypot(self.x - p[0], self.y - p[1])

    def reset_stuck(self):
        self.turn_times.clear()
        self.checkpoint = (self.x, self.y)
        self.checkpoint_time = self.now()

    def start_escape(self, reason):
        self.get_logger().info(f'stuck ({reason}), start escape')
        self.state = "BACKUP"
        self.backup_start = (self.x, self.y)
        self.backup_start_time = self.now()

    def odom_callback(self, msg: Odometry):
        q = msg.pose.pose.orientation
        _, _, self.current_yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        if not self.odom_ready:
            self.odom_ready = True
            self.reset_stuck()

    def scan_callback(self, scan: LaserScan):
        if not self.odom_ready:
            return

        left_vals = self.sector(scan, math.radians(15), math.radians(15))
        right_vals = self.sector(scan, math.radians(-15), math.radians(15))
        left_avg = sum(left_vals) / len(left_vals) if left_vals else 0.0
        right_avg = sum(right_vals) / len(right_vals) if right_vals else 0.0

        front_vals = left_vals + right_vals
        front_min = min(front_vals) if front_vals else float('inf')

        rear_vals = self.sector(scan, math.pi, math.radians(30))
        rear_min = min(rear_vals) if rear_vals else float('inf')

        t = self.now()
        ts = TwistStamped()
        ts.header.stamp = self.get_clock().now().to_msg()

        if self.state in ("MOVE", "TURN"):
            self.turn_times = [tt for tt in self.turn_times if t - tt < self.turn_window]

            if front_min < self.critical_dist:
                self.start_escape('too close')
            elif len(self.turn_times) >= self.max_turns:
                self.start_escape('oscillation')
            elif t - self.checkpoint_time > self.progress_window:
                if self.dist_from(self.checkpoint) < self.min_progress:
                    self.start_escape('no progress')
                else:
                    self.checkpoint = (self.x, self.y)
                    self.checkpoint_time = t

        if self.state == "BACKUP":
            backed = self.dist_from(self.backup_start)
            if backed < self.backup_dist and rear_min > self.rear_threshold and t - self.backup_start_time < self.backup_timeout:
                ts.twist.linear.x = -self.backup_speed
                ts.twist.angular.z = 0.0
            else:
                best = self.best_direction(scan)
                self.target_yaw = self.normalize_angle(self.current_yaw + best)
                self.state = "ESCAPE_TURN"

        elif self.state == "ESCAPE_TURN":
            angle_diff = self.normalize_angle(self.target_yaw - self.current_yaw)
            if abs(angle_diff) > self.yaw_tolerance:
                ts.twist.linear.x = 0.0
                ts.twist.angular.z = self.escape_angular_speed * math.copysign(1.0, angle_diff)
            else:
                self.state = "MOVE"
                self.reset_stuck()

        elif self.state == "TURN":
            angle_diff = self.normalize_angle(self.target_yaw - self.current_yaw)
            if abs(angle_diff) > self.yaw_tolerance:
                ts.twist.linear.x = 0.0
                ts.twist.angular.z = self.angular_speed * math.copysign(1.0, angle_diff)
            else:
                self.state = "MOVE"

        else:
            if front_min > self.front_threshold:
                ts.twist.linear.x = self.linear_speed
                ts.twist.angular.z = 0.0
            else:
                self.state = "TURN"
                self.turn_times.append(t)

                turn_dir = 1 if left_avg > right_avg else -1
                self.target_yaw = self.normalize_angle(self.current_yaw + turn_dir * self.rotation_angle)

                ts.twist.linear.x = 0.0
                ts.twist.angular.z = self.angular_speed * turn_dir

        self.cmd_pub.publish(ts)


def main():
    rclpy.init()
    node = EscapeObstacleAvoider()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
