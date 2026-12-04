import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from tf2_geometry_msgs import PointStamped
from visualization_msgs.msg import Marker, MarkerArray
import tf2_ros
from rclpy.duration import Duration
from rclpy.time import Time
import math


class LidarMapper(Node):
    def __init__(self):
        super().__init__('lidar_mapper')

        self.sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/lidar_points', 10)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.points = []

    def scan_callback(self, msg: LaserScan):
        target_frame = 'odom'

        scan_time = Time.from_msg(msg.header.stamp)
        if not self.tf_buffer.can_transform(target_frame, msg.header.frame_id, scan_time,
                                            timeout=Duration(seconds=0.1)):
            self.get_logger().warn(f'TF {msg.header.frame_id} -> {target_frame} 없음',
                                   throttle_duration_sec=2.0)
            return

        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r < msg.range_min or r > msg.range_max:
                continue

            angle = msg.angle_min + i * msg.angle_increment

            p = PointStamped()
            p.header = msg.header
            p.point.x = r * math.cos(angle)
            p.point.y = r * math.sin(angle)
            p.point.z = 0.0

            try:
                p_odom = self.tf_buffer.transform(p, target_frame, timeout=Duration(seconds=0.1))
            except tf2_ros.TransformException:
                continue

            self.points.append(p_odom.point)

        self.points = self.points[-2000:]

        self.publish_markers()

    def publish_markers(self):
        marker_array = MarkerArray()

        for i, p in enumerate(self.points[-2000:]):

            marker = Marker()
            marker.header.frame_id = "odom"
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = "lidar_points"
            marker.id = i
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD

            marker.pose.position.x = p.x
            marker.pose.position.y = p.y
            marker.pose.position.z = 0.0

            marker.scale.x = 0.05
            marker.scale.y = 0.05
            marker.scale.z = 0.05

            marker.color.a = 1.0
            marker.color.r = 1.0
            marker.color.g = 0.2
            marker.color.b = 0.2

            marker_array.markers.append(marker)

        self.marker_pub.publish(marker_array)


def main():
    rclpy.init()
    node = LidarMapper()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
