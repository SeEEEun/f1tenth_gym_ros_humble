import math

import numpy as np

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import PoseStamped, PointStamped


class GapFollowNode(Node):
    def __init__(self):
        super().__init__('gap_follow_node')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('odom_topic', '/ego_racecar/odom')
        self.declare_parameter('path_topic', '/planning/path')
        self.declare_parameter('target_topic', '/planning/reactive_target')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('map_frame', 'map')

        self.declare_parameter('fov_deg', 120.0)
        self.declare_parameter('max_range', 6.0)
        self.declare_parameter('bubble_radius', 0.35)
        self.declare_parameter('gap_threshold', 1.5)
        self.declare_parameter('target_distance', 1.5)
        self.declare_parameter('smooth_window', 5)
        self.declare_parameter('path_points', 10)

        self.scan_topic = self.get_parameter('scan_topic').value
        self.odom_topic = self.get_parameter('odom_topic').value
        self.path_topic = self.get_parameter('path_topic').value
        self.target_topic = self.get_parameter('target_topic').value
        self.base_frame = self.get_parameter('base_frame').value
        self.map_frame = self.get_parameter('map_frame').value

        self.fov_rad = math.radians(float(self.get_parameter('fov_deg').value))
        self.max_range = float(self.get_parameter('max_range').value)
        self.bubble_radius = float(self.get_parameter('bubble_radius').value)
        self.gap_threshold = float(self.get_parameter('gap_threshold').value)
        self.target_distance = float(self.get_parameter('target_distance').value)
        self.smooth_window = int(self.get_parameter('smooth_window').value)
        self.path_points = int(self.get_parameter('path_points').value)

        self.car_x = 0.0
        self.car_y = 0.0
        self.car_yaw = 0.0
        self.have_odom = False

        self.scan_sub = self.create_subscription(
            LaserScan, self.scan_topic, self.scan_callback, 10
        )
        self.odom_sub = self.create_subscription(
            Odometry, self.odom_topic, self.odom_callback, 10
        )
        self.path_pub = self.create_publisher(Path, self.path_topic, 10)
        self.target_pub = self.create_publisher(PointStamped, self.target_topic, 10)

        self.get_logger().info('gap_follow_node started')
        self.get_logger().info(f'scan_topic   : {self.scan_topic}')
        self.get_logger().info(f'odom_topic   : {self.odom_topic}')
        self.get_logger().info(f'path_topic   : {self.path_topic}')
        self.get_logger().info(f'target_topic : {self.target_topic}')

    def odom_callback(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.car_x = p.x
        self.car_y = p.y
        self.car_yaw = self.quaternion_to_yaw(q)
        self.have_odom = True

    def quaternion_to_yaw(self, q):
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def preprocess(self, ranges, angle_min, angle_increment):
        ranges = np.array(ranges, dtype=np.float32)
        ranges = np.nan_to_num(ranges, nan=0.0, posinf=self.max_range, neginf=0.0)
        ranges = np.clip(ranges, 0.0, self.max_range)

        n = len(ranges)
        angles = angle_min + np.arange(n) * angle_increment
        mask = np.abs(angles) <= (self.fov_rad / 2.0)
        idx = np.where(mask)[0]
        if len(idx) == 0:
            return None, None, None
        start = idx[0]
        proc = ranges[start:idx[-1] + 1].copy()
        angles = angles[start:idx[-1] + 1]

        w = max(1, self.smooth_window)
        if w > 1 and len(proc) >= w:
            kernel = np.ones(w) / w
            proc = np.convolve(proc, kernel, mode='same')

        return proc, angles, start

    def apply_safety_bubble(self, proc):
        closest = int(np.argmin(proc))
        closest_dist = proc[closest]
        if closest_dist < 1e-3:
            closest_dist = 1e-3
        half = int(max(2, self.bubble_radius / closest_dist * (len(proc) / self.fov_rad)))
        lo = max(0, closest - half)
        hi = min(len(proc), closest + half + 1)
        proc[lo:hi] = 0.0
        return proc

    def find_max_gap(self, proc):
        free = proc > self.gap_threshold
        best_start = best_end = 0
        best_len = 0
        i = 0
        n = len(free)
        while i < n:
            if free[i]:
                j = i
                while j < n and free[j]:
                    j += 1
                if (j - i) > best_len:
                    best_len = j - i
                    best_start, best_end = i, j
                i = j
            else:
                i += 1
        return best_start, best_end, best_len

    def scan_callback(self, msg):
        if not self.have_odom:
            return

        proc, angles, _ = self.preprocess(
            msg.ranges, msg.angle_min, msg.angle_increment
        )
        if proc is None or len(proc) == 0:
            return

        proc = self.apply_safety_bubble(proc)
        gs, ge, glen = self.find_max_gap(proc)

        if glen == 0:
            best_angle = 0.0
        else:
            sub = proc[gs:ge]
            best_local = int(np.argmax(sub))
            best_idx = gs + best_local
            best_angle = float(angles[best_idx])

        tx = self.target_distance * math.cos(best_angle)
        ty = self.target_distance * math.sin(best_angle)

        self.publish_target(tx, ty, msg.header.stamp)
        self.publish_path(tx, ty, msg.header.stamp)

    def base_to_map(self, x_base, y_base):
        cos_y = math.cos(self.car_yaw)
        sin_y = math.sin(self.car_yaw)
        mx = self.car_x + cos_y * x_base - sin_y * y_base
        my = self.car_y + sin_y * x_base + cos_y * y_base
        return mx, my

    def publish_target(self, x, y, stamp):
        pt = PointStamped()
        pt.header.stamp = stamp
        pt.header.frame_id = self.base_frame
        pt.point.x = float(x)
        pt.point.y = float(y)
        pt.point.z = 0.0
        self.target_pub.publish(pt)

    def publish_path(self, x_target, y_target, stamp):
        path = Path()
        path.header.stamp = stamp
        path.header.frame_id = self.map_frame

        n = max(2, self.path_points)
        for i in range(n):
            t = i / (n - 1)
            xb = x_target * t
            yb = y_target * t
            mx, my = self.base_to_map(xb, yb)

            ps = PoseStamped()
            ps.header.stamp = stamp
            ps.header.frame_id = self.map_frame
            ps.pose.position.x = float(mx)
            ps.pose.position.y = float(my)
            ps.pose.position.z = 0.0
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)

        self.path_pub.publish(path)


def main(args=None):
    rclpy.init(args=args)
    node = GapFollowNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
