import csv
import math
import os

from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray


class WaypointPlannerNode(Node):
    def __init__(self):
        super().__init__('waypoint_planner_node')

        self.declare_parameter('waypoint_csv', '/sim_ws/src/planning/waypoints/waypoints.csv')
        self.declare_parameter('path_topic', '/planning/path')
        self.declare_parameter('marker_topic', '/planning/markers')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('publish_rate', 2.0)
        self.declare_parameter('auto_reload', True)

        self.waypoint_csv = self.get_parameter('waypoint_csv').value
        self.path_topic = self.get_parameter('path_topic').value
        self.marker_topic = self.get_parameter('marker_topic').value
        self.frame_id = self.get_parameter('frame_id').value
        self.publish_rate = float(self.get_parameter('publish_rate').value)
        self.auto_reload = bool(self.get_parameter('auto_reload').value)

        self.path_pub = self.create_publisher(Path, self.path_topic, 10)
        self.marker_pub = self.create_publisher(MarkerArray, self.marker_topic, 10)
        self.create_service(Trigger, '~/reload', self._srv_reload)

        self.last_mtime = self._get_mtime()
        self.waypoints = []
        self.waiting_for_waypoints = False
        self._try_reload(initial=True)

        timer_period = 1.0 / max(self.publish_rate, 0.1)
        self.timer = self.create_timer(timer_period, self.publish)

        self.get_logger().info('waypoint_planner_node started')
        self.get_logger().info(f'waypoint_csv : {self.waypoint_csv}')
        self.get_logger().info(f'path_topic   : {self.path_topic}')
        self.get_logger().info(f'marker_topic : {self.marker_topic}')
        self.get_logger().info(f'num waypoints: {len(self.waypoints)}')
        self.get_logger().info(f'auto_reload  : {self.auto_reload}')

    def _get_mtime(self):
        try:
            return os.path.getmtime(self.waypoint_csv)
        except OSError:
            return None

    def _try_reload(self, initial=False):
        try:
            self._reload_waypoints()
            self.waiting_for_waypoints = False
            return True
        except Exception as e:
            level = self.get_logger().warning if initial else self.get_logger().debug
            level(f'waiting for valid waypoint CSV: {e}')
            self.waiting_for_waypoints = True
            return False

    def _reload_waypoints(self):
        waypoints = self.load_waypoints(self.waypoint_csv)
        self.waypoints = waypoints
        self.last_mtime = self._get_mtime()
        self.get_logger().info(
            f'waypoint reload: {len(self.waypoints)} points from {self.waypoint_csv}')
        return len(waypoints)

    def _reload_if_changed(self):
        mtime = self._get_mtime()
        if mtime is None:
            if not self.waiting_for_waypoints:
                self.get_logger().warning(
                    f'waypoint CSV not found, waiting: {self.waypoint_csv}')
                self.waiting_for_waypoints = True
            return
        if mtime == self.last_mtime and self.waypoints:
            return

        self._try_reload(initial=False)

    def load_waypoints(self, csv_path):
        waypoints = []

        with open(csv_path, 'r') as f:
            reader = csv.DictReader(f)

            for row in reader:
                x = float(row['x'])
                y = float(row['y'])
                speed = float(row.get('speed', 1.0))
                waypoints.append((x, y, speed))

        if len(waypoints) < 2:
            raise RuntimeError('Waypoint CSV must contain at least 2 points.')

        return waypoints

    def yaw_to_quaternion(self, yaw):
        qz = math.sin(yaw * 0.5)
        qw = math.cos(yaw * 0.5)
        return qz, qw

    def build_path_msg(self):
        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = self.frame_id

        for i, (x, y, speed) in enumerate(self.waypoints):
            pose = PoseStamped()
            pose.header = path_msg.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            # 관례: z에 목표 속도 인코딩 — 컨트롤러가 use_path_speed로 소비
            pose.pose.position.z = speed

            if i < len(self.waypoints) - 1:
                nx, ny, _ = self.waypoints[i + 1]
            else:
                nx, ny, _ = self.waypoints[0]

            yaw = math.atan2(ny - y, nx - x)
            qz, qw = self.yaw_to_quaternion(yaw)

            pose.pose.orientation.z = qz
            pose.pose.orientation.w = qw

            path_msg.poses.append(pose)

        return path_msg

    def build_marker_msg(self):
        marker_array = MarkerArray()

        line = Marker()
        line.header.stamp = self.get_clock().now().to_msg()
        line.header.frame_id = self.frame_id
        line.ns = 'planning_path'
        line.id = 0
        line.type = Marker.LINE_STRIP
        line.action = Marker.ADD
        line.scale.x = 0.05
        line.color.a = 1.0
        line.color.r = 0.0
        line.color.g = 1.0
        line.color.b = 0.0

        for x, y, speed in self.waypoints:
            p = Point()
            p.x = x
            p.y = y
            p.z = 0.05
            line.points.append(p)

        if len(self.waypoints) > 0:
            p = Point()
            p.x = self.waypoints[0][0]
            p.y = self.waypoints[0][1]
            p.z = 0.05
            line.points.append(p)

        marker_array.markers.append(line)
        return marker_array

    def _srv_reload(self, _, response):
        try:
            n = self._reload_waypoints()
            response.success = True
            response.message = f'reloaded {n} waypoints'
        except Exception as e:
            response.success = False
            response.message = f'reload failed: {e}'
        return response

    def publish(self):
        if self.auto_reload:
            self._reload_if_changed()
        if len(self.waypoints) < 2:
            return
        self.path_pub.publish(self.build_path_msg())
        self.marker_pub.publish(self.build_marker_msg())


def main(args=None):
    rclpy.init(args=args)
    node = WaypointPlannerNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
