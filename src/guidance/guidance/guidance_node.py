import math
import time
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import String
from visualization_msgs.msg import Marker


class Guidance(Node):
    def __init__(self):
        super().__init__('guidance')
        self.route = []
        self.i = 1
        self.cue = ''
        self.last_cue = ''
        self.last_time = 0.0
        self.warning = ''
        self.warning_time = 0.0
        self.pub = self.create_publisher(String, '/cue', 10)
        self.marker_pub = self.create_publisher(Marker, '/cue_marker', 10)
        self.create_subscription(Path, '/route', self.route_cb, 10)
        self.create_subscription(Odometry, '/wearer/odom', self.odom_cb, 10)
        self.create_subscription(String, '/wearer/warning_msg', self.warning_cb, 10)

    def route_cb(self, msg):
        route = []
        for p in msg.poses:
            point = p.pose.position
            route.append((point.x, point.y))
        if route != self.route:
            self.route = route
            self.i = 1

    def warning_cb(self, msg):
        self.warning = msg.data
        self.warning_time = time.time()

    def odom_cb(self, msg):
        if len(self.route) < 2:
            return
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

        while self.i < len(self.route) - 1 and math.dist((x, y), self.route[self.i]) < 3:
            self.i += 1

        now = time.time()
        if now - self.warning_time < 1:
            self.cue = self.warning
        elif math.dist((x, y), self.route[-1]) < 2:
            self.cue = 'you have arrived'
        else:
            wx, wy = self.target(x, y)
            angle = math.degrees(math.atan2(wy - y, wx - x) - yaw)
            angle = (angle + 180) % 360 - 180
            if abs(angle) < 10:
                self.cue = 'go straight'
            elif abs(angle) > 135:
                self.cue = 'turn around'
            elif angle > 0:
                self.cue = 'turn left'
            else:
                self.cue = 'turn right'

        gap = 1
        if self.last_cue.startswith('Obstacle'):
            gap = 3
        changed = self.cue != self.last_cue and now - self.last_time > gap
        repeat = now - self.last_time > 3
        if changed or repeat:
            self.last_cue = self.cue
            self.last_time = now
            cue_msg = String()
            cue_msg.data = self.cue
            self.pub.publish(cue_msg)
            self.get_logger().info(f'{self.cue}  (at x={x:.1f}, y={y:.1f})')

        self.show(x, y)

    def target(self, x, y):
        ax, ay = self.route[self.i - 1]
        bx, by = self.route[self.i]
        length = math.dist((ax, ay), (bx, by))
        if length < 0.01:
            return bx, by
        ux, uy = (bx - ax) / length, (by - ay) / length
        along = (x - ax) * ux + (y - ay) * uy + 4
        along = max(0, min(length, along))
        return ax + ux * along, ay + uy * along

    def show(self, x, y):
        text = Marker()
        text.header.frame_id = 'map'
        text.ns = 'cue'
        text.id = 0
        text.type = Marker.TEXT_VIEW_FACING
        text.pose.position.x = x
        text.pose.position.y = y
        text.pose.position.z = 10.0
        text.scale.z = 5.0
        text.color.r = 1.0
        if not self.last_cue.startswith('Obstacle'):
            text.color.g = 1.0
        text.color.a = 1.0
        text.text = self.last_cue
        self.marker_pub.publish(text)

        target = Marker()
        target.header.frame_id = 'map'
        target.ns = 'cue'
        target.id = 1
        target.pose.position.x = self.route[self.i][0]
        target.pose.position.y = self.route[self.i][1]
        target.pose.orientation.w = 1.0
        target.scale.x = target.scale.y = target.scale.z = 3.0
        target.color.g = 1.0
        target.color.a = 1.0
        self.marker_pub.publish(target)


def main():
    rclpy.init()
    rclpy.spin(Guidance())


if __name__ == '__main__':
    main()
