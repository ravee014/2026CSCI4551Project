import csv, heapq, math, os, subprocess
import rclpy
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped


class RoutePlanner(Node):
    def __init__(self):
        super().__init__('route_planner')
        self.declare_parameter('goal_x', 300.0)
        self.declare_parameter('goal_y', 100.0)
        self.goal = (self.get_parameter('goal_x').value, self.get_parameter('goal_y').value)

        # load the campus graph
        # nodes = {id: (x, y)}, edges = {id: [neighbor ids]}
        data = os.path.join(get_package_share_directory('campus_sim'), 'data')
        self.nodes = {}
        for r in csv.DictReader(open(os.path.join(data, 'route_graph_nodes.csv'))):
            self.nodes[int(r['id'])] = (float(r['x']), float(r['y']))
        self.edges = {n: [] for n in self.nodes}
        for r in csv.DictReader(open(os.path.join(data, 'route_graph_edges.csv'))):
            u, v = int(r['u']), int(r['v'])
            self.edges[u].append(v)   # paths go both ways
            self.edges[v].append(u)
        self.get_logger().info(f'Loaded {len(self.nodes)} nodes')

        self.pos = None    # where the wearer is
        self.path = None   # last route we made
        self.pub = self.create_publisher(Path, '/route', 10)
        self.create_subscription(Odometry, '/wearer/odom', self.odom_cb, 10)
        self.create_subscription(PoseStamped, '/goal_pose', self.goal_cb, 10)  # rviz "2D Goal Pose"
        self.create_timer(1.0, self.publish)  # resend every second so nodes started later get it

    def odom_cb(self, msg):
        first = self.pos is None
        self.pos = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        if first:  # plan as soon as we know where we are
            self.plan()

    def goal_cb(self, msg):
        self.goal = (msg.pose.position.x, msg.pose.position.y)
        self.plan()

    def nearest(self, p):
        # closest graph node to point p
        return min(self.nodes, key=lambda n: math.dist(self.nodes[n], p))

    def a_star(self, start, goal):
        h = lambda n: math.dist(self.nodes[n], self.nodes[goal])  # straight line to goal
        queue = [(h(start), start)]
        cost = {start: 0.0}
        parent = {start: None}
        while queue:
            _, n = heapq.heappop(queue)
            if n == goal:
                # walk back through parents to get the route
                route = []
                while n is not None:
                    route.append(n)
                    n = parent[n]
                return route[::-1]
            for m in self.edges[n]:
                c = cost[n] + math.dist(self.nodes[n], self.nodes[m])
                if c < cost.get(m, math.inf):
                    cost[m] = c
                    parent[m] = n
                    heapq.heappush(queue, (c + h(m), m))
        return []

    def plan(self):
        if self.pos is None:
            return
        route = self.a_star(self.nearest(self.pos), self.nearest(self.goal))
        points = [self.pos] + [self.nodes[n] for n in route] + [self.goal]

        self.path = Path()
        self.path.header.frame_id = 'map'
        for x, y in points:
            p = PoseStamped()
            p.header.frame_id = 'map'
            p.pose.position.x, p.pose.position.y = x, y
            self.path.poses.append(p)
        self.get_logger().info(f'Route: {len(route)} nodes to goal {self.goal}')
        self.publish()
        self.draw_in_gazebo(points)

    def publish(self):
        if self.path:
            self.path.header.stamp = self.get_clock().now().to_msg()
            self.pub.publish(self.path)

    def draw_in_gazebo(self, points):
        # gazebo can't read ros topics, so draw with its marker service.
        # ground is treated as flat, everything floats at a fixed height
        self.gz_marker('action: DELETE_ALL ns: "route"', wait=True)  # clear old route
        green = 'r: 0 g: 1 b: 0 a: 1'

        # green path: one flat box per segment, turned to point along it
        for i in range(len(points) - 1):
            (x1, y1), (x2, y2) = points[i], points[i + 1]
            length = math.dist((x1, y1), (x2, y2))
            if length < 0.1:   # skip zero-length bits
                continue
            yaw = math.atan2(y2 - y1, x2 - x1)
            self.gz_marker(f'action: ADD_MODIFY ns: "route" id: {i} type: BOX '
                           f'pose {{position {{x: {(x1 + x2) / 2} y: {(y1 + y2) / 2} z: 15}} '
                           f'orientation {{z: {math.sin(yaw / 2)} w: {math.cos(yaw / 2)}}}}} '
                           f'scale {{x: {length} y: 3 z: 0.5}} material {{diffuse {{{green}}}}}')

        # big red ball at the goal
        gx, gy = self.goal
        self.gz_marker(f'action: ADD_MODIFY ns: "route" id: 9999 type: SPHERE '
                       f'pose {{position {{x: {gx} y: {gy} z: 15}}}} scale {{x: 10 y: 10 z: 10}} '
                       f'material {{diffuse {{r: 1 g: 0 b: 0 a: 1}}}}')

    def gz_marker(self, req, wait=False):
        cmd = ['gz', 'service', '-s', '/marker', '--reqtype', 'gz.msgs.Marker',
               '--reptype', 'gz.msgs.Empty', '--timeout', '1000', '--req', req]
        if wait:
            subprocess.run(cmd)
        else:
            subprocess.Popen(cmd)  # don't wait, so the node doesn't freeze


def main():
    rclpy.init()
    rclpy.spin(RoutePlanner())


if __name__ == '__main__':
    main()
