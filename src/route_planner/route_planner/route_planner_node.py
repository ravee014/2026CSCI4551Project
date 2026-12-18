import csv, heapq, math, os, subprocess
import rclpy
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String

HEIGHT = 15       # draw the path at this height (m), ground is treated as flat
GREEN = 'r: 0 g: 1 b: 0 a: 1'
RED = 'r: 1 g: 0 b: 0 a: 1'
# command that sends one drawing (a "marker") to gazebo, the request text goes at the end
GZ_MARKER = ['gz', 'service', '-s', '/marker', '--reqtype', 'gz.msgs.Marker',
             '--reptype', 'gz.msgs.Empty', '--timeout', '1000', '--req']


class RoutePlanner(Node):
    def __init__(self):
        super().__init__('route_planner')
        self.declare_parameter('goal_x', 300.0)
        self.declare_parameter('goal_y', 100.0)
        self.declare_parameter('goal_name', '')
        self.goal = (self.get_parameter('goal_x').value, self.get_parameter('goal_y').value)

        # places we can go to by name (name,x,y), lowercase so "keller hall" works too
        self.places = {}
        my_pkg = get_package_share_directory('route_planner')
        for row in csv.DictReader(open(os.path.join(my_pkg, 'places.csv'))):
            self.places[row['name'].lower()] = (float(row['x']), float(row['y']))
        name = self.get_parameter('goal_name').value
        if name:
            self.goal = self.find_place(name) or self.goal

        # campus path graph: nodes = {id: (x, y)}, edges = {id: [neighbors]}
        sim = get_package_share_directory('campus_sim')
        self.nodes = {}
        for row in csv.DictReader(open(os.path.join(sim, 'data', 'route_graph_nodes.csv'))):
            self.nodes[int(row['id'])] = (float(row['x']), float(row['y']))
        self.edges = {n: [] for n in self.nodes}
        # paths from clean_edges.csv (the map's paths minus the ones that hit walls)
        for row in csv.DictReader(open(os.path.join(my_pkg, 'clean_edges.csv'))):
            u, v = int(row['u']), int(row['v'])
            self.edges[u].append(v)   # you can walk both ways
            self.edges[v].append(u)
        self.nodes = {n: xy for n, xy in self.nodes.items() if self.edges[n]}   # only points we can walk to
        self.get_logger().info(f'Loaded {len(self.nodes)} nodes')

        self.pos = None    # where the wearer is
        self.path = None   # last route we made
        self.route_pub = self.create_publisher(Path, '/route', 10)
        self.create_subscription(Odometry, '/wearer/odom', self.update_position, 10)
        self.create_subscription(PoseStamped, '/goal_pose', self.goal_from_click, 10)  # rviz click
        self.create_subscription(String, '/goal_name', self.goal_from_name, 10)
        self.create_timer(1.0, self.send_route)   # resend every second for late nodes

    def update_position(self, msg):
        first = self.pos is None
        self.pos = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        if first:   # plan once we know where we are
            self.plan()

    def goal_from_click(self, msg):
        self.goal = (msg.pose.position.x, msg.pose.position.y)
        self.plan()

    def goal_from_name(self, msg):
        place = self.find_place(msg.data)
        if place:
            self.goal = place
            self.plan()

    def find_place(self, name):
        place = self.places.get(name.strip().lower())
        if place is None:
            self.get_logger().warn(f'Unknown place "{name}". Try one of: {", ".join(self.places)}')
        return place

    def nearest(self, p):
        # closest graph node to point p
        return min(self.nodes, key=lambda n: math.dist(self.nodes[n], p))

    def a_star(self, start, goal):
        h = lambda n: math.dist(self.nodes[n], self.nodes[goal])   # straight line to goal
        queue = [(h(start), start)]
        cost = {start: 0.0}
        parent = {start: None}
        while queue:
            _, n = heapq.heappop(queue)
            if n == goal:   # walk back through the parents to get the route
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
        if not route:
            self.get_logger().error(f'No route found to {self.goal}')
            return
        # stop at the closest walkable point, the goal itself might be inside a building
        points = [self.pos] + [self.nodes[n] for n in route]

        self.path = Path()
        self.path.header.frame_id = 'map'
        for x, y in points:
            p = PoseStamped()
            p.header.frame_id = 'map'
            p.pose.position.x, p.pose.position.y = x, y
            self.path.poses.append(p)
        self.get_logger().info(f'Route: {len(route)} nodes to goal {self.goal}')
        self.send_route()
        self.draw_in_gazebo(points)

    def send_route(self):
        if self.path:
            self.path.header.stamp = self.get_clock().now().to_msg()
            self.route_pub.publish(self.path)

    def draw_in_gazebo(self, points):
        # gazebo can't read ros topics, so we draw with its marker service
        subprocess.run(GZ_MARKER + ['action: DELETE_ALL ns: "route"'])   # clear old path

        # one green box per segment, turned to face along it
        for i in range(len(points) - 1):
            (x1, y1), (x2, y2) = points[i], points[i + 1]
            length = math.dist((x1, y1), (x2, y2))
            if length < 0.1:
                continue
            yaw = math.atan2(y2 - y1, x2 - x1)
            q = (0, 0, math.sin(yaw / 2), math.cos(yaw / 2))   # a turn as a quaternion
            self.marker(i, 'BOX', ((x1 + x2) / 2, (y1 + y2) / 2, HEIGHT), (length, 3, 0.5), GREEN, q)

        # big red ball where the route ends
        gx, gy = points[-1]
        self.marker(9999, 'SPHERE', (gx, gy, HEIGHT), (10, 10, 10), RED)

    def marker(self, id, shape, pos, size, color, q=(0, 0, 0, 1)):
        req = (f'action: ADD_MODIFY ns: "route" id: {id} type: {shape} '
               f'pose {{position {{x: {pos[0]} y: {pos[1]} z: {pos[2]}}} '
               f'orientation {{x: {q[0]} y: {q[1]} z: {q[2]} w: {q[3]}}}}} '
               f'scale {{x: {size[0]} y: {size[1]} z: {size[2]}}} '
               f'material {{diffuse {{{color}}}}}')
        subprocess.Popen(GZ_MARKER + [req])   # don't wait, so the node doesn't freeze


def main():
    rclpy.init()
    rclpy.spin(RoutePlanner())


if __name__ == '__main__':
    main()
