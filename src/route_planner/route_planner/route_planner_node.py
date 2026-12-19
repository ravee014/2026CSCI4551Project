import csv, heapq, math, os, subprocess
import rclpy
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String

HEIGHT = 1.0      # draw the path this far above the ground (m)
PIECE = 20        # cut the drawn path into pieces this long (m) so it follows the hills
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

        # ground heights, the terrain mesh is a 65 x 65 grid of points
        pts = []
        for line in open(os.path.join(sim, 'models', 'umn_campus', 'meshes', 'terrain.obj')):
            if line.startswith('v '):
                pts.append([float(v) for v in line.split()[1:4]])
        self.x0 = min(p[0] for p in pts)
        self.y0 = min(p[1] for p in pts)
        self.dx = (max(p[0] for p in pts) - self.x0) / 64   # size of one grid square
        self.dy = (max(p[1] for p in pts) - self.y0) / 64
        self.height = {}   # (column, row) -> z
        for x, y, z in pts:
            self.height[round((x - self.x0) / self.dx), round((y - self.y0) / self.dy)] = z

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

    def ground_z(self, x, y):
        # find the grid square (x, y) is in and blend its 4 corner heights
        i, j = (x - self.x0) / self.dx, (y - self.y0) / self.dy
        a, b = int(i), int(j)
        fx, fy = i - a, j - b   # how far across the square (0 to 1)
        h = self.height
        return (h[a, b] * (1 - fx) * (1 - fy) + h[a + 1, b] * fx * (1 - fy)
                + h[a, b + 1] * (1 - fx) * fy + h[a + 1, b + 1] * fx * fy)

    def draw_in_gazebo(self, points):
        # gazebo can't read ros topics, so we draw with its marker service
        subprocess.run(GZ_MARKER + ['action: DELETE_ALL ns: "route"'])   # clear old path

        # cut long segments into short pieces so the path can follow the hills
        pts = [points[0]]
        for (x1, y1), (x2, y2) in zip(points, points[1:]):
            n = max(1, int(math.dist((x1, y1), (x2, y2)) // PIECE))
            for k in range(1, n + 1):
                pts.append((x1 + (x2 - x1) * k / n, y1 + (y2 - y1) * k / n))

        # one green box per piece, sitting on the ground, turned and tilted to lie along it
        for i in range(len(pts) - 1):
            (x1, y1), (x2, y2) = pts[i], pts[i + 1]
            flat = math.dist((x1, y1), (x2, y2))
            if flat < 0.1:
                continue
            z1 = self.ground_z(x1, y1) + HEIGHT
            z2 = self.ground_z(x2, y2) + HEIGHT
            yaw = math.atan2(y2 - y1, x2 - x1)     # turn to face along the path
            pitch = -math.atan2(z2 - z1, flat)     # tilt with the slope
            # turn + tilt combined into one quaternion (what gazebo wants)
            q = (-math.sin(yaw / 2) * math.sin(pitch / 2),
                 math.cos(yaw / 2) * math.sin(pitch / 2),
                 math.sin(yaw / 2) * math.cos(pitch / 2),
                 math.cos(yaw / 2) * math.cos(pitch / 2))
            length = math.dist((x1, y1, z1), (x2, y2, z2))
            self.marker(i, 'BOX', ((x1 + x2) / 2, (y1 + y2) / 2, (z1 + z2) / 2), (length, 3, 0.3), GREEN, q)

        # big red ball on the ground where the route ends
        gx, gy = points[-1]
        self.marker(9999, 'SPHERE', (gx, gy, self.ground_z(gx, gy) + 5), (10, 10, 10), RED)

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
