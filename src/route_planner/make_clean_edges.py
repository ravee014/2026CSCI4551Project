# run this once to make clean_edges.csv (the node doesn't run it)
#   python3 make_clean_edges.py ../campus_sim
#
# some paths in the campus map go through buildings or right next to a wall,
# so we throw those out and keep only the biggest connected set of paths
import csv, math, sys

GAP = 1.2   # paths must stay this far from walls (m)
sim = sys.argv[1] if len(sys.argv) > 1 else '../campus_sim'


def dist_to_line(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    if dx == 0 and dy == 0:
        return math.dist(p, a)
    t = ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy)
    t = max(0, min(1, t))
    return math.dist(p, (a[0] + t * dx, a[1] + t * dy))


def lines_cross(a, b, c, d):
    side = lambda p, q, r: (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    return side(a, b, c) * side(a, b, d) < 0 and side(c, d, a) * side(c, d, b) < 0


def squares(a, b):
    # which 20 m grid squares a line from a to b touches (with a little extra)
    for i in range(int((min(a[0], b[0]) - 2) // 20), int((max(a[0], b[0]) + 2) // 20) + 1):
        for j in range(int((min(a[1], b[1]) - 2) // 20), int((max(a[1], b[1]) + 2) // 20) + 1):
            yield (i, j)


# 1. read the walls. a wall is a building face that only has 2 different (x, y) corners
points, walls = [], []
for line in open(sim + '/models/umn_campus/meshes/buildings.obj'):
    parts = line.split()
    if not parts:
        continue
    if parts[0] == 'v':
        points.append((float(parts[1]), float(parts[2])))
    if parts[0] == 'f':
        corners = []
        for p in parts[1:]:
            xy = points[int(p.split('/')[0]) - 1]
            if xy not in corners:
                corners.append(xy)
        if len(corners) == 2:
            walls.append(corners)

# put each wall in the grid squares it touches, so we only check nearby walls
grid = {}
for a, b in walls:
    for sq in squares(a, b):
        grid.setdefault(sq, []).append((a, b))

# 2. keep a path only if it doesn't cross or come close to any wall
nodes = {}
for row in csv.DictReader(open(sim + '/data/route_graph_nodes.csv')):
    nodes[int(row['id'])] = (float(row['x']), float(row['y']))

good = set()
for row in csv.DictReader(open(sim + '/data/route_graph_edges.csv')):
    u, v = sorted((int(row['u']), int(row['v'])))
    a, b = nodes[u], nodes[v]
    ok = True
    for sq in squares(a, b):
        for c, d in grid.get(sq, []):
            gap = min(dist_to_line(a, c, d), dist_to_line(b, c, d), dist_to_line(c, a, b), dist_to_line(d, a, b))
            if lines_cross(a, b, c, d) or gap < GAP:
                ok = False
    if ok:
        good.add((u, v))

# 3. find the biggest group of connected points, so A* can always find a route
neighbors = {}
for u, v in good:
    neighbors.setdefault(u, []).append(v)
    neighbors.setdefault(v, []).append(u)

seen, biggest = set(), set()
for start in neighbors:
    if start in seen:
        continue
    group, todo = {start}, [start]
    seen.add(start)
    while todo:
        n = todo.pop()
        for m in neighbors[n]:
            if m not in seen:
                seen.add(m)
                group.add(m)
                todo.append(m)
    if len(group) > len(biggest):
        biggest = group

# 4. save it
kept = sorted((u, v) for u, v in good if u in biggest)
with open('clean_edges.csv', 'w') as f:
    f.write('u,v\n')
    for u, v in kept:
        f.write(f'{u},{v}\n')
print(f'kept {len(kept)} paths, {len(biggest)} of {len(nodes)} points')
