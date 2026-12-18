# route_planner (Person 2)

Finds a walking route across the UMN campus, from where the wearer is to where they want to go.

## What it does
1. Loads the campus walking paths as a graph (7,956 points)
2. Uses only paths that stay at least 1.2 m away from building walls
3. Gets the wearer's position from `/wearer/odom`
4. Takes a goal: an RViz click, a place name, or `goal_x`/`goal_y` at launch
5. Knows 10 campus places by name (Keller Hall, Lind Hall, Coffman, ...) from `places.csv`
6. Snaps the wearer and the goal to their closest path points
7. Runs A* to find the shortest route (straight-line distance as the guess)
8. Ends the route at the closest point the wearer can actually reach
9. Publishes the route on `/route` and re-sends it every second (guidance uses it)
10. Draws the route in Gazebo: a green path and a red ball where it ends

## Diagram
```
                 /wearer/odom (Odometry)  ──┐
  RViz click ──> /goal_pose (PoseStamped) ──┼──>  ┌─────────────────────────────┐
  place name ──> /goal_name (String)      ──┘     │        RoutePlanner         │
                                                  ├─────────────────────────────┤
  campus_sim/data/route_graph_nodes.csv ───────>  │ nodes  {id: (x, y)}         │
  clean_edges.csv ─────────────────────────────>  │ edges  {id: [neighbors]}    │
  places.csv ──────────────────────────────────>  │ places {name: (x, y)}       │
                                                  │ pos, goal, path             │
                                                  ├─────────────────────────────┤
                                                  │ update_position(msg)        │
                                                  │ goal_from_click(msg)        │
                                                  │ goal_from_name(msg)         │
                                                  │ find_place(name)            │
                                                  │ nearest(p)                  │
                                                  │ a_star(start, goal)         │
                                                  │ plan()                      │
                                                  │ send_route()   (every 1 s)  │
                                                  │ draw_in_gazebo(points)      │
                                                  │ marker(...)                 │
                                                  └──────┬───────────────┬──────┘
                                                         │               │
                                       /route (nav_msgs/Path)     gz marker service
                                         frame: map                (green path,
                                         -> guidance               red ball)
```

## Run it
```bash
# build (from the workspace folder that has src/)
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash

# terminal 1: the simulation
ros2 launch campus_sim sim.launch.py

# terminal 2: the planner (default goal, or pick a place)
ros2 run route_planner route_planner
ros2 run route_planner route_planner --ros-args -p goal_name:="Keller Hall"

# terminal 3: change the goal while it's running
ros2 topic pub --once /goal_name std_msgs/msg/String "data: 'Lind Hall'"
ros2 topic echo /route --once
```

You should see `Loaded 7956 nodes` and `Route: 26 nodes to goal (300.0, 100.0)`.

## Files
- `route_planner/route_planner_node.py`: the node
- `places.csv`: place names and their (x, y)
- `clean_edges.csv`: the walkable paths, made once with `python3 make_clean_edges.py ../campus_sim`
