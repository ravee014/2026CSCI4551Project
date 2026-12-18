import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as point_cloud2
import std_msgs.msg as std_msg
import math


class ObstacleMonitor(Node):

    def __init__(self):
        super().__init__('obstacle_monitor')

        self.declare_parameter('min_x', 0.2)  # ignore small range right in front of sensor
        self.declare_parameter('danger_forward', 1.5) # estimated distance a white cane covers 
        self.declare_parameter('max_y', 0.8)  # half-width of path ahead (meters)
        self.declare_parameter('min_y', 0.2)  # half-width of path ahead (meters)
        self.declare_parameter('x_reading', 0.0)  # x
        self.declare_parameter('y_reading', 0.0)  # y
        self.closest_dist = None
        self.x_reading = 0.0
        self.y_reading = 0.0

        self.sub = self.create_subscription(
            PointCloud2,'/wearer/scan_points',
            self.pointcloud_callback,10
            )   #subscribes this node to /wearer/scan_points, whenever a message arrives call pointcloud_callback
        
        
        self.pub = self.create_publisher(std_msg.String, '/wearer/warning_msg', 10) #create publisher
        self.timer = self.create_timer(0.5, self.publishing_callback) #check to see if we need to publish every 0.5 seconds
        
        

    def pointcloud_callback(self, msg: PointCloud2):
        danger_dist = self.get_parameter('danger_forward').value
        min_x = self.get_parameter('min_x').value
        max_y = self.get_parameter('max_y').value
        min_y = self.get_parameter('min_y').value
        self.closest_dist = None


        # Read x,y,z points from the message
        for x, y, z in point_cloud2.read_points(
            msg, field_names=('x', 'y', 'z'), skip_nans=True
        ):
            if x < 0:  # if x reading is somehow beind you, discard reading
                continue
            if x < min_x and (abs(y)) < min_y: #if point is too close around user, ignore
                continue
            if abs(y) > max_y or x > danger_dist: #if point if too far off to the side or too far ahead
                continue

            dist = (x * x + y * y) ** 0.5
            if self.closest_dist is None or dist < self.closest_dist:
                self.closest_dist = dist
                self.x_reading = x # set x
                self.y_reading = y # set x

            
    def publishing_callback(self):
    	if self.closest_dist is not None:
            x_reading = self.x_reading
            y_reading = self.y_reading
            angle = math.atan2(y_reading, x_reading)
            msg = std_msg.String()
            if abs(angle) < (math.pi)/8:  # roughly in front of you case    
                msg.data = f'Obstacle ahead {self.closest_dist:.2f} meters away'
                self.pub.publish(msg)
            elif abs(angle) < (math.pi)/4: # slightly to your sides
                if angle > 0: # to your left
                    msg.data = f'Obstacle slightly to your left, {self.closest_dist:.2f} meters away'
                    self.pub.publish(msg)
                else: # to your right
                    msg.data = f'Obstacle slightly to your right, {self.closest_dist:.2f} meters away'
                    self.pub.publish(msg)
            elif abs(angle) < (math.pi)/2: # slightly to your sides
                if angle > 0: # to your left
                    msg.data = f'Obstacle on your left, {self.closest_dist:.2f} meters away'
                    self.pub.publish(msg)
                else: # to your right
                    msg.data = f'Obstacle on your right, {self.closest_dist:.2f} meters away'
                    self.pub.publish(msg)
        return

            


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleMonitor()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()