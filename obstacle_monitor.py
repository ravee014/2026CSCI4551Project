import rclpy
from rclpy.node import Node
import sensor_msgs.msg.PointCloud2 as PointCloud2
import sensor_msgs_py.point_cloud2 as point_cloud2
import std_msgs.msg as std_msg


class ObstacleMonitor(Node):

    def __init__(self):
        super().__init__('obstacle_monitor')

        self.declare_parameter('min_x', 0.2)  # ignore small range right in front of sensor
        self.declare_parameter('danger_forward', 1.5) # estimated distance a white cane covers 
        self.declare_parameter('max_y', 0.8)  # half-width of path ahead (meters)

        self.sub = self.create_subscription(
            PointCloud2,'/wearer/scan_points',
            self.pointcloud_callback,10
            )   #subscribes this node to /wearer/scan_points, whenever a message arrives call pointcloud_callback
        
        
        self.pub = self.create_publisher(std_msg.String, '/wearer/warning_msg', 10) #create publisher
        self.timer = self.create_timer(0.5, self.publishing_callback) #check to see if we need to publish every 0.5 seconds
        self.declare_parameter('closest_dist', None)
        
        

    def pointcloud_callback(self, msg: PointCloud2):
        danger_dist = self.get_parameter('danger_forward').value
        min_x = self.get_parameter('min_x').value
        max_y = self.get_parameter('max_y').value

        self.closest_dist = None

        # Read (x, y, z) points from the message
        for x, y, z in point_cloud2.read_points(
            msg, field_names=('x', 'y', 'z'), skip_nans=True
        ):
        	
            if x < min_x or x > danger_dist: #if point is too close in front or too far ahead, ignore
                continue
            if abs(y) > max_y: #if point if too far off to the side
                continue

            dist = (x * x + y * y) ** 0.5
            if self.closest_dist is None or dist < self.closest_dist:
                self.closest_dist = dist
            
    def publishing_callback(self):
    	if self.closest_dist is not None:
    		msg = std_msg.String()
    		msg.data = f'Obstacle ahead at {self.closest_dist:.2f} m!'
    		self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleMonitor()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()