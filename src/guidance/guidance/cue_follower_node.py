import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Twist


class CueFollower(Node):
    def __init__(self):
        super().__init__('cue_follower')
        self.cue = ''
        self.pub = self.create_publisher(Twist, '/wearer/cmd_vel', 10)
        self.create_subscription(String, '/cue', self.cue_cb, 10)
        self.create_timer(0.1, self.drive)

    def cue_cb(self, msg):
        self.cue = msg.data

    def drive(self):
        cmd = Twist()
        if self.cue.startswith('Obstacle'):
            if 'left' in self.cue:
                cmd.linear.x = 0.3
                cmd.angular.z = -0.5
            elif 'right' in self.cue:
                cmd.linear.x = 0.3
                cmd.angular.z = 0.5
            else:
                cmd.angular.z = -0.5
        elif self.cue == 'go straight':
            cmd.linear.x = 1.0
        elif self.cue == 'turn left':
            cmd.linear.x = 0.3
            cmd.angular.z = 0.2
        elif self.cue == 'turn right':
            cmd.linear.x = 0.3
            cmd.angular.z = -0.2
        elif self.cue == 'turn around':
            cmd.angular.z = 0.2
        self.pub.publish(cmd)


def main():
    rclpy.init()
    rclpy.spin(CueFollower())


if __name__ == '__main__':
    main()
