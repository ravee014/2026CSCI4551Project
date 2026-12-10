import subprocess
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class AudioCue(Node):
    def __init__(self):
        super().__init__('audio_cue')
        self.create_subscription(String, '/cue', self.cue_cb, 10)
        self.create_subscription(String, '/wearer/warning_msg', self.cue_cb, 10)

    def cue_cb(self, msg):
        self.get_logger().info(msg.data)
        try:
            subprocess.Popen(['spd-say', msg.data])
        except FileNotFoundError:
            self.get_logger().warn('spd-say is not installed, only printing the cue')


def main():
    rclpy.init()
    rclpy.spin(AudioCue())


if __name__ == '__main__':
    main()
