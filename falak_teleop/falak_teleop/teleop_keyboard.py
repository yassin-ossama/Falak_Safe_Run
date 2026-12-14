"""Keyboard teleop -> /cmd_vel (clamped to max_linear). Run in its own terminal:  ros2 run falak_teleop teleop_keyboard

w/s: forward/back   a/d: turn left/right   space: stop   q: quit
Also publishes /teleop/active (Bool) so the scoring node can flag manual intervention.
A key press moves the robot until the next key; press space to stop. Quitting sends a zero command.
"""
import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

KEYS = {'w': (1, 0), 's': (-1, 0), 'a': (0, 1), 'd': (0, -1), ' ': (0, 0)}


def main():
    rclpy.init()
    node = rclpy.create_node('teleop_keyboard')
    node.declare_parameter('linear', 0.3)
    node.declare_parameter('angular', 0.6)
    node.declare_parameter('max_linear', 0.45)
    lin, ang = node.get_parameter('linear').value, node.get_parameter('angular').value
    lin = min(lin, node.get_parameter('max_linear').value)
    pub = node.create_publisher(Twist, '/cmd_vel', 10)
    active = node.create_publisher(Bool, '/teleop/active', 10)
    settings = termios.tcgetattr(sys.stdin)
    print(__doc__)
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            if select.select([sys.stdin], [], [], 0.1)[0]:
                k = sys.stdin.read(1)
                if k == 'q':
                    break
                if k in KEYS:
                    m = Twist()
                    m.linear.x, m.angular.z = KEYS[k][0] * lin, KEYS[k][1] * ang
                    pub.publish(m)
                    active.publish(Bool(data=(k != ' ')))
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        pub.publish(Twist())
        active.publish(Bool(data=False))
        node.destroy_node()
        rclpy.shutdown()
