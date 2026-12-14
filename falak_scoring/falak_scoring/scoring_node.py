"""Practice scoring node. Approximates the judges' scoring so you can test in simulation and on the workshop robot.

Real finals are judged by humans; this node only estimates. It watches:
  /odom                  pose (relative to the pose at run start)
  /scan                  collision proxy: any return closer than `collision_range` ends the run
  /odom                  speed vs. the velocity cap
  /teleop/active         teleop used during the run = manual intervention

Run lifecycle (service-free for simplicity): publish std_msgs/Empty on /scoring/start to arm a run,
and /scoring/stop to end it (the judge stop). Status is published on /scoring/status as JSON in std_msgs/String.

Progress model (proportional): stage 1 = distance covered toward the stage-1 checkpoint,
stage 2 = distance covered from there to the end of the course, stage 3 = integrated run completed
and Falak stopped inside the start zone. Goals come from YAML in the START frame (x forward, y left).
"""
import json
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Empty, String

WEIGHTS = {'stage1': 15, 'stage2': 25, 'stage3': 35}


class Scoring(Node):
    def __init__(self):
        super().__init__('scoring_node')
        d = self.declare_parameter
        d('velocity_cap', 0.5)
        d('cap_grace_s', 0.3)
        d('collision_range', 0.18)       # metres from the lidar; tune to your footprint
        d('stage1_goal', [3.0, 0.0])
        d('stage2_goal', [8.0, 0.0])
        d('start_zone_radius', 0.6)
        d('stop_speed', 0.03)
        g = self.get_parameter
        self.cap = g('velocity_cap').value
        self.running = False
        self.ended = None                 # reason string once the run ends
        self.origin = None                # (x, y, yaw) of the run start
        self.rel = (0.0, 0.0)
        self.speed = 0.0
        self.over_since = None
        self.manual = False
        self.s1 = self.s2 = 0.0
        self.s3_done = False
        self.stage_frac = {'stage1': 0.0, 'stage2': 0.0, 'stage3': 0.0}
        self.latest_odom = None
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Bool, '/teleop/active', lambda m: setattr(self, 'manual', m.data), 10)
        self.create_subscription(Empty, '/scoring/start', self.on_start, 10)
        self.create_subscription(Empty, '/scoring/stop', lambda _: self.end('stopped by judge'), 10)
        self.pub = self.create_publisher(String, '/scoring/status', 10)
        self.create_timer(0.2, self.report)

    def end(self, reason):
        if self.running and self.ended is None:
            self.ended = reason
            self.get_logger().warn(f'RUN ENDED: {reason}')

    def on_start(self, _):
        if self.latest_odom is None:
            self.get_logger().error('No /odom yet; cannot start a run')
            return
        self.origin = self.latest_odom
        self.running, self.ended, self.s3_done, self.over_since = True, None, False, None
        self.stage_frac = {k: 0.0 for k in WEIGHTS}
        self.get_logger().info('Run armed')

    def on_scan(self, m):
        if not self.running or self.ended:
            return
        lo = max(m.range_min, 0.02)
        close = [r for r in m.ranges if math.isfinite(r) and lo < r < self.get_parameter('collision_range').value]
        if close:
            self.end('touched a wall or obstacle (scan proxy)')

    def on_odom(self, m):
        x, y = m.pose.pose.position.x, m.pose.pose.position.y
        q = m.pose.pose.orientation
        yaw = 2 * math.atan2(q.z, q.w)
        self.latest_odom = (x, y, yaw)
        self.speed = math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y)
        if not self.running or self.ended or self.origin is None:
            return
        ox, oy, oyaw = self.origin
        dx, dy = x - ox, y - oy
        c, s = math.cos(-oyaw), math.sin(-oyaw)
        self.rel = (c * dx - s * dy, s * dx + c * dy)   # pose in the start frame
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.speed > self.cap:
            self.over_since = self.over_since or now
            if now - self.over_since > self.get_parameter('cap_grace_s').value:
                self.end('exceeded the velocity cap')
        else:
            self.over_since = None
        if self.manual:
            self.end('manual intervention')
        self.update_progress()

    def update_progress(self):
        g = self.get_parameter
        g1, g2 = g('stage1_goal').value, g('stage2_goal').value
        x, y = self.rel
        d1 = math.hypot(g1[0], g1[1])
        self.stage_frac['stage1'] = max(self.stage_frac['stage1'], min(1.0, (x * g1[0] + y * g1[1]) / (d1 * d1))) if d1 else 1.0
        if self.stage_frac['stage1'] >= 0.98:
            seg = (g2[0] - g1[0], g2[1] - g1[1])
            ln = math.hypot(*seg)
            along = ((x - g1[0]) * seg[0] + (y - g1[1]) * seg[1]) / (ln * ln) if ln else 1.0
            self.stage_frac['stage2'] = max(self.stage_frac['stage2'], max(0.0, min(1.0, along)))
        if self.stage_frac['stage2'] >= 0.98 and math.hypot(x, y) < g('start_zone_radius').value \
                and self.speed < g('stop_speed').value:
            self.s3_done = True
            self.stage_frac['stage3'] = 1.0
            self.end('finished: stopped in the start zone')
        elif self.stage_frac['stage2'] >= 0.98:   # partial credit for the way back
            ret = 1.0 - min(1.0, math.hypot(x, y) / max(math.hypot(*g2), 1e-6))
            self.stage_frac['stage3'] = max(self.stage_frac['stage3'], 0.9 * ret)

    def report(self):
        pts = {k: round(WEIGHTS[k] * v, 2) for k, v in self.stage_frac.items()}
        self.pub.publish(String(data=json.dumps({
            'running': self.running and self.ended is None, 'ended': self.ended,
            'pose_in_start_frame': [round(self.rel[0], 2), round(self.rel[1], 2)],
            'speed': round(self.speed, 3), 'stage_points': pts, 'estimated_run_points': round(sum(pts.values()), 2),
            'note': 'Behavior tree, explanation and consistency points are judged separately.'})))


def main():
    rclpy.init()
    rclpy.spin(Scoring())
    rclpy.shutdown()
