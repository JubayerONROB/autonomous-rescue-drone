#!/usr/bin/env python3
"""
Example ROS 2 (rclpy) ground-station node for the web simulator.

1. Start rosbridge:   ros2 launch rosbridge_server rosbridge_websocket_launch.xml
2. In the web app:    click "Connect ROS" (ws://localhost:9090)
3. Run this node:     python3 rescue_gcs_node.py

It listens to the simulator's bridged topics and sends commands back:
    ros2 topic pub --once /rescue/cmd std_msgs/msg/String "{data: start}"
Commands understood by the drone: start, hold, resume, rtl, land.
"""
import json

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, PointStamped
from sensor_msgs.msg import BatteryState, NavSatFix
from std_msgs.msg import String


class RescueGcs(Node):
    def __init__(self):
        super().__init__('rescue_gcs')
        self.cmd = self.create_publisher(String, '/rescue/cmd', 10)
        self.create_subscription(PoseStamped, '/sim/drone/pose', self.on_pose, 10)
        self.create_subscription(NavSatFix, '/sim/drone/gps/fix', self.on_fix, 10)
        self.create_subscription(BatteryState, '/sim/drone/battery', self.on_battery, 10)
        self.create_subscription(String, '/sim/mission/state', self.on_state, 10)
        self.create_subscription(PointStamped, '/sim/rescue/survivors', self.on_survivor, 10)
        self.state = None
        self.low_battery_sent = False
        self.survivors = []
        self.create_timer(5.0, self.report)

    def on_pose(self, msg):
        self.pose = msg.pose.position

    def on_fix(self, msg):
        self.fix = msg

    def on_battery(self, msg):
        self.battery = msg
        # example of an external supervisor decision: force RTL below 25 %
        if msg.percentage < 0.25 and not self.low_battery_sent and self.state in ('SEARCH', 'INVESTIGATE'):
            self.get_logger().warn('GCS policy: battery < 25 % -> commanding RTL')
            self.cmd.publish(String(data='rtl'))
            self.low_battery_sent = True

    def on_state(self, msg):
        self.state = json.loads(msg.data).get('state')

    def on_survivor(self, msg):
        p = msg.point
        self.survivors.append((p.x, p.y))
        self.get_logger().info(f'Survivor geo-tag #{len(self.survivors)} at ENU ({p.x:.1f}, {p.y:.1f})')

    def report(self):
        pos = getattr(self, 'pose', None)
        bat = getattr(self, 'battery', None)
        parts = [f'state={self.state}']
        if pos:
            parts.append(f'pos=({pos.x:.1f},{pos.y:.1f},{pos.z:.1f})')
        if bat:
            parts.append(f'battery={bat.percentage * 100:.0f}% {bat.voltage:.1f}V')
        parts.append(f'survivors={len(self.survivors)}')
        self.get_logger().info(' '.join(parts))


def main():
    rclpy.init()
    node = RescueGcs()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
