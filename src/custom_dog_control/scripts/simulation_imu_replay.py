#!/usr/bin/env python3
"""Fortress-only bridge. Keep truth independent of 400 Hz sensor residuals."""
import math
import os
import sys
import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


class ImuReplay(Node):
    def __init__(self, path, jump):
        super().__init__('simulation_imu_replay')
        self.residual = np.load(path, allow_pickle=False)
        self.jump = jump
        self.start = self.previous = self.slot = self.last_index = None
        self.pub = self.create_publisher(Imu, '/imu', 10)
        self.sub = self.create_subscription(Imu, '/fortress/imu_raw', self.receive, qos_profile_sensor_data)

    def receive(self, msg):
        ns = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if self.previous is None or ns < self.previous:
            self.start, self.slot, self.last_index = ns, None, None
        if ns == self.previous:
            return
        self.previous = ns
        elapsed = ns-self.start
        index = elapsed // 2_500_000
        if index == self.last_index:
            return
        self.last_index = index
        pair = index // 2
        row = self.residual[index % len(self.residual)]
        if pair != self.slot:
            self.slot = pair
            q = msg.orientation
            error = self.residual[(2*pair) % len(self.residual), 6:].copy()
            if self.jump and pair == 2000:
                error[2] += math.radians(4.30)
            r = Rotation.from_quat([q.x,q.y,q.z,q.w]) * Rotation.from_rotvec(error)
            self.quaternion = r.as_quat().tolist()
            self.stamp = msg.header.stamp
        msg.header.stamp = self.stamp
        q = msg.orientation
        q.x,q.y,q.z,q.w = self.quaternion
        for vec, delta in ((msg.angular_velocity,row[:3]), (msg.linear_acceleration,row[3:6])):
            vec.x += float(delta[0])
            vec.y += float(delta[1])
            vec.z += float(delta[2])
        self.pub.publish(msg)


if __name__ == '__main__':
    if (os.environ.get('ROS_LOCALHOST_ONLY') != '1' or
            not 80 <= int(os.environ.get('ROS_DOMAIN_ID', '-1')) <= 120):
        raise ValueError('measurement replay requires localhost-only DDS and isolated ROS domain 80–120')
    rclpy.init()
    node = ImuReplay(sys.argv[1], sys.argv[2]=='jump')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
