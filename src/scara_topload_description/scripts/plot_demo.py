#!/usr/bin/env python3
"""Animate the A4 edge through Gazebo position topics."""
import argparse
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

import scara_kinematics as k

JOINTS=('shoulder_pan','elbow_pan','pen_lift')


class PlotDemo(Node):
    def __init__(self):
        super().__init__('scara_topload_demo')
        self.home=k.ik(*k.HOME)
        self.ready=False
        self.outputs=[self.create_publisher(Float64,f'/scara_topload/{name}/cmd_pos',10) for name in JOINTS]
        self.feedback=self.create_subscription(JointState,'/scara_topload/joint_states',self.on_state,qos_profile_sensor_data)

    def on_state(self,message):
        self.ready=set(JOINTS).issubset(message.name)

    def wait_until_ready(self):
        deadline=time.monotonic()+25
        while rclpy.ok() and time.monotonic()<deadline:
            if self.ready and all(p.get_subscription_count() for p in self.outputs):
                return
            rclpy.spin_once(self,timeout_sec=.1)
        raise RuntimeError('Gazebo joint feedback or command bridge is unavailable')

    def send(self,xy,lift=0):
        q1,q2=k.ik(*xy,lift=lift)
        values=(q1-self.home[0],q2-self.home[1],lift)
        for output,value in zip(self.outputs,values):
            output.publish(Float64(data=float(value)))

    def settle(self,duration=.75):
        until=time.monotonic()+duration
        while rclpy.ok() and time.monotonic()<until:
            rclpy.spin_once(self,timeout_sec=min(.05,max(0,until-time.monotonic())))

    def segment(self,start,end,lift):
        count=max(1,math.ceil(math.dist(start,end)/4))
        for index in range(1,count+1):
            if not rclpy.ok():
                return
            xy=tuple(a+(b-a)*index/count for a,b in zip(start,end))
            self.send(xy,lift)
            self.settle(.05)

    def run(self,pen_down):
        self.wait_until_ready()
        up=math.radians(k.LIFT_DEG)
        corners=((k.A4_X0,k.A4_Y0),(k.A4_X1,k.A4_Y0),(k.A4_X1,k.A4_Y1),(k.A4_X0,k.A4_Y1))
        self.send(k.HOME,up)
        self.settle()
        self.segment(k.HOME,corners[0],up)
        if pen_down:
            self.send(corners[0])
            self.settle()
        for a,b in zip(corners,(*corners[1:],corners[0])):
            self.segment(a,b,0 if pen_down else up)
        self.send(corners[0],up)
        self.settle()
        self.segment(corners[0],k.HOME,up)
        self.settle()
        self.send(k.HOME)
        self.settle()
        self.get_logger().info('A4 contour complete. Robot returned to CAD home.')


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--pen-down',action='store_true',help='lower the marker on the A4 contour')
    args=parser.parse_args()
    rclpy.init(args=[])
    node=PlotDemo()
    try:
        node.run(args.pen_down)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=='__main__':
    main()
