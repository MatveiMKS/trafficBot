"""Nœud ROS2 anti-collision : un par robot, avec son seul LiDAR (robots_lidar.py).

Entrées : scan, odom, decision/state, traffic/junction_ahead, traffic/at_intersection.
Sorties, à chaque scan (les mêmes que le nœud `flotte`, qui lit les poses Gazebo) :

    flotte/robot_devant  std_msgs/Float32  distance au robot devant (m), -1 si aucun
    flotte/ceder         std_msgs/Bool     un robot occupe l'intersection ou y arrive
    flotte/face_a_face   std_msgs/Bool     bloqués face à face : faire demi-tour
"""

import math
from dataclasses import fields

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32, String

from trafficbot_decision.robots_lidar import (AntiCollision, ParametresLidar,
                                              chercher_robots)


class RobotsLidar(Node):

    def __init__(self):
        super().__init__('robots_lidar')
        defauts = ParametresLidar()
        for c in fields(defauts):
            self.declare_parameter(c.name, getattr(defauts, c.name))
        self.p = ParametresLidar(**{c.name: self.get_parameter(c.name).value
                                    for c in fields(defauts)})
        self.regles = AntiCollision(self.p)
        self.pose = None
        self.rotation = 0.0
        self.etat = ''
        self.entree = False
        self.dans_intersection = False
        self.dernier = None

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_devant = self.create_publisher(Float32, 'flotte/robot_devant', 10)
        self.pub_ceder = self.create_publisher(Bool, 'flotte/ceder', 10)
        self.pub_face = self.create_publisher(Bool, 'flotte/face_a_face', 10)
        self.create_subscription(Odometry, 'odom', self.cb_odom, 10)
        self.create_subscription(String, 'decision/state',
                                 lambda m: setattr(self, 'etat', m.data), latched)
        self.create_subscription(Bool, 'traffic/junction_ahead',
                                 lambda m: setattr(self, 'entree', m.data), 10)
        self.create_subscription(Bool, 'traffic/at_intersection',
                                 lambda m: setattr(self, 'dans_intersection', m.data), 10)
        self.create_subscription(LaserScan, 'scan', self.cb_scan, qos_profile_sensor_data)
        self.get_logger().info(
            f'Anti-collision LiDAR prêt (face à face : {self.p.delai_face_a_face:.0f} s)')

    def cb_odom(self, msg):
        pos, q = msg.pose.pose.position, msg.pose.pose.orientation
        cap = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (pos.x, pos.y, cap)
        self.rotation = msg.twist.twist.angular.z

    def cb_scan(self, msg):
        if self.pose is None:
            return
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        amas = chercher_robots(msg.ranges, msg.angle_min, msg.angle_increment,
                               msg.range_max, self.p)
        c = self.regles.calculer(t, amas, self.pose, self.etat, self.entree,
                                 self.dans_intersection, self.rotation)
        self.pub_devant.publish(Float32(
            data=-1.0 if c.robot_devant is None else float(c.robot_devant)))
        self.pub_ceder.publish(Bool(data=c.ceder))
        self.pub_face.publish(Bool(data=c.face_a_face))
        resume = (c.robot_devant is not None, c.ceder, c.face_a_face)
        if resume != self.dernier:
            self.dernier = resume
            devant = 'aucun' if c.robot_devant is None else f'{c.robot_devant:.2f} m'
            self.get_logger().info(
                f'robot devant : {devant}, céder={c.ceder}, face à face={c.face_a_face}')


def main(args=None):
    rclpy.init(args=args)
    node = RobotsLidar()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
