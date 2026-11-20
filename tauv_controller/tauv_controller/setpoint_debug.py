#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point, AccelStamped


class point_debug(Node):

    def __init__(self):
        super().__init__('odom_to_marker')

        self.declare_parameter('point_topic', '/setpoint')
        self.declare_parameter('point_accel_topic', '/setpoint/accel')
        self.declare_parameter('point_viz_topic', '/setpoint_viz')
        self.declare_parameter('pos_diameter', 0.07)
        self.declare_parameter('vector_diameter', 0.05)

        # subscribe topics
        point_topic = self.get_parameter('point_topic').value
        point_accel_topic = self.get_parameter('point_accel_topic').value
        self.point_sub = self.create_subscription(Odometry, point_topic, self.point_callback, 10)
        # if (point_accel_topic != None):
        self.acc_sub = self.create_subscription(AccelStamped, point_accel_topic, self.point_accel_callback, 10)

        # publish topics
        point_viz_topic = self.get_parameter('point_viz_topic').value
        self.point_viz_pub = self.create_publisher(MarkerArray, point_viz_topic, 10)

        # display parameters
        self.sphere_diameter = self.get_parameter('pos_diameter').value
        self.arrow_diameter = self.get_parameter('vector_diameter').value

        # message variables
        self.point_msg = None
        self.point_accel_msg = None

        self._timer = self.create_timer(0.05, self.point_pub)

    def point_callback(self, msg):
        self.point_msg = msg

    def point_accel_callback(self, msg):
        self.point_accel_msg = msg

    def point_pub(self):
        if (self.point_msg == None):
            return

        pos = self.point_msg.pose.pose.position
        vel = self.point_msg.twist.twist.linear

        frame_id = self.point_msg.header.frame_id
        stamp = self.point_msg.header.stamp

        markers = MarkerArray()

        # Position sphere
        pos_sphere = Marker()
        pos_sphere.header.frame_id = frame_id
        pos_sphere.header.stamp = stamp
        pos_sphere.ns = 'point'
        pos_sphere.id = 0
        pos_sphere.type = Marker.SPHERE
        pos_sphere.action = Marker.ADD

        pos_sphere.pose.position = pos
        pos_sphere.pose.orientation.w = 1.0

        pos_sphere.scale.x = self.sphere_diameter
        pos_sphere.scale.y = self.sphere_diameter
        pos_sphere.scale.z = self.sphere_diameter

        pos_sphere.color.r = 0.0
        pos_sphere.color.g = 1.0
        pos_sphere.color.b = 0.0
        pos_sphere.color.a = 1.0

        markers.markers.append(pos_sphere)

        # Velocity arrow
        vel_arrow = Marker()
        vel_arrow.header.frame_id = frame_id
        vel_arrow.header.stamp = stamp
        vel_arrow.ns = 'velocity'
        vel_arrow.id = 1
        vel_arrow.type = Marker.ARROW
        vel_arrow.action = Marker.ADD

        pos_point = Point()
        pos_point.x = pos.x
        pos_point.y = pos.y
        pos_point.z = pos.z

        vel_point = Point()
        vel_point.x = pos_point.x + vel.x
        vel_point.y = pos_point.y + vel.y
        vel_point.z = pos_point.z + vel.z

        vel_arrow.points = [pos_point, vel_point]

        vel_arrow.scale.x = self.arrow_diameter  # Shaft diameter
        vel_arrow.scale.y = self.arrow_diameter * 1.5  # Head diameter
        vel_arrow.scale.z = self.arrow_diameter * 1.0  # Head length

        vel_arrow.color.r = 0.0
        vel_arrow.color.g = 1.0
        vel_arrow.color.b = 0.0
        vel_arrow.color.a = 1.0

        markers.markers.append(vel_arrow)

        if (self.point_accel_msg == None):
            self.point_viz_pub.publish(markers)
            return

        acc = self.point_accel_msg.accel.linear

        # Acceleration arrow
        acc_arrow = Marker()
        acc_arrow.header.frame_id = frame_id
        acc_arrow.header.stamp = stamp
        acc_arrow.ns = 'acceleration'
        acc_arrow.id = 1
        acc_arrow.type = Marker.ARROW
        acc_arrow.action = Marker.ADD

        acc_point = Point()
        acc_point.x = vel_point.x + acc.x
        acc_point.y = vel_point.y + acc.y
        acc_point.z = vel_point.z + acc.z

        acc_arrow.points = [vel_point, acc_point]

        acc_arrow.scale.x = self.arrow_diameter  # Shaft diameter
        acc_arrow.scale.y = self.arrow_diameter * 1.5  # Head diameter
        acc_arrow.scale.z = self.arrow_diameter * 1.0  # Head length

        acc_arrow.color.r = 1.0
        acc_arrow.color.g = 0.0
        acc_arrow.color.b = 0.0
        acc_arrow.color.a = 1.0

        markers.markers.append(acc_arrow)

        self.point_viz_pub.publish(markers)


def main(args=None):
    rclpy.init(args=args)

    node = point_debug()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
