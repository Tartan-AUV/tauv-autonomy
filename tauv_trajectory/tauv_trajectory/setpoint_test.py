#!/usr/bin/env python3
import argparse
import math
import sys
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Point, Quaternion, Vector3


def euler_to_quaternion(roll: float, pitch: float, yaw: float) -> Quaternion:
    """Convert Euler angles (in radians) to a geometry_msgs Quaternion."""
    half_r = roll * 0.5
    half_p = pitch * 0.5
    half_y = yaw * 0.5

    cr = math.cos(half_r)
    sr = math.sin(half_r)
    cp = math.cos(half_p)
    sp = math.sin(half_p)
    cy = math.cos(half_y)
    sy = math.sin(half_y)

    q = Quaternion()
    q.w = cr * cp * cy + sr * sp * sy
    q.x = sr * cp * cy - cr * sp * sy
    q.y = cr * sp * cy + sr * cp * sy
    q.z = cr * cp * sy - sr * sp * cy
    return q


class OdometryPublisher(Node):
    def __init__(
        self,
        topic: str,
        frame_id: str,
        child_frame_id: str,
        point: list,
        euler: list,
        linear_twist: list,
        angular_twist: list,
        use_deg: bool,
        rate_hz: float,
        once: bool
    ):
        super().__init__('odometry_cli_publisher')

        qos_profile = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        self.publisher = self.create_publisher(Odometry, topic, qos_profile)

        # Convert orientation angles and angular velocity to radians if in degrees
        if use_deg:
            euler_rad = [math.radians(ang) for ang in euler]
            self.angular = [math.radians(w) for w in angular_twist]
        else:
            euler_rad = euler
            self.angular = angular_twist

        self.frame_id = frame_id
        self.child_frame_id = child_frame_id
        self.point = point
        self.linear = linear_twist
        self.quaternion = euler_to_quaternion(euler_rad[0], euler_rad[1], euler_rad[2])
        self.once = once

        ang_unit = 'deg/s' if use_deg else 'rad/s'
        rot_unit = 'deg' if use_deg else 'rad'

        self.get_logger().info(f"Target Topic:    {topic}")
        self.get_logger().info(f"Frame ID:        {frame_id} -> Child: {child_frame_id}")
        self.get_logger().info(f"Position (XYZ):  {point[0]:.2f}, {point[1]:.2f}, {point[2]:.2f} m")
        self.get_logger().info(f"Rotation (RPY):  {euler[0]:.2f}, {euler[1]:.2f}, {euler[2]:.2f} {rot_unit}")
        self.get_logger().info(f"Twist Lin (XYZ): {linear_twist[0]:.2f}, {linear_twist[1]:.2f}, {linear_twist[2]:.2f} m/s")
        self.get_logger().info(f"Twist Ang (RPY): {angular_twist[0]:.2f}, {angular_twist[1]:.2f}, {angular_twist[2]:.2f} {ang_unit}")

        if self.once:
            self.publish_odometry()
            self.get_logger().info("Odometry published once. Exiting...")
            raise SystemExit
        else:
            self.timer = self.create_timer(1.0 / rate_hz, self.publish_odometry)
            self.get_logger().info(f"Streaming at {rate_hz} Hz. Press Ctrl+C to stop.")

    def publish_odometry(self):
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.child_frame_id = self.child_frame_id

        # Pose (Position + Orientation)
        msg.pose.pose.position = Point(
            x=float(self.point[0]),
            y=float(self.point[1]),
            z=float(self.point[2])
        )
        msg.pose.pose.orientation = self.quaternion

        # Twist (Linear + Angular velocities)
        msg.twist.twist.linear = Vector3(
            x=float(self.linear[0]),
            y=float(self.linear[1]),
            z=float(self.linear[2])
        )
        msg.twist.twist.angular = Vector3(
            x=float(self.angular[0]),
            y=float(self.angular[1]),
            z=float(self.angular[2])
        )

        self.publisher.publish(msg)


def parse_arguments():
    parser = argparse.ArgumentParser(
        description="Publish 3D Pose and Twist via nav_msgs/msg/Odometry",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter
    )

    parser.add_argument(
        '-t', '--topic',
        type=str,
        default='/odometry/target',
        help="Target ROS 2 topic (e.g. /odom, /odom_filtered)"
    )

    # Pose arguments
    parser.add_argument(
        '-p', '--point',
        nargs=3,
        type=float,
        default=[0.0, 0.0, 0.0],
        metavar=('X', 'Y', 'Z'),
        help="3D Cartesian position in meters"
    )
    parser.add_argument(
        '-e', '--euler',
        nargs=3,
        type=float,
        default=[0.0, 0.0, 0.0],
        metavar=('ROLL', 'PITCH', 'YAW'),
        help="3D orientation angles"
    )

    # Twist arguments (duplicates of position and euler structure)
    parser.add_argument(
        '-l', '--linear',
        nargs=3,
        type=float,
        default=[0.0, 0.0, 0.0],
        metavar=('VX', 'VY', 'VZ'),
        help="3D linear velocities in m/s"
    )
    parser.add_argument(
        '-a', '--angular',
        nargs=3,
        type=float,
        default=[0.0, 0.0, 0.0],
        metavar=('WX', 'WY', 'WZ'),
        help="3D angular velocities (rates around roll, pitch, yaw axes)"
    )

    # Units and frames
    parser.add_argument(
        '--rad',
        action='store_true',
        help="Interpret rotation angles and angular velocities as radians / rad/s (default is degrees / deg/s)"
    )
    parser.add_argument(
        '-f', '--frame-id',
        type=str,
        default='odom',
        help="Reference parent frame ID"
    )
    parser.add_argument(
        '-c', '--child-frame-id',
        type=str,
        default='os/base_link',
        help="Child body frame ID"
    )
    parser.add_argument(
        '-r', '--rate',
        type=float,
        default=1.0,
        help="Publishing frequency in Hz (active when streaming)"
    )
    parser.add_argument(
        '--latch',
        action='store_false',
        dest='once',
        help="Disables single-shot mode and streams continuously (defaults to True: single publish)"
    )

    return parser.parse_args()


def main():
    args = parse_arguments()
    rclpy.init()

    try:
        node = OdometryPublisher(
            topic=args.topic,
            frame_id=args.frame_id,
            child_frame_id=args.child_frame_id,
            point=args.point,
            euler=args.euler,
            linear_twist=args.linear,
            angular_twist=args.angular,
            use_deg=not args.rad,
            rate_hz=args.rate,
            once=args.once
        )
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
