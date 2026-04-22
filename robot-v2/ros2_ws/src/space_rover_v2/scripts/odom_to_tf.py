#!/usr/bin/env python3
"""
Odom → TF bridge.

Subscribes to /odom (nav_msgs/Odometry) and re-broadcasts the
odom → base_footprint transform on /tf.

In Gazebo Ionic the DiffDrive plugin publishes TF on a model-scoped
gz topic (/model/.../tf) while the ros_gz_bridge only maps the root
/tf topic, so the transform never reaches ROS.  Driving this TF from
the /odom topic (which IS correctly bridged) avoids that race and
eliminates the stale-TF / TF_OLD_DATA conflict that occurs when both
the bridge and another source publish the same child frame.

Parameters
----------
odom_frame   (str, default 'odom')           – header.frame_id override
base_frame   (str, default 'base_footprint') – child_frame_id override
"""

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class OdomToTF(Node):

    def __init__(self):
        super().__init__('odom_to_tf')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')

        self._odom_frame = self.get_parameter('odom_frame').value
        self._base_frame = self.get_parameter('base_frame').value

        self._br = TransformBroadcaster(self)
        self.create_subscription(Odometry, '/odom', self._odom_cb, 10)
        self.get_logger().info(
            f'odom_to_tf: {self._odom_frame} → {self._base_frame}')

    def _odom_cb(self, msg: Odometry):
        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id = self._odom_frame
        t.child_frame_id = self._base_frame
        t.transform.translation.x = msg.pose.pose.position.x
        t.transform.translation.y = msg.pose.pose.position.y
        t.transform.translation.z = msg.pose.pose.position.z
        t.transform.rotation = msg.pose.pose.orientation
        self._br.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = OdomToTF()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
