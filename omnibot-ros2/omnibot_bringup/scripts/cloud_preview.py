#!/usr/bin/env python3
"""
Publish a small, slow copy of the depth cloud for OhhO View.

A full depth cloud is several megabytes per frame, too much for rosbridge.
This node publishes at most max_points points in base_frame a few times a
second, and only subscribes to the camera while something is listening.
"""

from cloud_preview_logic import transform, xyz_from_cloud
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import Buffer, TransformException, TransformListener


class CloudPreview(Node):

    def __init__(self):
        super().__init__('ohho_cloud_preview')
        self.input_topic = self.declare_parameter(
            'input_topic', '/camera/depth/points').value
        # Set only when the source labels its points with the wrong frame.
        self.cloud_frame = self.declare_parameter('cloud_frame', '').value
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        self.max_points = int(self.declare_parameter('max_points', 15000).value)
        rate = float(self.declare_parameter('rate_hz', 2.0).value)

        self.latest = None
        self.subscription = None
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.publisher = self.create_publisher(PointCloud2, '/ohho/view/points', 1)
        self.create_timer(1.0 / max(rate, 0.1), self.tick)

    def tick(self):
        if self.publisher.get_subscription_count() == 0:
            if self.subscription is not None:
                self.destroy_subscription(self.subscription)
                self.subscription = None
                self.latest = None
            return
        publishers = self.get_publishers_info_by_topic(self.input_topic)
        if not publishers:
            return
        if self.subscription is None:
            self.subscription = self.create_subscription(
                PointCloud2, self.input_topic, self.keep, self.input_qos(publishers))
        cloud, self.latest = self.latest, None
        if cloud is not None:
            self.send(cloud)

    def input_qos(self, publishers):
        # A cloud is megabytes. Best effort loses it in transit, so ask for
        # reliable delivery whenever every publisher offers it.
        reliable = all(
            p.qos_profile.reliability == ReliabilityPolicy.RELIABLE for p in publishers)
        return QoSProfile(depth=1, reliability=(
            ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT))

    def keep(self, cloud):
        self.latest = cloud

    def send(self, cloud):
        try:
            points = xyz_from_cloud(
                cloud.data,
                [(f.name, f.offset, f.datatype) for f in cloud.fields],
                cloud.point_step, cloud.row_step, cloud.width, cloud.height,
                cloud.is_bigendian, self.max_points)
            # The newest transform: the preview is for looking, not for mapping.
            found = self.buffer.lookup_transform(
                self.base_frame, self.cloud_frame or cloud.header.frame_id, Time(), Duration())
        except (ValueError, TransformException) as error:
            self.get_logger().warning(str(error), throttle_duration_sec=10.0)
            return
        t = found.transform.translation
        q = found.transform.rotation
        points = transform(points, (t.x, t.y, t.z), (q.x, q.y, q.z, q.w))

        out = PointCloud2()
        out.header.stamp = cloud.header.stamp
        out.header.frame_id = self.base_frame
        out.height = 1
        out.width = len(points)
        out.fields = [
            PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
            for i, name in enumerate('xyz')
        ]
        out.is_bigendian = False
        out.point_step = 12
        out.row_step = 12 * out.width
        out.data = points.astype('<f4').tobytes()
        out.is_dense = True
        self.publisher.publish(out)


def main():
    rclpy.init()
    node = CloudPreview()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
