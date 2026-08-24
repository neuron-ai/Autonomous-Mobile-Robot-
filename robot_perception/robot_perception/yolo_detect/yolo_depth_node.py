#!/usr/bin/env python3
# encoding: utf-8

import math
import signal

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from cv_bridge import CvBridge
from geometry_msgs.msg import Pose, PoseArray
from geometry_msgs.msg import Point
from interfaces.msg import Object3DInfo, Objects3DInfo, ObjectsInfo
from rclpy.duration import Duration as RclpyDuration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


class YoloDepthNode(Node):
    def __init__(self):
        super().__init__('yolo_depth_node')

        self.bridge = CvBridge()
        self.depth_image = None
        self.depth_encoding = ''
        self.depth_frame = ''
        self.camera_info = None
        self.running = True
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        signal.signal(signal.SIGINT, self.shutdown)

        self.declare_parameter('detections_topic', '/yolo_node/object_detect')
        self.declare_parameter('depth_topic', '/camera/camera/aligned_depth_to_color/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/camera/aligned_depth_to_color/camera_info')
        self.declare_parameter('depth_scale', 0.001)
        self.declare_parameter('roi_fraction', 0.35)
        self.declare_parameter('min_depth', 0.15)
        self.declare_parameter('max_depth', 6.0)
        self.declare_parameter('target_classes', [''])
        self.declare_parameter('target_frame', '')
        self.declare_parameter('tf_timeout', 0.1)

        self.depth_scale = float(self.get_parameter('depth_scale').value)
        self.roi_fraction = float(self.get_parameter('roi_fraction').value)
        self.min_depth = float(self.get_parameter('min_depth').value)
        self.max_depth = float(self.get_parameter('max_depth').value)
        self.target_classes = [str(name) for name in self.get_parameter('target_classes').value if name]
        self.target_frame = self.get_parameter('target_frame').get_parameter_value().string_value
        self.tf_timeout = float(self.get_parameter('tf_timeout').value)

        detections_topic = self.get_parameter('detections_topic').get_parameter_value().string_value
        depth_topic = self.get_parameter('depth_topic').get_parameter_value().string_value
        camera_info_topic = self.get_parameter('camera_info_topic').get_parameter_value().string_value

        self.pose_pub = self.create_publisher(PoseArray, '~/object_poses', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '~/object_markers', 10)
        self.objects_pub = self.create_publisher(Objects3DInfo, '~/objects_3d', 10)

        self.create_subscription(Image, depth_topic, self.depth_callback, 10)
        self.create_subscription(CameraInfo, camera_info_topic, self.camera_info_callback, 10)
        self.create_subscription(ObjectsInfo, detections_topic, self.detections_callback, 10)

        self.get_logger().info(f'detections: {detections_topic}')
        self.get_logger().info(f'depth: {depth_topic}')
        self.get_logger().info(f'camera info: {camera_info_topic}')
        self.get_logger().info(f'target frame: {self.target_frame or "camera frame"}')

    def shutdown(self, signum, frame):
        self.running = False

    def depth_callback(self, msg):
        self.depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        self.depth_encoding = msg.encoding
        self.depth_frame = msg.header.frame_id

    def camera_info_callback(self, msg):
        self.camera_info = msg

    def detections_callback(self, msg):
        if self.depth_image is None or self.camera_info is None:
            return

        source_frame = self.camera_info.header.frame_id or self.depth_frame
        output_frame = self.target_frame or source_frame
        transform = self.lookup_output_transform(source_frame, output_frame)
        if transform is None and output_frame != source_frame:
            return

        pose_array = PoseArray()
        pose_array.header.stamp = self.get_clock().now().to_msg()
        pose_array.header.frame_id = output_frame

        objects_3d = Objects3DInfo()
        objects_3d.header = pose_array.header

        markers = MarkerArray()
        delete_old = Marker()
        delete_old.header = pose_array.header
        delete_old.action = Marker.DELETEALL
        markers.markers.append(delete_old)

        for marker_id, obj in enumerate(msg.objects):
            if self.target_classes and obj.class_name not in self.target_classes:
                continue

            pixel = self.object_center_in_depth_image(obj)
            if pixel is None:
                continue

            depth = self.depth_at_box_center(pixel)
            if depth is None:
                continue

            camera_point = self.pixel_to_camera(pixel[0], pixel[1], depth)
            if camera_point is None:
                continue
            point = self.transform_point(camera_point, transform) if transform is not None else camera_point

            pose = Pose()
            pose.position.x = float(point[0])
            pose.position.y = float(point[1])
            pose.position.z = float(point[2])
            pose.orientation.w = 1.0
            pose_array.poses.append(pose)

            object_3d = Object3DInfo()
            object_3d.class_name = obj.class_name
            object_3d.score = float(obj.score)
            object_3d.box = list(obj.box)
            object_3d.width = int(obj.width)
            object_3d.height = int(obj.height)
            object_3d.position = Point(x=pose.position.x, y=pose.position.y, z=pose.position.z)
            object_3d.depth = float(depth)
            objects_3d.objects.append(object_3d)

            markers.markers.extend(self.make_markers(marker_id, pose_array.header, pose, obj.class_name, obj.score))

        self.pose_pub.publish(pose_array)
        self.objects_pub.publish(objects_3d)
        self.marker_pub.publish(markers)

    def lookup_output_transform(self, source_frame, output_frame):
        if not source_frame or output_frame == source_frame:
            return None

        try:
            return self.tf_buffer.lookup_transform(
                output_frame,
                source_frame,
                Time(),
                timeout=RclpyDuration(seconds=self.tf_timeout))
        except TransformException as exc:
            self.get_logger().warn(
                f'waiting for TF {output_frame} <- {source_frame}: {exc}',
                throttle_duration_sec=2.0)
            return None

    def transform_point(self, point, transform):
        x, y, z = self.rotate_vector(point, transform.transform.rotation)
        translation = transform.transform.translation
        return x + translation.x, y + translation.y, z + translation.z

    def rotate_vector(self, point, quat):
        x, y, z = point
        qx, qy, qz, qw = quat.x, quat.y, quat.z, quat.w
        norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
        if norm == 0.0:
            return point

        qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
        uvx = qy * z - qz * y
        uvy = qz * x - qx * z
        uvz = qx * y - qy * x
        uuvx = qy * uvz - qz * uvy
        uuvy = qz * uvx - qx * uvz
        uuvz = qx * uvy - qy * uvx

        return (
            x + 2.0 * (qw * uvx + uuvx),
            y + 2.0 * (qw * uvy + uuvy),
            z + 2.0 * (qw * uvz + uuvz),
        )

    def object_center_in_depth_image(self, obj):
        if len(obj.box) < 4 or obj.width <= 0 or obj.height <= 0:
            return None

        box = list(obj.box[:4])
        if box[2] > box[0] and box[3] > box[1]:
            cx = (box[0] + box[2]) * 0.5
            cy = (box[1] + box[3]) * 0.5
            bw = box[2] - box[0]
            bh = box[3] - box[1]
        else:
            cx, cy, bw, bh = box

        depth_h, depth_w = self.depth_image.shape[:2]
        scale_x = depth_w / float(obj.width)
        scale_y = depth_h / float(obj.height)
        cx *= scale_x
        cy *= scale_y
        bw *= scale_x
        bh *= scale_y

        if not (0 <= cx < depth_w and 0 <= cy < depth_h):
            return None

        return int(cx), int(cy), max(1, int(abs(bw))), max(1, int(abs(bh)))

    def depth_at_box_center(self, pixel):
        cx, cy, bw, bh = pixel
        depth_h, depth_w = self.depth_image.shape[:2]
        roi_w = max(3, int(bw * self.roi_fraction))
        roi_h = max(3, int(bh * self.roi_fraction))
        x1 = max(0, cx - roi_w // 2)
        x2 = min(depth_w, cx + roi_w // 2 + 1)
        y1 = max(0, cy - roi_h // 2)
        y2 = min(depth_h, cy + roi_h // 2 + 1)

        roi = np.asarray(self.depth_image[y1:y2, x1:x2], dtype=np.float32)
        if roi.size == 0:
            return None

        if self.depth_encoding in ('16UC1', 'mono16'):
            roi *= self.depth_scale

        valid = roi[np.isfinite(roi)]
        valid = valid[(valid >= self.min_depth) & (valid <= self.max_depth)]
        if valid.size == 0:
            return None

        return float(np.median(valid))

    def pixel_to_camera(self, u, v, depth):
        k = self.camera_info.k
        fx, fy, cx, cy = k[0], k[4], k[2], k[5]
        if fx == 0.0 or fy == 0.0 or not math.isfinite(depth):
            return None

        x = (u - cx) * depth / fx
        y = (v - cy) * depth / fy
        z = depth
        return x, y, z

    def make_markers(self, marker_id, header, pose, class_name, score):
        lifetime = Duration(sec=0, nanosec=300_000_000)

        sphere = Marker()
        sphere.header = header
        sphere.ns = 'yolo_objects'
        sphere.id = marker_id * 2
        sphere.type = Marker.SPHERE
        sphere.action = Marker.ADD
        sphere.pose = pose
        sphere.scale.x = 0.06
        sphere.scale.y = 0.06
        sphere.scale.z = 0.06
        sphere.color.r = 0.1
        sphere.color.g = 0.8
        sphere.color.b = 1.0
        sphere.color.a = 0.9
        sphere.lifetime = lifetime

        label = Marker()
        label.header = header
        label.ns = 'yolo_labels'
        label.id = marker_id * 2 + 1
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose = Pose()
        label.pose.position.x = pose.position.x
        label.pose.position.y = pose.position.y
        label.pose.position.z = pose.position.z + 0.08
        label.pose.orientation.w = 1.0
        label.scale.z = 0.06
        label.color.r = 1.0
        label.color.g = 1.0
        label.color.b = 1.0
        label.color.a = 0.95
        label.text = f'{class_name} {score:.2f}'
        label.lifetime = lifetime

        return [sphere, label]


def main():
    rclpy.init()
    node = YoloDepthNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
