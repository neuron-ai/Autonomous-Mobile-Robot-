#!/usr/bin/env python3
# encoding: utf-8

import math

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point
from interfaces.msg import Object3DInfo, Objects3DInfo
from interfaces.srv import GetObject3D
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray


class SemanticObjectMemory(Node):
    def __init__(self):
        rclpy.init()
        super().__init__('semantic_object_memory')

        self.declare_parameter('objects_topic', '/yolo_depth_node/objects_3d')
        self.declare_parameter('memory_frame', 'map')
        self.declare_parameter('merge_distance', 0.35)
        self.declare_parameter('max_age', 60.0)
        self.declare_parameter('min_score', 0.25)
        self.declare_parameter('position_alpha', 0.35)

        self.objects_topic = self.get_parameter('objects_topic').get_parameter_value().string_value
        self.memory_frame = self.get_parameter('memory_frame').get_parameter_value().string_value
        self.merge_distance = float(self.get_parameter('merge_distance').value)
        self.max_age = float(self.get_parameter('max_age').value)
        self.min_score = float(self.get_parameter('min_score').value)
        self.position_alpha = float(self.get_parameter('position_alpha').value)

        self.next_id = 1
        self.tracks = []

        self.objects_pub = self.create_publisher(Objects3DInfo, '~/objects', 10)
        self.markers_pub = self.create_publisher(MarkerArray, '~/markers', 10)
        self.create_subscription(Objects3DInfo, self.objects_topic, self.objects_callback, 10)
        self.create_service(GetObject3D, '~/get_object', self.get_object_callback)

        self.get_logger().info(f'objects topic: {self.objects_topic}')
        self.get_logger().info(f'memory frame: {self.memory_frame}')

    def objects_callback(self, msg):
        if self.memory_frame and msg.header.frame_id != self.memory_frame:
            self.get_logger().warn(
                f'expected objects in {self.memory_frame}, got {msg.header.frame_id}',
                throttle_duration_sec=2.0)
            return

        now = self.get_clock().now()
        self.prune(now)

        for obj in msg.objects:
            if obj.score < self.min_score:
                continue
            self.update_track(obj, now)

        self.publish_memory(msg.header.stamp)

    def update_track(self, obj, now):
        track = self.find_track(obj)
        if track is None:
            track = {
                'id': self.next_id,
                'object': self.copy_object(obj),
                'last_seen': now,
                'observations': 1,
            }
            self.next_id += 1
            self.tracks.append(track)
            return

        old = track['object']
        alpha = self.position_alpha
        old.position.x = (1.0 - alpha) * old.position.x + alpha * obj.position.x
        old.position.y = (1.0 - alpha) * old.position.y + alpha * obj.position.y
        old.position.z = (1.0 - alpha) * old.position.z + alpha * obj.position.z
        old.score = max(old.score * 0.9, obj.score)
        old.depth = obj.depth
        old.box = list(obj.box)
        old.width = obj.width
        old.height = obj.height
        track['last_seen'] = now
        track['observations'] += 1

    def find_track(self, obj):
        best_track = None
        best_distance = self.merge_distance
        for track in self.tracks:
            existing = track['object']
            if existing.class_name != obj.class_name:
                continue
            distance = self.distance(existing.position, obj.position)
            if distance <= best_distance:
                best_distance = distance
                best_track = track
        return best_track

    def prune(self, now):
        if self.max_age <= 0.0:
            return

        active_tracks = []
        for track in self.tracks:
            age = (now - track['last_seen']).nanoseconds / 1e9
            if age <= self.max_age:
                active_tracks.append(track)
        self.tracks = active_tracks

    def publish_memory(self, stamp):
        objects_msg = Objects3DInfo()
        objects_msg.header.stamp = stamp
        objects_msg.header.frame_id = self.memory_frame
        objects_msg.objects = [self.copy_object(track['object']) for track in self.tracks]

        self.objects_pub.publish(objects_msg)
        self.markers_pub.publish(self.make_markers(objects_msg.header))

    def get_object_callback(self, request, response):
        matches = [
            track for track in self.tracks
            if not request.class_name or track['object'].class_name == request.class_name
        ]
        if not matches:
            response.success = False
            response.message = f'no object found: {request.class_name or "any"}'
            return response

        best = max(matches, key=lambda track: (track['object'].score, track['observations']))
        response.success = True
        response.message = f'found {best["object"].class_name}'
        response.object = self.copy_object(best['object'])
        return response

    def make_markers(self, header):
        markers = MarkerArray()
        delete_old = Marker()
        delete_old.header = header
        delete_old.action = Marker.DELETEALL
        markers.markers.append(delete_old)

        lifetime = Duration(sec=2, nanosec=0)
        for track in self.tracks:
            obj = track['object']
            marker_id = track['id'] * 2

            sphere = Marker()
            sphere.header = header
            sphere.ns = 'semantic_object_memory'
            sphere.id = marker_id
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.pose.position = self.copy_point(obj.position)
            sphere.pose.orientation.w = 1.0
            sphere.scale.x = 0.12
            sphere.scale.y = 0.12
            sphere.scale.z = 0.12
            sphere.color.r = 1.0
            sphere.color.g = 0.55
            sphere.color.b = 0.1
            sphere.color.a = 0.9
            sphere.lifetime = lifetime
            markers.markers.append(sphere)

            label = Marker()
            label.header = header
            label.ns = 'semantic_object_labels'
            label.id = marker_id + 1
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position = self.copy_point(obj.position)
            label.pose.position.z += 0.18
            label.pose.orientation.w = 1.0
            label.scale.z = 0.12
            label.color.r = 1.0
            label.color.g = 1.0
            label.color.b = 1.0
            label.color.a = 0.95
            label.text = f'{obj.class_name} {obj.score:.2f}'
            label.lifetime = lifetime
            markers.markers.append(label)

        return markers

    def copy_object(self, obj):
        copied = Object3DInfo()
        copied.class_name = obj.class_name
        copied.score = float(obj.score)
        copied.box = list(obj.box)
        copied.width = int(obj.width)
        copied.height = int(obj.height)
        copied.position = self.copy_point(obj.position)
        copied.depth = float(obj.depth)
        return copied

    def copy_point(self, point):
        return Point(x=float(point.x), y=float(point.y), z=float(point.z))

    def distance(self, point_a, point_b):
        return math.sqrt(
            (point_a.x - point_b.x) ** 2
            + (point_a.y - point_b.y) ** 2
            + (point_a.z - point_b.z) ** 2)


def main():
    node = SemanticObjectMemory()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
