#!/usr/bin/env python3
# encoding: utf-8

"""
vector_memory_node.py
---------------------
Long-term semantic object memory for the existing:

    D435i
      ↓
    YOLO
      ↓
    YOLO depth
      ↓
    semantic_object_memory
      ↓
    vector_memory_node
      ↓
    ChromaDB

Design
------
One physical object = one persistent ChromaDB object ID.
Example:

    One bottle:
        bottle -> object_12345678

    Two physical bottles:
        bottle -> object_12345678
        bottle -> object_87654321

Repeated observations of the same physical object update the
existing record instead of creating another record.

The persistent identity is determined using:

    1. Same YOLO class
    2. Spatial distance
    3. CLIP visual similarity

The temporary candidate tracker handles short-term observations
while the Chroma database handles long-term memory.

Query examples:

    "bottle"
    "chair"
    "refrigerator"
    "my keys"
    "red backpack"

For exact YOLO classes such as "bottle", the query first performs
an exact class lookup. This avoids depending on CLIP text/image
similarity for a simple class name.

For descriptive queries, CLIP vector search is used.
"""

import time
import numpy as np
import rclpy
from cv_bridge import CvBridge
from interfaces.msg import Objects3DInfo, Object3DInfo
from interfaces.srv import GetObjectByQuery
from geometry_msgs.msg import Point
from rclpy.node import Node
from sensor_msgs.msg import Image
from visualization_msgs.msg import Marker, MarkerArray
from builtin_interfaces.msg import Duration
from robot_perception.yolo_detect.clip_embedder import ClipEmbedder
from robot_perception.yolo_detect.vector_store import ObjectVectorStore

class VectorMemoryNode(Node):

    def __init__(self):
        super().__init__('vector_memory_node')
        self.bridge = CvBridge()
        self.latest_frame = None
        self.declare_parameter(
            'color_topic',
            '/camera/camera/color/image_raw'
        )
        self.declare_parameter(
            'objects_topic',
            '/semantic_object_memory/objects'
        )
        self.declare_parameter(
            'memory_path',
            '/ssd/robot_ws/src/robot_perception/object_memory'
        )
        self.declare_parameter('min_observation_time',2.0)
        self.declare_parameter('association_radius',1.0)
        self.declare_parameter('min_visual_similarity',0.70)
        self.declare_parameter('reembed_interval',30.0)
        self.declare_parameter('candidate_match_radius',0.5)
        self.declare_parameter('min_query_similarity',0.20)
        self.declare_parameter('clip_model','ViT-B-32')
        self.declare_parameter('clip_pretrained','laion2b_s34b_b79k')
        self.declare_parameter('clip_device','auto')
        color_topic = (self.get_parameter('color_topic').get_parameter_value().string_value)
        objects_topic = (self.get_parameter('objects_topic').get_parameter_value().string_value)
        memory_path = (self.get_parameter('memory_path').get_parameter_value().string_value)
        self.min_observation_time = float(self.get_parameter('min_observation_time').value)
        self.association_radius = float(
        self.get_parameter('association_radius').value)
        self.min_visual_similarity = float(
        self.get_parameter('min_visual_similarity').value)
        self.reembed_interval = float(self.get_parameter('reembed_interval').value)
        self.candidate_match_radius = float(self.get_parameter('candidate_match_radius').value)
        self.min_query_similarity = float(
        self.get_parameter('min_query_similarity').value)
        self.get_logger().info('\033[1;32mloading CLIP model...\033[0m')
        self.embedder = ClipEmbedder(
            model_name=self.get_parameter(
                'clip_model'
            )
            .get_parameter_value()
            .string_value,
            pretrained=self.get_parameter(
                'clip_pretrained'
            )
            .get_parameter_value()
            .string_value,
            device=self.get_parameter(
                'clip_device'
            )
            .get_parameter_value()
            .string_value
        )
        self.store = ObjectVectorStore(
            path=memory_path
        )
        self.get_logger().info(
            '\033[1;32mCLIP ready on '
            f'{self.embedder.device}, '
            f'memory at {memory_path}'
            '\033[0m'
        )
        self.candidates = {}
        self._next_candidate_id = 1
        self.create_subscription(
            Image,
            color_topic,
            self.image_callback,
            5
        )
        self.create_subscription(
            Objects3DInfo,
            objects_topic,
            self.objects_callback,
            10
        )
        self.marker_pub = self.create_publisher(
            MarkerArray,
            '~/markers',
            10
        )
        self.create_service(
            GetObjectByQuery,
            '~/query_object',
            self.query_object_callback
        )
        self.get_logger().info(
            f'color: {color_topic}'
        )
        self.get_logger().info(
            f'objects: {objects_topic}'
        )
        self.get_logger().info(
            f'association radius: '
            f'{self.association_radius:.2f} m'
        )
        self.get_logger().info(
            f'visual similarity threshold: '
            f'{self.min_visual_similarity:.2f}'
        )
        self.get_logger().info(
            '\033[1;32mvector_memory_node ready\033[0m'
        )

    def image_callback(self, msg):
        try:
            self.latest_frame = (
                self.bridge.imgmsg_to_cv2(
                    msg,
                    desired_encoding='bgr8'
                )
            )
        except Exception as exc:
            self.get_logger().error(
                f'failed to convert camera image: {exc}'
            )

    def objects_callback(self, msg):
        now = time.time()
        seen_candidate_ids = set()

        for obj in msg.objects:
            candidate_id = self.match_candidate(obj)
            if candidate_id is None:
                candidate_id = self._next_candidate_id
                self._next_candidate_id += 1
                self.candidates[candidate_id] = {
                    'class_name':
                        obj.class_name,
                    'x':
                        float(obj.position.x),
                    'y':
                        float(obj.position.y),
                    'z':
                        float(obj.position.z),
                    'box':
                        list(obj.box),
                    'width':
                        int(obj.width),
                    'height':
                        int(obj.height),
                    'score':
                        float(obj.score),
                    'depth':
                        float(obj.depth),
                    'first_seen':
                        now,
                    'last_seen':
                        now,
                    'last_committed':
                        None
                }
            else:
                candidate = (
                    self.candidates[candidate_id]
                )
                candidate['x'] = (
                    float(obj.position.x)
                )
                candidate['y'] = (
                    float(obj.position.y)
                )
                candidate['z'] = (
                    float(obj.position.z)
                )
                candidate['box'] = (
                    list(obj.box)
                )
                candidate['width'] = (
                    int(obj.width)
                )
                candidate['height'] = (
                    int(obj.height)
                )
                candidate['score'] = (
                    float(obj.score)
                )
                candidate['depth'] = (
                    float(obj.depth)
                )
                candidate['last_seen'] = now
            seen_candidate_ids.add(
                candidate_id
            )
            self.maybe_commit(
                candidate_id,
                msg.header.frame_id,
                now
            )
        stale_ids = [
            cid
            for cid, candidate
            in self.candidates.items()
            if (
                cid not in seen_candidate_ids
                and
                (
                    now
                    - candidate['last_seen']
                ) > 5.0
            )
        ]
        for cid in stale_ids:
            del self.candidates[cid]
        self.publish_markers(
            msg.header.frame_id
        )

    def match_candidate(self, obj):
        best_id = None
        best_dist = (
            self.candidate_match_radius
        )
        for candidate_id, candidate in (
            self.candidates.items()
        ):
            # Same YOLO class is required.
            if (
                candidate['class_name']
                != obj.class_name
            ):
                continue
            dist = self.distance(
                candidate,
                obj.position
            )
            if dist <= best_dist:
                best_id = candidate_id
                best_dist = dist
        return best_id
    @staticmethod
    def distance(
        candidate,
        point
    ):
        dx = (
            candidate['x']
            - float(point.x)
        )
        dy = (
            candidate['y']
            - float(point.y)
        )
        dz = (
            candidate['z']
            - float(point.z)
        )
        return (
            dx * dx
            +
            dy * dy
            +
            dz * dz
        ) ** 0.5
    def maybe_commit(
        self,
        candidate_id,
        frame_id,
        now
    ):
        candidate = (
            self.candidates[candidate_id]
        )
        observed_for = (
            now
            - candidate['first_seen']
        )
        if (
            observed_for
            < self.min_observation_time
        ):
            return
        if (
            candidate['last_committed']
            is not None
        ):
            if (
                now
                - candidate['last_committed']
                < self.reembed_interval
            ):
                return
        crop = self.crop_from_frame(
            candidate
        )
        if crop is None:
            return
        vector = (
            self.embedder.embed_image(crop)
        )
        if vector is None:
            return
        try:
            object_id, created, match = (
                self.store.upsert_object(
                    vector=vector,
                    class_name=(
                        candidate['class_name']
                    ),
                    x=candidate['x'],
                    y=candidate['y'],
                    z=candidate['z'],
                    depth=candidate['depth'],
                    score=candidate['score'],
                    frame_id=frame_id,
                    association_radius=(
                        self.association_radius
                    ),
                    min_visual_similarity=(
                        self.min_visual_similarity
                    )
                )
            )
        except Exception as exc:
            self.get_logger().error(
                f'failed to update ChromaDB: {exc}'
            )
            return
        candidate['last_committed'] = now
        if created:
            self.get_logger().info(
                '\033[1;32m'
                '[memory] NEW object: '
                f'{candidate["class_name"]} '
                f'-> {object_id} '
                f'at ('
                f'{candidate["x"]:.2f}, '
                f'{candidate["y"]:.2f}, '
                f'{candidate["z"]:.2f}'
                f')'
                '\033[0m'
            )
        else:
            distance_text = ''
            similarity_text = ''
            if match is not None:
                distance_text = (
                    f' spatial={match["distance"]:.2f}m'
                )
                similarity_text = (
                    f' visual={match["visual_similarity"]:.3f}'
                )
            self.get_logger().info(
                '\033[1;36m'
                '[memory] UPDATED object: '
                f'{candidate["class_name"]} '
                f'-> {object_id} '
                f'at ('
                f'{candidate["x"]:.2f}, '
                f'{candidate["y"]:.2f}, '
                f'{candidate["z"]:.2f}'
                f')'
                f'{distance_text}'
                f'{similarity_text}'
                '\033[0m'
            )

    def crop_from_frame(
        self,
        candidate
    ):
        if self.latest_frame is None:
            return None
        box = candidate['box']
        if len(box) < 4:
            return None
        frame_h, frame_w = (
            self.latest_frame.shape[:2]
        )
        source_width = (
            candidate['width']
            or frame_w
        )
        source_height = (
            candidate['height']
            or frame_h
        )
        scale_x = (
            frame_w
            / float(source_width)
        )
        scale_y = (
            frame_h
            / float(source_height)
        )
        x1 = (
            float(box[0])
            * scale_x
        )
        y1 = (
            float(box[1])
            * scale_y
        )
        x2 = (
            float(box[2])
            * scale_x
        )
        y2 = (
            float(box[3])
            * scale_y
        )
        x1 = max(
            0,
            int(x1)
        )
        y1 = max(
            0,
            int(y1)
        )
        x2 = min(
            frame_w,
            int(x2)
        )
        y2 = min(
            frame_h,
            int(y2)
        )
        if (
            x2 <= x1
            or
            y2 <= y1
        ):
            return None
        crop = (
            self.latest_frame[
                y1:y2,
                x1:x2
            ]
        )
        if crop.size == 0:
            return None
        return crop

    def query_object_callback(
        self,
        request,
        response
    ):
        query = (
            request.query
            .strip()
        )

        if not query:
            response.success = False
            response.message = (
                'empty object query'
            )
            response.similarity = 0.0
            return response
        self.get_logger().info(
            f'[query] received: "{query}"'
        )
        exact_objects = (
            self.store.get_objects_by_class(
                query.lower()
            )
        )
        if exact_objects:
            exact_objects.sort(
                key=lambda item:
                    int(item.get('observation_count',0)),
                reverse=True
            )
            best = (
                exact_objects[0]
            )
            return self.build_query_response(
                response,
                best,
                similarity=1.0,
                query=query
            )
        try:
            query_vector = (
                self.embedder.embed_text(
                    query
                )
            )
        except Exception as exc:
            response.success = False
            response.message = (
                f'failed to embed query: {exc}'
            )
            response.similarity = 0.0
            return response
        if query_vector is None:
            response.success = False
            response.message = (
                'failed to create query embedding'
            )
            response.similarity = 0.0
            return response
        min_similarity = (
            request.min_similarity
            if request.min_similarity > 0.0
            else self.min_query_similarity
        )
        try:
            matches = (
                self.store.query_text(
                    query_vector,
                    top_k=5
                )
            )
        except Exception as exc:
            response.success = False
            response.message = (
                f'Chroma query failed: {exc}'
            )
            response.similarity = 0.0
            return response
        if not matches:
            response.success = False
            response.message = (
                f'no stored object for "{query}"'
            )
            response.similarity = 0.0
            return response
        matches.sort(
            key=lambda item:
                item['similarity'],
            reverse=True
        )
        best = matches[0]
        similarity = float(
            best['similarity']
        )
        if similarity < min_similarity:
            response.success = False
            response.message = (
                f'no confident match for '
                f'"{query}"'
            )
            response.similarity = similarity
            self.get_logger().warn(
                f'[query] no confident match: '
                f'{query} '
                f'similarity={similarity:.3f}'
            )
            return response
        return self.build_query_response(
            response,
            best,
            similarity=similarity,
            query=query
        )
    def build_query_response(
        self,
        response,
        best,
        similarity,
        query
    ):
        result = Object3DInfo()
        result.class_name = str(
            best['class_name']
        )
        result.score = float(
            best.get(
                'score',
                0.0
            )
        )
        result.box = []
        result.width = 0
        result.height = 0
        result.position = Point(
            x=float(
                best['x']
            ),
            y=float(
                best['y']
            ),
            z=float(
                best['z']
            )
        )
        result.depth = float(
            best.get(
                'depth',
                0.0
            )
        )
        response.success = True
        response.message = (
            f'found '
            f'{best["class_name"]} '
            f'({best["id"]}) '
            f'at map '
            f'('
            f'{float(best["x"]):.3f}, '
            f'{float(best["y"]):.3f}, '
            f'{float(best["z"]):.3f}'
            f') '
            f'last seen '
            f'{best.get("timestamp", "unknown")}'
        )
        response.object = result
        response.similarity = float(
            similarity
        )
        self.get_logger().info(
            f'[query] {response.message}'
        )
        return response

    def publish_markers(
        self,
        frame_id
    ):
        markers = MarkerArray()
        delete_old = Marker()
        delete_old.header.frame_id = (
            frame_id
        )
        delete_old.action = (
            Marker.DELETEALL
        )
        markers.markers.append(
            delete_old
        )
        lifetime = Duration(
            sec=1,
            nanosec=0
        )
        for candidate_id, candidate in (
            self.candidates.items()
        ):
            committed = (
                candidate['last_committed']
                is not None
            )
            marker = Marker()
            marker.header.frame_id = (
                frame_id
            )
            marker.ns = (
                'vector_memory'
            )
            marker.id = (
                candidate_id
            )
            marker.type = (
                Marker.CUBE
            )
            marker.action = (
                Marker.ADD
            )
            marker.pose.position = Point(
                x=float(
                    candidate['x']
                ),
                y=float(
                    candidate['y']
                ),
                z=float(
                    candidate['z']
                )
            )
            marker.pose.orientation.w = 1.0
            marker.scale.x = 0.1
            marker.scale.y = 0.1
            marker.scale.z = 0.1
            if committed:
                marker.color.r = 0.2
                marker.color.g = 1.0
                marker.color.b = 0.2
            else:
                marker.color.r = 1.0
                marker.color.g = 0.6
                marker.color.b = 0.2
            marker.color.a = 0.85
            marker.lifetime = lifetime
            markers.markers.append(
                marker
            )
        self.marker_pub.publish(
            markers
        )

def main(args=None):
    rclpy.init(
        args=args
    )
    node = VectorMemoryNode()
    try:
        rclpy.spin(
            node
        )
    except KeyboardInterrupt:
        node.get_logger().info(
            'vector_memory_node shutting down'
        )
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()