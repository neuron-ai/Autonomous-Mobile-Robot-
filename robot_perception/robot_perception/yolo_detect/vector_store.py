#!/usr/bin/env python3

import math
import time
import uuid
import chromadb

class ObjectVectorStore:
    """
    Persistent semantic object memory.

    One Chroma record represents one physical object.

    Same-class objects are allowed:
        bottle -> object_A
        bottle -> object_B

    But repeated observations of the same physical object update the
    existing record instead of creating a new record.
    """
    def __init__(
        self,
        path="/ssd/robot_ws/src/robot_perception/object_memory",
        collection_name="objects",
    ):
        self.client = chromadb.PersistentClient(path=path)
        self.collection = self.client.get_or_create_collection(
            name=collection_name
        )

    @staticmethod
    def distance_xyz(meta, x, y, z):
        return math.sqrt(
            (float(meta["x"]) - x) ** 2
            + (float(meta["y"]) - y) ** 2
            + (float(meta["z"]) - z) ** 2
        )

    def find_matching_object(
        self,
        vector,
        class_name,
        x,
        y,
        z,
        association_radius=1.0,
        min_visual_similarity=0.70,
    ):

        try:
            result = self.collection.get(
                where={"class_name": class_name},
                include=["metadatas", "embeddings"],
            )
        except Exception:
            return None
        ids = result.get("ids", [])
        metadatas = result.get("metadatas", [])
        embeddings = result.get("embeddings", [])
        if not ids:
            return None
        candidates = []

        for i, object_id in enumerate(ids):
            meta = metadatas[i]
            distance = self.distance_xyz(meta, x, y, z)
            visual_similarity = -1.0
            if embeddings is not None and i < len(embeddings):
                stored = embeddings[i]
                if stored is not None and len(stored) == len(vector):
                    dot = sum(
                        float(a) * float(b)
                        for a, b in zip(stored, vector)
                    )
                    norm_a = math.sqrt(
                        sum(float(a) * float(a) for a in stored)
                    )
                    norm_b = math.sqrt(
                        sum(float(b) * float(b) for b in vector)
                    )
                    if norm_a > 0.0 and norm_b > 0.0:
                        visual_similarity = dot / (norm_a * norm_b)
            candidates.append(
                {
                    "id": object_id,
                    "metadata": meta,
                    "distance": distance,
                    "visual_similarity": visual_similarity,
                }
            )

        spatial_matches = [
            c
            for c in candidates
            if c["distance"] <= association_radius
        ]
        if spatial_matches:
            spatial_matches.sort(
                key=lambda c: (
                    c["distance"],
                    -c["visual_similarity"],
                )
            )
            return spatial_matches[0]

        visual_matches = [
            c
            for c in candidates
            if c["visual_similarity"] >= min_visual_similarity
        ]
        if visual_matches:
            visual_matches.sort(
                key=lambda c: (
                    -c["visual_similarity"],
                    c["distance"],
                )
            )
            return visual_matches[0]
        return None

    def upsert_object(
        self,
        vector,
        class_name,
        x,
        y,
        z,
        depth,
        score,
        frame_id,
        association_radius=1.0,
        min_visual_similarity=0.70,
    ):

        match = self.find_matching_object(
            vector=vector,
            class_name=class_name,
            x=x,
            y=y,
            z=z,
            association_radius=association_radius,
            min_visual_similarity=min_visual_similarity,
        )
        if match is not None:
            object_id = match["id"]
            old = self.collection.get(
                ids=[object_id],
                include=["metadatas"],
            )
            old_meta = old["metadatas"][0]
            old_count = int(
                old_meta.get("observation_count", 0)
            )
            alpha = 0.25
            old_x = float(old_meta["x"])
            old_y = float(old_meta["y"])
            old_z = float(old_meta["z"])
            new_x = (1.0 - alpha) * old_x + alpha * float(x)
            new_y = (1.0 - alpha) * old_y + alpha * float(y)
            new_z = (1.0 - alpha) * old_z + alpha * float(z)
            metadata = {
                "class_name": class_name,
                "x": new_x,
                "y": new_y,
                "z": new_z,
                "depth": float(depth),
                "score": float(score),
                "frame_id": frame_id,
                "timestamp": time.strftime(
                    "%Y-%m-%d %H:%M:%S"
                ),
                "observation_count": old_count + 1,
            }
            self.collection.update(
                ids=[object_id],
                embeddings=[vector],
                metadatas=[metadata],
            )
            return object_id, False, match

        object_id = f"object_{uuid.uuid4().hex[:8]}"
        metadata = {
            "class_name": class_name,
            "x": float(x),
            "y": float(y),
            "z": float(z),
            "depth": float(depth),
            "score": float(score),
            "frame_id": frame_id,
            "timestamp": time.strftime(
                "%Y-%m-%d %H:%M:%S"
            ),
            "observation_count": 1,
        }
        self.collection.add(
            ids=[object_id],
            embeddings=[vector],
            metadatas=[metadata],
        )
        return object_id, True, None

    def query_text(
        self,
        text_vector,
        top_k=5,
        class_filter=None,
    ):
        """
        Semantic CLIP query.
        Returns multiple candidates instead of forcing top-1.
        """
        kwargs = {
            "query_embeddings": [text_vector],
            "n_results": top_k,
        }
        if class_filter:
            kwargs["where"] = {
                "class_name": class_filter
            }
        results = self.collection.query(**kwargs)
        if not results["ids"] or not results["ids"][0]:
            return []
        matches = []
        for object_id, meta, distance in zip(
            results["ids"][0],
            results["metadatas"][0],
            results["distances"][0],
        ):
            matches.append(
                {
                    "id": object_id,
                    "similarity": 1.0 - float(distance),
                    **meta,
                }
            )

        return matches

    def get_objects_by_class(self, class_name):
        """
        Return all persistent objects of a given YOLO class.
        """
        result = self.collection.get(
            where={"class_name": class_name},
            include=["metadatas"],
        )
        objects = []
        for object_id, metadata in zip(
            result["ids"],
            result["metadatas"],
        ):
            objects.append(
                {
                    "id": object_id,
                    **metadata,
                }
            )
        return objects