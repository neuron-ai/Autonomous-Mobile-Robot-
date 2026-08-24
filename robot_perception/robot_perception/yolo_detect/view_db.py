#!/usr/bin/env python3

import chromadb

DB_PATH = "/ssd/robot_ws/src/robot_perception/object_memory"

print("=" * 70)
print("CHROMADB OBJECT MEMORY")
print("=" * 70)

# ------------------------------------------------------------
# Connect to persistent database
# ------------------------------------------------------------

client = chromadb.PersistentClient(path=DB_PATH)

print("\nCollections:")
for collection in client.list_collections():
    print("  -", collection.name)

# ------------------------------------------------------------
# Open object collection
# ------------------------------------------------------------

collection = client.get_collection("objects")

print("\nCollection:")
print("  Name :", collection.name)
print("  Count:", collection.count())

# ------------------------------------------------------------
# Read stored objects
# ------------------------------------------------------------

data = collection.get(
    include=["metadatas"]
)

print("\n" + "=" * 70)
print("STORED OBJECTS")
print("=" * 70)

for i, object_id in enumerate(data["ids"]):

    meta = data["metadatas"][i]

    print("\n" + "-" * 70)

    print("Object ID :", object_id)

    print("Class     :", meta.get("class_name", "unknown"))

    print(
        "Position  : "
        f"x={meta.get('x', 0.0):.3f}, "
        f"y={meta.get('y', 0.0):.3f}, "
        f"z={meta.get('z', 0.0):.3f}"
    )

    print(
        "Depth     : "
        f"{meta.get('depth', 0.0):.3f} m"
    )

    print(
        "Score     : "
        f"{meta.get('score', 0.0):.3f}"
    )

    print(
        "Frame     : "
        f"{meta.get('frame_id', 'unknown')}"
    )

    print(
        "Updated   : "
        f"{meta.get('updated_count', 0)} times"
    )

    print(
        "Timestamp : "
        f"{meta.get('timestamp', 'unknown')}"
    )

print("\n" + "=" * 70)
print("END")
print("=" * 70)