import json
import math
import re
import time
import uuid

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String
from unique_identifier_msgs.msg import UUID


TERMINAL = {
    GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
    GoalStatus.STATUS_ABORTED: "ABORTED",
    GoalStatus.STATUS_CANCELED: "ABORTED",
}


class NavigationManager(Node):
    def __init__(self):
        super().__init__("navigation_manager")
        self.declare_parameter("map_id", "restaurant_floor_01")
        self.active = None
        self.seen = set()
        self.action = ActionClient(self, NavigateToPose, "/automus/nav2/navigate_to_pose")
        self.result = self.create_publisher(String, "/restaurant/navigation_result", 10)
        self.status = self.create_publisher(String, "/restaurant/navigation_status", 10)
        self.create_subscription(String, "/restaurant/navigation_request", self.request, 10)
        self.create_subscription(String, "/restaurant/navigation_cancel", self.cancel, 10)
        self.location = self.create_publisher(String, "/restaurant/location_manager/command", 10)
        self.create_subscription(
            String, "/restaurant/location_manager/response", self.location_response, 10)
        self.create_timer(0.1, self.check_ownership)

    def has_ownership(self):
        # Hard gate until the manager's grant and publisher authorization are verified.
        return False

    def check_ownership(self):
        record = self.active
        if record is None:
            return
        now = time.monotonic()
        available = self.has_ownership() and self.action.server_is_ready()
        if record["phase"] == "RESOLVING":
            if not available or now >= record["deadline"]:
                self.finish("FAILED", "location lookup timed out or navigation unavailable")
            return
        if not available or (record["phase"] == "ACTIVE" and now >= record["deadline"]):
            self.request_cancel()
        if now >= record["deadline"] and (record["phase"] == "SUBMITTING" or record["cancel"]):
            self.request_cancel()
            self.unknown("goal acceptance or cancellation deadline exceeded")

    def publish(self, publisher, record, status, reason=""):
        data = {key: record[key] for key in ("task_id", "navigation_id")}
        data.update(status=status, reason=reason)
        if "goal_id" in record:
            data["goal_id"] = record["goal_id"]
        publisher.publish(String(data=json.dumps(data)))

    @staticmethod
    def decode(msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return None
        if not isinstance(data, dict) or not all(
            isinstance(data.get(key), str) and data[key].strip()
            for key in ("task_id", "navigation_id")
        ):
            return None
        return data

    def request(self, msg):
        data = self.decode(msg)
        if data is None:
            return
        key = (data["task_id"], data["navigation_id"])
        if key in self.seen:
            self.publish(self.status, data, "REJECTED", "duplicate request")
            return
        if self.active or not self.has_ownership() or not self.action.server_is_ready():
            self.publish(self.result, data, "FAILED", "autonomous ownership or Nav2 unavailable")
            return
        location_id = self.destination(data)
        if location_id is None:
            self.publish(self.result, data, "FAILED", "unsupported navigation destination")
            return
        record = {name: data[name] for name in ("task_id", "navigation_id")}
        record.update(location_id=location_id, request_id=str(uuid.uuid4()),
                      phase="RESOLVING", deadline=time.monotonic() + 5.0)
        self.seen.add(key)
        self.active = record
        self.publish(self.status, record, "RESOLVING")
        self.location.publish(String(data=json.dumps({
            "action": "get_location", "request_id": record["request_id"],
            "location_id": location_id,
        })))

    @staticmethod
    def destination(data):
        target = data.get("target_id")
        if not isinstance(target, str):
            return None
        target = target.strip().upper()
        kind = data.get("target_type")
        if kind == "pickup_station" and target in ("KITCHEN", "DELIVERY_STATION"):
            return "KITCHEN"
        if kind == "home_station" and target in ("DOCK", "HOME_DOCK"):
            return "HOME_DOCK"
        if kind == "table":
            match = re.fullmatch(r"(?:T|TABLE_)([1-9][0-9]*)", target)
            if match:
                return f"TABLE_{match[1]}"
        return None

    def location_response(self, msg):
        record = self.active
        if record is None or record["phase"] != "RESOLVING":
            return
        try:
            reply = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(reply, dict) or reply.get("request_id") != record["request_id"]:
            return
        if (time.monotonic() >= record["deadline"] or not self.has_ownership()
                or not self.action.server_is_ready()):
            self.finish("FAILED", "lookup expired or navigation unavailable")
            return
        location = reply.get("location")
        map_id = self.get_parameter("map_id").value
        if (reply.get("ok") is not True or reply.get("action") != "get_location"
                or not isinstance(location, dict) or not map_id
                or location.get("location_id") != record["location_id"]
                or location.get("map_id") != map_id or location.get("frame_id") != "map"
                or location.get("status") != "VERIFIED"
                or location.get("navigation_ready") is not True):
            self.finish("FAILED", "verified destination on configured map required")
            return
        pose = location.get("approach_pose")
        values = [pose.get(axis) for axis in ("x", "y", "yaw")] if isinstance(pose, dict) else []
        if len(values) != 3 or not all(
            type(value) in (int, float) and abs(value) <= 1_000_000 and math.isfinite(value)
            for value in values
        ):
            self.finish("FAILED", "invalid approach pose")
            return
        self.submit(record, *values)

    def submit(self, record, x, y, yaw):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        goal_id = uuid.uuid4()
        record.update(phase="SUBMITTING", goal_id=str(goal_id), handle=None,
                      cancel=False, cancel_sent=False,
                    deadline=time.monotonic() + 5.0, fault_reported=False)
        self.publish(self.status, record, "SUBMITTING")
        try:
            future = self.action.send_goal_async(goal, goal_uuid=UUID(uuid=list(goal_id.bytes)))
            future.add_done_callback(self.accepted)
        except Exception:
            self.unknown("submission outcome unknown")

    def accepted(self, future):
        try:
            handle = future.result()
            if not handle.accepted:
                self.finish("FAILED", "Nav2 rejected goal")
                return
            record = self.active
            record["handle"] = handle
            record["phase"] = "ACTIVE"
            if not record["cancel"]:
                record["deadline"] = time.monotonic() + 120.0
            result = handle.get_result_async()
            result.add_done_callback(self.completed)
            if record is not self.active:
                return
            if record["cancel"]:
                self.request_cancel()
            else:
                self.publish(self.status, self.active, "ACTIVE")
        except Exception:
            self.unknown("goal acceptance or result channel unknown")

    def cancel(self, msg):
        data = self.decode(msg)
        if data and self.active and all(
            data[key] == self.active[key] for key in ("task_id", "navigation_id")
        ):
            self.request_cancel()

    def request_cancel(self):
        record = self.active
        if record["phase"] == "RESOLVING":
            self.finish("ABORTED", "canceled before goal submission")
            return
        if not record["cancel"]:
            record.update(cancel=True, deadline=time.monotonic() + 5.0)
        if record["handle"] is not None and not record["cancel_sent"]:
            record["cancel_sent"] = True
            self.publish(self.status, record, "CANCELING")
            try:
                record["handle"].cancel_goal_async().add_done_callback(
                    lambda future: self.cancel_response(record, future))
            except Exception:
                self.unknown("cancellation outcome unknown")

    def cancel_response(self, record, future):
        if record is not self.active:
            return
        try:
            accepted = any(bytes(goal.goal_id.uuid) == uuid.UUID(record["goal_id"]).bytes
                           for goal in future.result().goals_canceling)
        except Exception:
            accepted = False
        if not accepted:
            self.unknown("cancel unconfirmed; waiting for terminal goal result")

    def completed(self, future):
        try:
            status = TERMINAL.get(future.result().status)
        except Exception:
            status = None
        if status is None:
            self.unknown("terminal outcome unavailable")
        else:
            self.finish(status, "")

    def unknown(self, reason):
        # Retain the reservation when Nav2's terminal state cannot be established.
        if self.active and not self.active["fault_reported"]:
            self.active["fault_reported"] = True
            self.publish(self.status, self.active, "FAULT", reason)

    def finish(self, status, reason):
        record = self.active
        self.active = None
        self.publish(self.result, record, status, reason)
        self.publish(self.status, record, status, reason)


def main():
    rclpy.init()
    node = NavigationManager()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
