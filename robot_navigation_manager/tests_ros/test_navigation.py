"""Use installed message types with fake ROS publishers and Nav2 action endpoints."""
from concurrent.futures import Future
import json
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Time
from std_msgs.msg import String

from robot_navigation_manager.navigation import NavigationManager


class NavigationHarness:
    active = None

    def __init__(self):
        self.seen = set()
        self.has_ownership = Mock(return_value=True)
        self.action = Mock()
        self.result = Mock()
        self.status = Mock()
        self.location = Mock()
        self.get_parameter = Mock(return_value=SimpleNamespace(value="restaurant_floor_01"))
        self.get_clock = Mock()
        self.get_clock.return_value.now.return_value.to_msg.return_value = Time()
        self.submission = Future()
        self.terminal_result = Future()
        self.cancel_response_future = Future()
        self.action.send_goal_async.return_value = self.submission
        self.handle = Mock(accepted=True)
        self.handle.get_result_async.return_value = self.terminal_result
        self.handle.cancel_goal_async.return_value = self.cancel_response_future

    decode = staticmethod(NavigationManager.decode)
    publish = NavigationManager.publish
    request = NavigationManager.request
    destination = staticmethod(NavigationManager.destination)
    location_response = NavigationManager.location_response
    submit = NavigationManager.submit
    check_ownership = NavigationManager.check_ownership
    accepted = NavigationManager.accepted
    cancel = NavigationManager.cancel
    request_cancel = NavigationManager.request_cancel
    cancel_response = NavigationManager.cancel_response
    completed = NavigationManager.completed
    unknown = NavigationManager.unknown
    finish = NavigationManager.finish


def request(identifier="1", **kwargs):
    data = dict(task_id="task", navigation_id=identifier, target_type="table", target_id="T2")
    return String(data=json.dumps(data | kwargs))


def location(manager, **fields):
    query = json.loads(manager.location.publish.call_args.args[0].data)
    row = dict(location_id=query["location_id"], frame_id="map",
               map_id="restaurant_floor_01", navigation_ready=True, status="VERIFIED",
               approach_pose=dict(x=1, y=2, yaw=0)) | fields
    manager.location_response(String(data=json.dumps(dict(
        request_id=query["request_id"], ok=True, action="get_location", location=row))))


def status(publisher):
    return json.loads(publisher.publish.call_args.args[0].data)["status"]


class NavigationTest(unittest.TestCase):
    def test_rejection_and_overlap(self):
        manager = NavigationHarness()
        manager.has_ownership.return_value = False
        manager.request(request())
        self.assertEqual(status(manager.result), "FAILED")
        manager.has_ownership.return_value = True
        manager.action.server_is_ready.return_value = False
        manager.request(request())
        manager.action.send_goal_async.assert_not_called()
        manager.action.server_is_ready.return_value = True
        manager.request(request(target_id=None))
        manager.action.send_goal_async.assert_not_called()
        manager.request(request())
        manager.request(request("2"))
        location(manager)
        manager.action.send_goal_async.assert_called_once()
        manager.submission.set_result(manager.handle)
        manager.terminal_result.set_result(SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED))
        self.assertIsNone(manager.active)
        self.assertEqual(status(manager.result), "SUCCEEDED")

    def test_cancel_before_acceptance_waits_for_terminal(self):
        manager = NavigationHarness()
        manager.request(request())
        location(manager)
        manager.cancel(request("other"))
        self.assertFalse(manager.active["cancel"])
        manager.cancel(request())
        manager.submission.set_result(manager.handle)
        manager.handle.cancel_goal_async.assert_called_once()
        manager.cancel_response_future.set_result(SimpleNamespace(goals_canceling=[]))
        self.assertEqual(status(manager.status), "FAULT")
        self.assertIsNotNone(manager.active)
        manager.result.publish.assert_not_called()
        manager.terminal_result.set_result(SimpleNamespace(status=GoalStatus.STATUS_CANCELED))
        self.assertEqual(status(manager.result), "ABORTED")
        self.assertIsNone(manager.active)

    def test_fsm_aliases_and_verified_pose(self):
        for kind, target, expected in [
            ("pickup_station", "delivery_station", "KITCHEN"),
            ("pickup_station", "KITCHEN", "KITCHEN"),
            ("home_station", "dock", "HOME_DOCK"),
            ("home_station", "HOME_DOCK", "HOME_DOCK"),
            ("table", "T2", "TABLE_2"),
            ("table", "TABLE_2", "TABLE_2"),
        ]:
            with self.subTest(target=target):
                manager = NavigationHarness()
                manager.request(request(target_type=kind, target_id=target))
                self.assertEqual(manager.active["location_id"], expected)
                manager.location_response(String(data='{"request_id": "unrelated"}'))
                manager.action.send_goal_async.assert_not_called()
                location(manager)
                goal = manager.action.send_goal_async.call_args.args[0]
                self.assertEqual(goal.pose.header.frame_id, "map")
                self.assertEqual((goal.pose.pose.position.x, goal.pose.pose.position.y), (1, 2))

    def test_invalid_location(self):
        for fields in [dict(map_id="other"), dict(frame_id="odom"),
                       dict(location_id="TABLE_3"), dict(status="UNVERIFIED"),
                       dict(navigation_ready=False), dict(approach_pose=None),
                       dict(approach_pose=dict(x=float("nan"), y=0, yaw=0))]:
            with self.subTest(fields=fields):
                manager = NavigationHarness()
                manager.request(request())
                location(manager, **fields)
                self.assertEqual(status(manager.result), "FAILED")
                manager.action.send_goal_async.assert_not_called()

    def test_lookup_cancel_timeout_and_duplicate(self):
        for cancel in (False, True):
            manager = NavigationHarness()
            manager.request(request())
            manager.request(request())
            self.assertEqual(status(manager.status), "REJECTED")
            manager.location.publish.assert_called_once()
            if cancel:
                manager.cancel(request())
            else:
                with patch("robot_navigation_manager.navigation.time.monotonic",
                           return_value=manager.active["deadline"]):
                    manager.check_ownership()
            location(manager)
            self.assertEqual(status(manager.result), "ABORTED" if cancel else "FAILED")
            manager.action.send_goal_async.assert_not_called()

    def test_execution_timeout_keeps_reservation_until_terminal(self):
        manager = NavigationHarness()
        manager.request(request())
        location(manager)
        manager.submission.set_result(manager.handle)
        with patch("robot_navigation_manager.navigation.time.monotonic",
                   return_value=manager.active["deadline"]):
            manager.check_ownership()
        manager.handle.cancel_goal_async.assert_called_once()
        with patch("robot_navigation_manager.navigation.time.monotonic",
                   return_value=manager.active["deadline"]):
            manager.check_ownership()
        self.assertEqual(status(manager.status), "FAULT")
        self.assertIsNotNone(manager.active)
        manager.terminal_result.set_result(SimpleNamespace(status=GoalStatus.STATUS_CANCELED))
        result = json.loads(manager.result.publish.call_args.args[0].data)
        self.assertEqual((result["task_id"], result["navigation_id"], result["status"]),
                         ("task", "1", "ABORTED"))
