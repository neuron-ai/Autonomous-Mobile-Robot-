import unittest

from robot_navigation_manager.ownership import Ownership, State


class OwnershipTest(unittest.TestCase):
    def test_exclusive_owner_and_terminal_transition(self):
        policy = Ownership()
        self.assertTrue(policy.arm(True, True))
        self.assertTrue(policy.acquire(State.AUTONOMOUS, 0, True))
        self.assertFalse(policy.acquire(State.MANUAL, 0, True))
        self.assertFalse(policy.command(State.MANUAL, 0, .1, 0, True))
        policy.release()
        self.assertEqual(policy.state, State.TRANSITION)
        policy.terminal(False)
        self.assertFalse(policy.acquire(State.MANUAL, 0, True))
        policy.terminal(True)
        self.assertEqual(policy.state, State.DISARMED)

    def test_expiry(self):
        policy = Ownership()
        self.assertTrue(policy.arm(True, True))
        self.assertTrue(policy.acquire(State.MANUAL, 0, True))
        self.assertFalse(policy.command(State.MANUAL, .25, .1, 0, True))
        self.assertEqual(policy.state, State.DISARMED)

    def test_availability_and_authorization(self):
        policy = Ownership()
        self.assertFalse(policy.arm(False, True))
        self.assertFalse(policy.arm(True, False))
        self.assertTrue(policy.arm(True, True))
        self.assertFalse(policy.acquire(State.MANUAL, 0, False))
        self.assertTrue(policy.acquire(State.AUTONOMOUS, 0, True))
        self.assertFalse(policy.command(State.AUTONOMOUS, 0, .1, 0, False))
        self.assertEqual(policy.state, State.FAULT)
        policy.estop()
        self.assertFalse(policy.arm(True, True))
