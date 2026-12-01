"""Real detector algorithm + core/bridge; feedback/futures are synthetic, no ROS/Gazebo."""
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'ros2_ws/src/carehome_navigation'))
sys.path.insert(0, str(ROOT/'ros2_ws/src/carehome_task_manager'))
from carehome_navigation.blockage_detector import BlockageDetector, DetectorConfig
from carehome_task_manager.integration import DeliverySession, DestinationRegistry
from carehome_task_manager.nav2_bridge import Nav2Bridge
from task_manager import DeliveryRequest, PolicyConfig, BlockageObservation, BlockageStatus
from task_manager.mocks import ManualClock
from tests.test_ros_boundary import FakeClient, FakeHandle


class DetectorPolicyTests(unittest.TestCase):
    def setUp(self):
        self.clock, self.client = ManualClock(1), FakeClient()
        self.bridge = Nav2Bridge(self.client, lambda attempt: attempt.destination_id,
                                 steady_clock=self.clock)
        destinations = DestinationRegistry.from_dict({
            'map_session_id': 'synthetic', 'frame_id': 'map', 'test_fixture': True,
            'provenance': 'synthetic transport/policy fixture',
            'destinations': {room: dict(x=1, y=1, yaw=0) for room in ('room_1', 'room_2')}},
            allow_test_fixtures=True)
        # Deliberately shortened test budgets, not runtime tuning or validation.
        self.session = DeliverySession(self.bridge, destinations, self.clock, 'synthetic',
                                       policy=PolicyConfig(blockage_threshold_s=5,
                                                           retry_cooldown_s=2, max_attempts=2))
        self.manager = self.session.manager
        self.bridge.manager = self.manager
        self.session.apply_readiness(run_id='synthetic', timestamp=1, phase='DELIVERING',
                                     ready=True, owner='DELIVERY', ownership_id='grant',
                                     map_session_id='synthetic')
        self.detector = BlockageDetector(DetectorConfig(no_progress_s=3))
        self.detector.on_ownership('synthetic', 'grant', True)
        self.offset = 0
        self.observations = []

    def sync(self):
        for event in self.manager.events[self.offset:]:
            request = self.manager._requests.get(event['request_id'])
            if event['event_type'] == 'state_changed':
                self.detector.on_status('synthetic', request.request_id, request.destination_id,
                                        event['details']['new_state'], event['attempt_id'], event['timestamp'])
            if event['event_type'] == 'navigation_feedback':
                self.detector.on_feedback('synthetic', event['attempt_id'], event['timestamp'],
                                          event['details']['distance_remaining'])
        self.offset = len(self.manager.events)

    def start(self, room, priority):
        self.manager.add(DeliveryRequest(room, room, priority, self.clock()))
        self.session.dispatch()
        self.handle = FakeHandle()
        self.client.sent[-1][1].set_result(self.handle)
        self.sync()

    def step(self, distance):
        self.clock.advance(1)
        self.client.sent[-1][2](SimpleNamespace(feedback=SimpleNamespace(distance_remaining=distance)))
        self.sync()
        observation = self.detector.tick(self.clock())
        if observation:
            self.observations.append(observation)
            fields = {name: observation[name] for name in (
                'run_id', 'attempt_id', 'ownership_id', 'destination_id',
                'observation_id', 'source', 'timestamp', 'valid_until')}
            fields['status'] = BlockageStatus(observation['status'])
            self.assertTrue(self.manager.on_blockage(BlockageObservation(**fields)))
        self.manager.tick()
        self.sync()

    def result(self, status):
        self.handle.result.set_result(SimpleNamespace(status=status,
                                     result=SimpleNamespace(error_code=0, error_msg='synthetic')))
        self.sync()

    def stall_until_cancelling(self):
        for _ in range(15):
            self.step(5)
            if self.manager.state_of('room_2').value == 'CANCELLING':
                return
        self.fail('real detector output did not initiate policy cancellation')

    def test_persistent_detector_output_postpones_serves_other_room_then_bounds_retry(self):
        self.start('room_2', 3)
        self.manager.add(DeliveryRequest('room_1', 'room_1', 1, self.clock()))
        self.stall_until_cancelling()
        original = self.manager.active
        self.handle.cancel.set_result(SimpleNamespace(return_code=0, goals_canceling=[
            SimpleNamespace(goal_id=self.handle.goal_id)]))
        self.assertIsNone(self.session.dispatch())
        self.assertEqual(self.manager.active, original)
        self.assertEqual(len(self.client.sent), 1)
        self.result(5)
        self.assertEqual(self.manager.state_of('room_2').value, 'POSTPONED')
        self.session.dispatch()
        self.assertEqual(self.manager.active.destination_id, 'room_1')
        self.handle = FakeHandle()
        self.client.sent[-1][1].set_result(self.handle)
        self.sync()
        self.step(3)
        self.result(4)
        self.assertEqual(self.manager.state_of('room_1').value, 'DELIVERED')
        self.clock.advance(2)
        self.session.dispatch()
        self.handle = FakeHandle()
        self.client.sent[-1][1].set_result(self.handle)
        self.sync()
        self.stall_until_cancelling()
        self.result(5)
        self.assertEqual(self.manager.state_of('room_2').value, 'FAILED')
        self.assertTrue(any(e['event_type'] == 'staff_alert' for e in self.manager.events))
        self.assertEqual(self.manager.attempts_of('room_2'), 2)

    def test_temporary_detector_blockage_recovers_before_postponement(self):
        self.start('room_2', 3)
        for distance in [5]*6 + [4.5, 4, 3.5]:
            self.step(distance)
        self.assertIn('BLOCKED', {o['status'] for o in self.observations})
        self.assertEqual(self.handle.cancel_calls, 0)
        self.result(4)
        self.assertEqual(self.manager.state_of('room_2').value, 'DELIVERED')
        self.assertFalse(any(e['event_type'] == 'request_postponed' for e in self.manager.events))
