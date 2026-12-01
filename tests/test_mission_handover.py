"""Ownership decisions with synthetic health and futures, not a Gazebo mission."""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros2_ws/src/carehome_navigation'))
from carehome_navigation.mission import MissionController
from tests import test_ros_boundary as boundary
from tests.test_ros_boundary import registry
from carehome_task_manager.integration import DeliverySession, DestinationRegistry


class MissionTests(unittest.TestCase):
    def setUp(self):
        self.mission = MissionController()
        self.inputs = dict(healthy=True, exploration_quiescent=True,
                           delivery_ready=False, delivery_quiescent=True,
                           destinations_valid=True)

    def step(self, **changes):
        self.inputs.update(changes)
        return self.mission.step(**self.inputs)

    def test_start_requires_delivery_quiescence(self):
        self.assertEqual(self.step(delivery_quiescent=False), ())
        self.assertEqual(self.step(delivery_quiescent=True), ('START_EXPLORATION',))

    def test_handover_waits_for_terminal_exploration_result(self):
        self.step()
        self.mission.exploration_finished('COMPLETE')
        self.assertEqual(self.step(exploration_quiescent=False), ('STOP_EXPLORATION',))
        # A cancellation acknowledgement still leaves this input false.
        self.assertEqual(self.step(), ('STOP_EXPLORATION',))
        self.assertEqual(self.step(exploration_quiescent=True), ('GRANT_DELIVERY',))
        self.assertEqual(self.mission.phase, 'GRANTING')
        self.assertEqual(self.step(), ())
        self.mission.grant_response(True)
        self.assertEqual(self.mission.phase, 'DELIVERING')

    def test_invalid_destinations_prevent_readiness_after_complete_exploration(self):
        self.step()
        self.mission.exploration_finished('COMPLETE')
        self.assertEqual(self.step(destinations_valid=False), ())
        self.assertEqual(self.mission.phase, 'WAITING_DESTINATIONS')
        self.assertEqual(self.step(destinations_valid=True), ('GRANT_DELIVERY',))

    def test_failed_or_partial_exploration_never_grants_delivery(self):
        for outcome in ('PARTIAL', 'FAILED', 'TIMEOUT'):
            self.setUp()
            self.step()
            self.mission.exploration_finished(outcome)
            self.assertEqual(self.step(), ())
            self.assertEqual(self.mission.phase, 'STOPPED')
            self.assertEqual(self.mission.outcome, outcome)

    def test_readiness_loss_cancels_then_waits_for_delivery_terminal_state(self):
        self.step()
        self.mission.exploration_finished('COMPLETE')
        self.step()
        self.mission.grant_response(True)
        self.assertEqual(self.step(healthy=False, delivery_ready=True,
                                   delivery_quiescent=False), ('REVOKE_DELIVERY',))
        self.assertEqual(self.step(delivery_ready=False), ('REVOKE_DELIVERY',))
        self.assertNotEqual(self.mission.phase, 'STOPPED')
        self.assertEqual(self.step(delivery_quiescent=True), ())
        self.assertEqual(self.mission.phase, 'STOPPED')

    def test_stop_during_pending_grant_reconciles_instead_of_declaring_stopped(self):
        self.step()
        self.mission.exploration_finished('COMPLETE')
        self.step()
        self.mission.stop('operator stop')
        self.assertEqual(self.step(), ())  # pending service could still grant ownership
        self.assertNotEqual(self.mission.phase, 'STOPPED')
        self.mission.grant_response(True)
        self.assertEqual(self.step(delivery_ready=True), ('REVOKE_DELIVERY',))

    def test_health_loss_with_pending_exploration_acceptance_retains_owner(self):
        self.step()
        self.assertEqual(self.step(healthy=False, exploration_quiescent=False), ('STOP_EXPLORATION',))
        self.assertNotEqual(self.mission.phase, 'STOPPED')
        self.assertEqual(self.step(exploration_quiescent=True), ())
        self.assertEqual(self.mission.phase, 'STOPPED')


class ReloadTests(unittest.TestCase):
    # Reuse only the boundary fixture helpers, without re-running inherited tests.
    setUp = boundary.BoundaryTests.setUp
    grant = boundary.BoundaryTests.grant
    submit = boundary.BoundaryTests.submit
    accept = boundary.BoundaryTests.accept
    result = boundary.BoundaryTests.result
    def test_reload_requires_revoked_and_terminal_navigation(self):
        self.submit()
        handle = self.accept()
        with self.assertRaises(ValueError):
            self.session.replace_destinations(registry())
        self.grant(ready=False, owner='NONE')
        with self.assertRaises(ValueError):
            self.session.replace_destinations(registry())
        self.result(handle, status=5)
        replacement = registry()
        self.session.replace_destinations(replacement)
        self.assertIs(self.session.destinations, replacement)
        self.assertIs(self.manager._path_costs, replacement)

    def test_real_registry_requires_map_frame(self):
        with self.assertRaises(ValueError):
            DestinationRegistry.from_dict({
                'test_fixture': False, 'provenance': 'operator label', 'frame_id': 'odom',
                'map_session_id': 'session', 'destinations': {}})

    def test_expired_readiness_lease_cancels_but_retains_reservation(self):
        leased = DeliverySession(self.bridge, registry(), self.clock, 'run',
                                 lease_s=2, lease_clock=self.clock)
        self.session = leased
        self.manager = leased.manager
        self.bridge.manager = leased.manager
        self.grant()
        attempt = self.submit()
        handle = self.accept()
        self.clock.advance(3)
        self.assertIsNone(leased.dispatch())
        self.assertFalse(leased.ready)
        self.assertEqual(handle.cancel_calls, 1)
        self.assertEqual(leased.manager.active, attempt)
        self.result(handle, status=5)
        self.assertTrue(leased.quiescent)
