"""ROS-independent checks of policy/session wiring; real ROS tests run separately."""
import unittest
import importlib.util
from tests.test_ros_boundary import FakeClient, FakeHandle, registry
from task_manager import DeliveryRequest, RequestState, PolicyConfig, FailureReason, NavigationOutcome
from task_manager.mocks import ManualClock
from carehome_task_manager.integration import DeliverySession
from carehome_task_manager.nav2_bridge import Nav2Bridge
from types import SimpleNamespace


class AdaptiveBoundaryTests(unittest.TestCase):
    def setUp(self):
        self.clock=ManualClock(10)
        self.client=FakeClient()
        self.bridge=Nav2Bridge(self.client,lambda a:a.destination_id,steady_clock=self.clock)
        self.session=DeliverySession(self.bridge,registry(),self.clock,'run',policy=PolicyConfig())
        self.bridge.manager=self.session.manager
        self.manager=self.session.manager
        self.session.apply_readiness(run_id='run',timestamp=10,phase='DELIVERING',ready=True,
                                     owner='DELIVERY',ownership_id='grant',map_session_id='test-map')

    def test_timeout_maintained_even_without_action_server_or_readiness(self):
        self.manager.add(DeliveryRequest('r','missing',3,0))
        self.client.ready=False
        self.clock.advance(self.manager.policy.request_timeout_s)
        self.session.dispatch()
        self.assertEqual(self.manager.state_of('r'),RequestState.FAILED)
        self.assertEqual(self.client.sent,[])

    def test_postponed_request_is_reassessed_by_session(self):
        self.manager.add(DeliveryRequest('r','room_2',3,0))
        a=self.session.dispatch(); handle=FakeHandle()
        self.client.sent[-1][1].set_result(handle)
        self.manager.on_result(a.attempt_id,NavigationOutcome.FAILED,
                               failure=FailureReason.NO_PATH)
        self.clock.advance(20)
        self.assertEqual(self.session.dispatch().request_id,'r')

    def test_unknown_ros_abort_is_not_assumed_retryable(self):
        self.manager.add(DeliveryRequest('r','room_2',3,0))
        self.session.dispatch(); handle=FakeHandle()
        self.client.sent[-1][1].set_result(handle)
        handle.result.set_result(SimpleNamespace(status=6,result=SimpleNamespace(error_code=0,error_msg='unknown')))
        self.assertEqual(self.manager.state_of('r'),RequestState.FAILED)


class ExplicitNoPathBoundaryTests(unittest.TestCase):
    """Synthetic action futures exercise the real default delivery adapter/core."""
    def setUp(self):
        from carehome_task_manager.integration import DestinationRegistry
        self.clock=ManualClock(10);self.client=FakeClient()
        self.bridge=Nav2Bridge(self.client,lambda a:a.destination_id,steady_clock=self.clock)
        destinations=DestinationRegistry.from_dict({
            'map_session_id':'test-map','frame_id':'map','test_fixture':False,
            'provenance':'synthetic same-session manual labels for policy/adapter regression',
            'destinations':{r:dict(x=i,y=0,yaw=0) for i,r in enumerate(('room_1','room_2'),1)}})
        self.session=DeliverySession(self.bridge,destinations,self.clock,'run',policy=PolicyConfig())
        self.manager=self.session.manager;self.bridge.manager=self.manager
        self.session.apply_readiness(run_id='run',timestamp=10,phase='DELIVERING',ready=True,
            owner='DELIVERY',ownership_id='grant',map_session_id='test-map')
        self.manager.add(DeliveryRequest('urgent','room_2',3,10))

    def complete(self,status=6,code=208,message='no valid path'):
        self.client.sent[-1][1].set_result(handle:=FakeHandle())
        handle.result.set_result(SimpleNamespace(status=status,
            result=SimpleNamespace(error_code=code,error_msg=message)))

    def test_explicit_no_path_postpones_serves_other_room_and_recovers_after_cooldown(self):
        self.manager.add(DeliveryRequest('other','room_1',1,10))
        first=self.session.dispatch();self.assertEqual(first.request_id,'urgent')
        self.complete()
        self.assertEqual(self.manager.state_of('urgent'),RequestState.POSTPONED)
        self.assertTrue(self.session.quiescent)
        second=self.session.dispatch();self.assertEqual(second.request_id,'other')
        self.complete(status=4,code=0,message='')
        self.assertEqual(self.manager.state_of('other'),RequestState.DELIVERED)
        self.clock.advance(19);self.assertIsNone(self.session.dispatch())
        self.clock.advance(1);retry=self.session.dispatch()
        self.assertEqual(retry.request_id,'urgent');self.assertNotEqual(retry.attempt_id,first.attempt_id)
        self.assertEqual(self.manager.attempts_of('urgent'),2)
        self.complete(status=4,code=0,message='')
        self.assertEqual(self.manager.state_of('urgent'),RequestState.DELIVERED)
        self.assertEqual(len(self.client.sent),3)
        result=[e for e in self.manager.events if e['event_type']=='navigation_result'][0]
        self.assertEqual(result['details']['failure'],'NO_PATH')

    def test_permanent_no_path_exhausts_existing_budget_and_does_not_restart(self):
        for i in range(3):
            self.assertIsNotNone(self.session.dispatch());self.complete()
            if i<2:self.clock.advance(20)
        self.assertEqual(self.manager.state_of('urgent'),RequestState.FAILED)
        self.assertEqual(self.manager.attempts_of('urgent'),3)
        self.assertTrue(any(e['event_type']=='staff_alert' for e in self.manager.events))
        self.clock.advance(100);self.assertIsNone(self.session.dispatch())
        self.assertEqual(len(self.client.sent),3)

    def test_no_path_does_not_renew_request_deadline(self):
        self.session.dispatch();self.complete()
        self.assertEqual(self.manager.state_of('urgent'),RequestState.POSTPONED)
        self.clock.advance(self.manager.policy.request_timeout_s);self.assertIsNone(self.session.dispatch())
        self.assertEqual(self.manager.state_of('urgent'),RequestState.FAILED)
        self.assertEqual(len(self.client.sent),1)

    def test_ambiguous_and_safety_errors_are_not_relabelled_by_error_text(self):
        # Jazzy untyped abort0, TF202, START_OCCUPIED205 and GOAL_OCCUPIED206.
        for code in (0,102,104,105,106,107,200,201,202,203,204,205,206,207,999):
            with self.subTest(code=code):
                self.setUp();self.session.dispatch();self.complete(code=code,message='blocked/no path')
                self.assertEqual(self.manager.state_of('urgent'),RequestState.FAILED)
                self.clock.advance(20);self.assertIsNone(self.session.dispatch())

    def test_contradictory_success_with_nonzero_error_remains_terminal_failure(self):
        self.session.dispatch();self.complete(status=4,code=208)
        self.assertEqual(self.manager.state_of('urgent'),RequestState.FAILED)

    @unittest.skipUnless(importlib.util.find_spec('nav2_msgs'), 'installed Jazzy action constant check')
    def test_installed_jazzy_no_path_constant_uses_retryable_mapping(self):
        from nav2_msgs.action import ComputePathToPose
        self.session.dispatch();self.complete(code=ComputePathToPose.Result.NO_VALID_PATH)
        self.assertEqual(self.manager.state_of('urgent'),RequestState.POSTPONED)

    def test_explicit_classifier_override_is_preserved(self):
        self.bridge.classify_failure=lambda status,code,message:FailureReason.INVALID_GOAL
        self.session.dispatch();self.complete()
        self.assertEqual(self.manager.state_of('urgent'),RequestState.FAILED)
