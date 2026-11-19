"""ROS-independent checks of policy/session wiring; real ROS tests run separately."""
import unittest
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
        self.clock.advance(300)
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
