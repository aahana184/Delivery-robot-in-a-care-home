"""Synthetic grids exercise readiness policy; these are not navigation evidence."""
import sys
from pathlib import Path
import unittest
import importlib.util

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'ros2_ws/src/carehome_navigation'))
from carehome_navigation.exploration import Grid
from carehome_navigation.readiness import ResidualReadiness, operational_routes
from carehome_navigation.mission import MissionController


def room(unknown=((20, 20),)):
    width = height = 35
    values = [100 if x in (0,width-1) or y in (0,height-1) else 0
              for y in range(height) for x in range(width)]
    for x,y in unknown:
        values[y*width+x] = -1
    return Grid(width,height,.1,tuple(values))


class ResidualReadinessTests(unittest.TestCase):
    """Prospective project policy: observed destinations, explicit residuals."""
    def setUp(self):
        self.grid=room(tuple((x,y) for y in range(17,35) for x in range(19,25)))
        self.position=(.85,.85)
        self.labels={'room_1':(1.,1.),'room_2':(1.,2.),'room_3':(2.5,1.)}
        self.rule=ResidualReadiness()

    def observed(self,now=10.,grid=None,healthy=True,scan=True,correction=(0.,0.,0.)):
        self.rule.observe(now,grid or self.grid,self.position,correction,healthy=healthy,scan_fresh=scan)

    def assess(self,now=10.,**kwargs):
        return self.rule.assess(self.grid,self.grid,self.position,self.labels,now,**kwargs)

    def test_observed_destinations_allow_operational_readiness_with_large_unbounded_residuals(self):
        before=self.grid.data;self.observed();d=self.assess()
        self.assertTrue(d.ready,d.reason)
        self.assertEqual(d.outcome,'READY_FOR_DELIVERY_WITH_RESIDUALS')
        self.assertFalse(d.details['coverage_complete'])
        self.assertTrue(d.details['information_unbounded'])
        self.assertGreater(d.details['residual_unknown_m2'],.05)
        self.assertGreater(d.details['residual_frontier_cells'],0)
        self.assertEqual(self.grid.data,before)

    def test_mapping_growth_grid_phase_and_correction_are_not_delivery_completion_vetoes(self):
        self.observed(1.,grid=room(),correction=(0.,0.,0.))
        self.grid=Grid(self.grid.width,self.grid.height,self.grid.resolution,self.grid.data,(.01,.01,0.))
        self.observed(2.,correction=(.3,.1,.2))
        self.assertTrue(self.assess(now=2.).ready)

    def test_no_successful_stop_count_is_required(self):
        self.observed();self.assertTrue(self.assess().ready)

    def test_missing_required_room_label_rejects(self):
        self.observed();self.labels.pop('room_3')
        self.assertFalse(self.assess().ready)

    def test_unobserved_required_destination_rejects_even_with_other_rooms_labelled(self):
        self.observed();self.labels['room_3']=(2.05,2.05)
        self.assertFalse(self.assess().ready)

    def test_unconfigured_or_wrong_session_labels_reject(self):
        self.observed();self.assertFalse(self.assess(labels_valid=False).ready)

    def test_unknown_doorway_cannot_be_used_as_a_traversable_route(self):
        data=[100 if x in (0,49) or y in (0,49) or (x==25 and not 22<=y<=27) else 0 for y in range(50) for x in range(50)]
        for y in range(22,28):data[y*50+25]=-1
        self.grid=Grid(50,50,.1,tuple(data));self.labels['room_3']=(3.5,2.5)
        self.observed();d=self.assess();self.assertFalse(d.ready);self.assertIn('route',d.reason)

    def test_temporary_obstruction_of_required_route_prevents_readiness(self):
        self.observed();data=list(self.grid.data)
        for y in range(35):data[y*35+16]=100
        master=Grid(35,35,.1,tuple(data))
        d=self.rule.assess(self.grid,master,self.position,self.labels,10.)
        self.assertFalse(d.ready);self.assertIn('route',d.reason)

    def test_unsafe_current_pose_or_destination_stopping_disk_rejects(self):
        self.observed();self.labels['room_1']=(.35,.85)
        self.assertFalse(self.assess().ready)
        self.setUp();self.position=(.15,.15);self.observed()
        self.assertFalse(self.assess().ready)

    def test_missing_or_stale_current_mapping_sensor_evidence_rejects(self):
        self.assertFalse(self.assess().ready)
        self.observed();self.assertFalse(self.assess(now=16.).ready)
        for healthy,scan in ((False,True),(True,False)):
            self.observed(healthy=healthy,scan=scan);self.assertFalse(self.assess().ready)

    def test_nonfinite_or_backward_current_evidence_rejects(self):
        self.observed();self.observed(9.)
        self.assertFalse(self.assess(now=9.).ready)
        self.observed(correction=(float('nan'),0.,0.));self.assertFalse(self.assess().ready)

    def test_clearance_configuration_must_be_finite_positive(self):
        for opts in ({'clearance':0.},{'clearance':float('nan')},{'tolerance':-.1}):
            with self.assertRaises(ValueError):ResidualReadiness(**opts)

    def test_new_outcome_still_waits_for_terminal_goal_and_valid_destinations(self):
        c=MissionController();inputs=dict(healthy=True,exploration_quiescent=True,delivery_ready=False,delivery_quiescent=True,destinations_valid=True)
        c.step(**inputs);c.exploration_finished('READY_FOR_DELIVERY_WITH_RESIDUALS')
        inputs['exploration_quiescent']=False
        self.assertEqual(c.step(**inputs),('STOP_EXPLORATION',))
        inputs.update(exploration_quiescent=True,destinations_valid=False);self.assertEqual(c.step(**inputs),())
        inputs['destinations_valid']=True;self.assertEqual(c.step(**inputs),('GRANT_DELIVERY',))
        self.assertEqual(c.outcome,'READY_FOR_DELIVERY_WITH_RESIDUALS')

    def test_old_pilot_outcome_does_not_authorise_a_new_grant(self):
        c=MissionController();c.phase='EXPLORING'
        with self.assertRaises(ValueError):c.exploration_finished('MISSION_READY_WITH_RESIDUALS')

    @unittest.skipUnless(sys.platform=='linux' and importlib.util.find_spec('rclpy'),'native mission adapter requires Jazzy ROS imports')
    def test_adapter_revalidates_current_routes_labels_and_localisation_before_grant(self):
        import json,tempfile
        from types import SimpleNamespace as S
        from carehome_navigation.mission_node import MissionNode
        self.observed()
        with tempfile.TemporaryDirectory() as directory:
            f=Path(directory)/'labels.json';f.write_text(json.dumps({'map_session_id':'sensor-session','frame_id':'map','test_fixture':False,'provenance':'manual synthetic association','destinations':{k:dict(x=v[0],y=v[1],yaw=0.) for k,v in self.labels.items()}}))
            stub=S(filename=str(f),map_session_id='sensor-session',required_rooms=list(self.labels),grid=self.grid,clearance=.22,controller=S(outcome='READY_FOR_DELIVERY_WITH_RESIDUALS',phase='WAITING_DESTINATIONS'),selection_used=S(grid=self.grid,stamp=10.),residual_readiness=self.rule,localisation_coherent=True,tf=S(lookup_transform=lambda *args:S(transform=S(translation=S(x=.85,y=.85)))),get_clock=lambda:S(now=lambda:S(nanoseconds=10_000_000_000)),_elapsed=lambda:10.)
            self.assertIsNotNone(MissionNode._validate_destinations(stub))
            stub.localisation_coherent=False;self.assertIsNone(MissionNode._validate_destinations(stub))
            stub.localisation_coherent=True;stub.map_session_id='different';self.assertIsNone(MissionNode._validate_destinations(stub))
            stub.map_session_id='sensor-session';data=list(self.grid.data)
            for y in range(35):data[y*35+16]=100
            stub.selection_used=S(grid=Grid(35,35,.1,tuple(data)),stamp=10.)
            self.assertIsNone(MissionNode._validate_destinations(stub))


    @unittest.skipUnless(sys.platform=='linux' and importlib.util.find_spec('rclpy'),'native mission adapter requires Jazzy ROS imports')
    def test_route_change_while_grant_pending_revokes_accepted_grant_before_use(self):
        import json,hashlib,tempfile
        from concurrent.futures import Future
        from types import SimpleNamespace as S
        from carehome_navigation.mission_node import MissionNode
        self.observed()
        with tempfile.TemporaryDirectory() as directory:
            f=Path(directory)/'labels.json';f.write_text(json.dumps({'map_session_id':'sensor-session','frame_id':'map','test_fixture':False,'provenance':'manual synthetic adapter association','destinations':{k:dict(x=v[0],y=v[1],yaw=0.) for k,v in self.labels.items()}}))
            future=Future();controller=MissionController();controller.phase='GRANTING';controller._grant_pending=True;controller.outcome='READY_FOR_DELIVERY_WITH_RESIDUALS'
            stub=S(filename=str(f),map_session_id='sensor-session',required_rooms=list(self.labels),grid=self.grid,clearance=.22,controller=controller,selection_used=S(grid=self.grid,stamp=10.),residual_readiness=self.rule,localisation_coherent=True,tf=S(lookup_transform=lambda *args:S(transform=S(translation=S(x=.85,y=.85)))),get_clock=lambda:S(now=lambda:S(nanoseconds=10_000_000_000)),_elapsed=lambda:10.,readiness_pending=None,ownership=S(ready=False,quiescent=True,ownership_id='',map_session_id='',timestamp=0.),next_service_at=0.,readiness_client=S(service_is_ready=lambda:True,call_async=lambda req:future),run_id='run',delivery_origin=0.,grant_id='grant',validated_hash=hashlib.sha256(f.read_bytes()).hexdigest(),health=S(check=lambda *args:''),action=S(server_is_ready=lambda:True),_event=lambda *args:None)
            stub._validate_destinations=lambda:MissionNode._validate_destinations(stub)
            self.assertIsNotNone(stub._validate_destinations())
            MissionNode._readiness(stub,True)
            data=list(self.grid.data)
            for y in range(35):data[y*35+16]=100
            stub.grid=Grid(35,35,.1,tuple(data))
            future.set_result(S(accepted=True,quiescent=True,timestamp=10.,ownership_id='grant',map_session_id='sensor-session'))
            self.assertTrue(controller._stopping,'accepted grant must not become usable after route loss')
            self.assertFalse(controller._grant_pending);self.assertTrue(controller._granted)
            actions=controller.step(healthy=True,exploration_quiescent=True,delivery_ready=True,delivery_quiescent=True,destinations_valid=False)
            self.assertEqual(actions,('REVOKE_DELIVERY',));self.assertEqual(controller.phase,'STOPPING')


@unittest.skipUnless(sys.platform=='linux' and importlib.util.find_spec('rclpy'),
                     'native mission adapter requires Jazzy ROS imports')
class HandoverRouteTests(unittest.TestCase):
    """Real route certificate/controller; synthetic grids and service futures."""
    outcomes=('COMPLETE','READY_FOR_DELIVERY_WITH_RESIDUALS')

    def setUp(self):
        import tempfile
        self.directory=tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)

    def node(self,outcome):
        import json,hashlib
        from concurrent.futures import Future
        from types import SimpleNamespace as S
        from carehome_navigation.mission_node import MissionNode
        grid=room(unknown=())
        filename=Path(self.directory.name)/'labels.json'
        labels={'room_1':(1.,1.),'room_2':(1.,2.),'room_3':(2.5,1.)}
        filename.write_text(json.dumps({'map_session_id':'sensor-session','frame_id':'map',
            'test_fixture':False,'provenance':'manual synthetic association',
            'destinations':{k:dict(x=v[0],y=v[1],yaw=0.) for k,v in labels.items()}}))
        rule=ResidualReadiness()
        rule.observe(10.,grid,(.85,.85),(0.,0.,0.),healthy=True,scan_fresh=True)
        controller=MissionController();controller.phase='WAITING_DESTINATIONS';controller.outcome=outcome
        future=Future()
        node=S(filename=str(filename),map_session_id='sensor-session',required_rooms=list(labels),
            grid=grid,clearance=.22,controller=controller,selection_used=S(grid=grid,stamp=10.),
            residual_readiness=rule,localisation_coherent=True,
            tf=S(lookup_transform=lambda *args:S(transform=S(translation=S(x=.85,y=.85)))),
            get_clock=lambda:S(now=lambda:S(nanoseconds=10_000_000_000)),_elapsed=lambda:10.,
            readiness_pending=None,ownership=S(ready=False,quiescent=True,ownership_id='',map_session_id='',timestamp=0.),
            next_service_at=0.,readiness_client=S(service_is_ready=lambda:True,call_async=lambda req:future),
            run_id='run',delivery_origin=0.,grant_id='grant',
            validated_hash=hashlib.sha256(filename.read_bytes()).hexdigest(),
            health=S(check=lambda *args:''),action=S(server_is_ready=lambda:True),_event=lambda *args:None)
        node._validate_destinations=lambda:MissionNode._validate_destinations(node)
        return node,future

    @staticmethod
    def wall(grid,value):
        data=list(grid.data)
        for y in range(35):data[y*35+16]=value
        return Grid(35,35,.1,tuple(data))

    @staticmethod
    def step(node,quiescent=True):
        return node.controller.step(healthy=True,exploration_quiescent=quiescent,
            delivery_ready=node.ownership.ready,delivery_quiescent=node.ownership.quiescent,
            destinations_valid=bool(node._validate_destinations()))

    def test_both_outcomes_reject_invalid_current_route_and_destination_evidence(self):
        cases=('blocked_master','unknown_master','unknown_slam','stale_master',
               'missing_master','stale_health','incoherent_tf','wrong_session','unsafe_destination')
        for outcome in self.outcomes:
            for case in cases:
                with self.subTest(outcome=outcome,case=case):
                    node,_=self.node(outcome)
                    if case=='blocked_master':node.selection_used.grid=self.wall(node.grid,100)
                    elif case=='unknown_master':node.selection_used.grid=self.wall(node.grid,-1)
                    elif case=='unknown_slam':node.grid=self.wall(node.grid,-1)
                    elif case=='stale_master':node.selection_used.stamp=7.
                    elif case=='missing_master':node.selection_used=None
                    elif case=='stale_health':node.residual_readiness.observed_at=4.
                    elif case=='incoherent_tf':node.localisation_coherent=False
                    elif case=='wrong_session':node.map_session_id='other-session'
                    elif case=='unsafe_destination':
                        import json
                        f=Path(node.filename);data=json.loads(f.read_text())
                        data['destinations']['room_1']['x']=.35;f.write_text(json.dumps(data))
                    self.assertIsNone(node._validate_destinations(),case)
                    self.assertEqual(self.step(node),())
                    self.assertEqual(node.controller.phase,'WAITING_DESTINATIONS')

    def test_valid_routes_grant_only_after_matching_terminal_release_for_both_outcomes(self):
        from types import SimpleNamespace as S
        from tests.test_exploration import RunnerTests
        from tests.test_ros_boundary import FakeHandle
        from carehome_navigation.mission_node import MissionNode
        for outcome in self.outcomes:
            with self.subTest(outcome=outcome):
                node,future=self.node(outcome)
                runner_fixture=RunnerTests();runner_fixture.setUp()
                runner=runner_fixture.runner;runner.tick(runner_fixture.view,1)
                handle=FakeHandle();runner_fixture.client.sent[0][1].set_result(handle)
                node.controller=MissionController()
                self.assertEqual(self.step(node),('START_EXPLORATION',))
                node.controller.exploration_finished(outcome)
                self.assertIsNotNone(node._validate_destinations())
                self.assertEqual(self.step(node,runner.quiescent),('STOP_EXPLORATION',))
                runner.stop()
                handle.cancel.set_result(S(return_code=0,goals_canceling=[S(goal_id=handle.goal_id)]))
                self.assertFalse(runner.quiescent)
                self.assertEqual(self.step(node,runner.quiescent),('STOP_EXPLORATION',))
                handle.result.set_result(S(status=5,result=S(error_code=0,error_msg='')))
                self.assertTrue(runner.quiescent)
                self.assertEqual(self.step(node,runner.quiescent),('GRANT_DELIVERY',))
                MissionNode._readiness(node,True)
                future.set_result(S(accepted=True,quiescent=True,timestamp=10.,
                                    ownership_id='grant',map_session_id='sensor-session'))
                self.assertEqual(node.controller.phase,'DELIVERING')
                self.assertFalse(node.controller._stopping)

    def test_grant_reply_rechecks_current_routes_and_reconciles_both_outcomes(self):
        from types import SimpleNamespace as S
        from carehome_navigation.mission_node import MissionNode
        for outcome in self.outcomes:
            for change in ('blocked_master','unknown_slam','stale_master'):
                with self.subTest(outcome=outcome,change=change):
                    node,future=self.node(outcome)
                    self.assertEqual(self.step(node),('GRANT_DELIVERY',))
                    MissionNode._readiness(node,True)
                    if change=='blocked_master':node.selection_used.grid=self.wall(node.grid,100)
                    elif change=='unknown_slam':node.grid=self.wall(node.grid,-1)
                    else:node.selection_used.stamp=7.
                    future.set_result(S(accepted=True,quiescent=True,timestamp=10.,
                                        ownership_id='grant',map_session_id='sensor-session'))
                    self.assertTrue(node.controller._stopping)
                    self.assertFalse(node.controller._grant_pending)
                    self.assertEqual(self.step(node),('REVOKE_DELIVERY',))
                    self.assertEqual(node.controller.phase,'STOPPING')


class ReadinessReservationTests(unittest.TestCase):
    def setUp(self):
        from tests.test_exploration import RunnerTests
        RunnerTests.setUp(self)

    def decision(self):
        from carehome_navigation.readiness import ReadinessDecision
        return ReadinessDecision(True,'synthetic operational route test',{})

    def test_active_goal_and_cancel_ack_cannot_be_released_by_ready_decision(self):
        from tests.test_ros_boundary import FakeHandle
        from types import SimpleNamespace
        self.runner.tick(self.view,1)
        handle=FakeHandle();self.client.sent[0][1].set_result(handle)
        self.assertFalse(self.runner.finish_readiness(self.decision()))
        self.runner.manager.cancel(self.runner.current[0])
        handle.cancel.set_result(SimpleNamespace(return_code=0,goals_canceling=[
            SimpleNamespace(goal_id=handle.goal_id)]))
        self.assertFalse(self.runner.finish_readiness(self.decision()))
        handle.result.set_result(SimpleNamespace(status=5,result=SimpleNamespace(error_code=0,error_msg='')))
        self.assertTrue(self.runner.finish_readiness(self.decision()))

    def test_readiness_cannot_replace_timeout_or_existing_terminal_outcome(self):
        self.runner.tick(self.view,1)
        self.clock.advance(21)
        self.assertFalse(self.runner.finish_readiness(self.decision()))
        self.runner.tick(None,2)
        self.assertEqual(self.runner.outcome,'TIMEOUT')
        self.assertFalse(self.runner.finish_readiness(self.decision()))


if __name__=='__main__':unittest.main()
