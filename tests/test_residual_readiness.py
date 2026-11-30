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
    def setUp(self):
        self.grid = room()
        self.position = (.85,.85)
        self.labels = {'room_1':(1.,1.),'room_2':(1.,2.),'room_3':(2.5,1.)}
        self.rule = ResidualReadiness()

    def window(self, *, grid=None, stops=True, correction=(0.,0.,0.)):
        grid = grid or self.grid
        if stops:
            self.rule.navigation_stop(20.,(.8,.8))
            self.rule.navigation_stop(50.,(1.2,.8))
        for now in range(0,61,5):
            self.rule.observe(float(now),grid,self.position,correction,healthy=True,scan_fresh=True)

    def assess(self, **kwargs):
        return self.rule.assess(self.grid,self.grid,self.position,self.labels,60.,**kwargs)

    def test_small_bounded_residual_can_be_operationally_ready_without_complete(self):
        self.window()
        decision = self.assess()
        self.assertTrue(decision.ready,decision.reason)
        self.assertEqual(decision.outcome,'MISSION_READY_WITH_RESIDUALS')
        self.assertAlmostEqual(decision.details['residual_unknown_m2'],.01)
        self.assertGreater(decision.details['residual_frontier_cells'],0)
        self.assertEqual(self.grid.data[20*35+20],-1)

    def test_unexplored_room_is_not_a_small_residual(self):
        self.grid=room(tuple((x,y) for y in range(17,30) for x in range(17,30)))
        self.window()
        decision=self.assess()
        self.assertFalse(decision.ready)
        self.assertIn('information',decision.reason)

    def test_one_unknown_door_cell_can_hide_large_new_route_connectivity(self):
        values=[100 if x in (0,49) or y in (0,49) or
                (x==25 and not 22<=y<=27) else 0 for y in range(50) for x in range(50)]
        values[25*50+25]=-1
        self.grid=Grid(50,50,.1,tuple(values))
        self.labels={'room_1':(.85,.85),'room_2':(1.2,1.5),'room_3':(1.5,2.)}
        self.window()
        d=self.assess()
        self.assertFalse(d.ready,'small immediate unknown area must not hide a doorway')
        self.assertIn('connectivity',d.reason)

    def test_required_destination_in_unknown_space_rejects(self):
        self.window()
        self.labels['room_3']=(2.05,2.05)
        self.assertFalse(self.assess().ready)

    def test_missing_room_label_rejects(self):
        self.window()
        self.assertFalse(self.assess(labels_valid=False).ready)

    def test_temporary_blockage_of_one_required_route_rejects_plateau(self):
        self.window()
        values=list(self.grid.data)
        for y in range(35):values[y*35+16]=100
        master=Grid(35,35,.1,tuple(values))
        d=self.rule.assess(self.grid,master,self.position,self.labels,60.)
        self.assertFalse(d.ready)
        self.assertIn('route',d.reason)

    def test_stalled_exploration_is_not_mapping_plateau(self):
        self.window(stops=False)
        self.assertFalse(self.assess().ready)
        self.assertIn('successful',self.assess().reason)

    def test_failed_or_repeated_same_pose_stops_do_not_establish_progress(self):
        self.window(stops=False)
        self.rule.navigation_stop(20.,self.position)
        self.rule.navigation_stop(50.,self.position)
        self.assertFalse(self.assess().ready)

    def test_unstable_localisation_resets_evidence_window(self):
        self.window()
        self.rule.observe(60.,self.grid,self.position,(.3,0.,0.),healthy=True,scan_fresh=True)
        self.assertFalse(self.assess().ready)

    def test_correction_during_handover_cannot_reuse_a_previous_readiness_window(self):
        self.window()
        self.assertTrue(self.rule.localisation_stable((0.,0.,0.)))
        self.assertFalse(self.rule.localisation_stable((.3,0.,0.)))

    def test_invalid_unsent_grant_can_stop_without_faking_a_service_response(self):
        c=MissionController()
        inputs=dict(healthy=True,exploration_quiescent=True,delivery_ready=False,
                    delivery_quiescent=True,destinations_valid=True)
        c.step(**inputs);c.exploration_finished('MISSION_READY_WITH_RESIDUALS')
        self.assertEqual(c.step(**inputs),('GRANT_DELIVERY',))
        c.withdraw_unsent_grant('route changed before service was available')
        self.assertEqual(c.step(**inputs),())
        self.assertEqual(c.phase,'STOPPED')

    def test_missing_sensor_or_unhealthy_state_cannot_complete(self):
        for healthy,scan in ((False,True),(True,False)):
            self.setUp();self.window()
            self.rule.observe(60.,self.grid,self.position,(0.,0.,0.),healthy=healthy,scan_fresh=scan)
            self.assertFalse(self.assess().ready)

    def test_frozen_maps_cannot_satisfy_window(self):
        self.rule.observe(0.,self.grid,self.position,(0.,0.,0.),healthy=True,scan_fresh=True)
        self.assertFalse(self.assess().ready)

    def test_current_evidence_cannot_be_reused_after_staleness(self):
        self.window()
        d=self.rule.assess(self.grid,self.grid,self.position,self.labels,66.)
        self.assertFalse(d.ready)

    def test_configurable_thresholds_validate(self):
        for options in ({'window_s':0},{'growth_m2':-1},{'information_m2':float('nan')}):
            with self.assertRaises(ValueError):ResidualReadiness(**options)

    def test_unknown_component_at_map_edge_is_unbounded_not_insignificant(self):
        self.grid=room(tuple((20,y) for y in range(20,35)))
        self.window()
        self.assertFalse(self.assess().ready)

    def test_free_growth_cannot_be_hidden_by_equal_area_losses_elsewhere(self):
        self.grid=room(tuple((x,y) for x in range(19,23) for y in range(19,23)))
        self.rule.navigation_stop(20.,(.8,.8));self.rule.navigation_stop(50.,(1.2,.8))
        for now in range(0,61,5):
            current=self.grid if now<30 else room()
            self.rule.observe(float(now),current,self.position,(0.,0.,0.),healthy=True,scan_fresh=True)
        self.grid=room()
        self.assertFalse(self.assess().ready)

    def test_residual_outcome_still_waits_for_terminal_goal_and_valid_destinations(self):
        controller=MissionController()
        inputs=dict(healthy=True,exploration_quiescent=True,delivery_ready=False,
                    delivery_quiescent=True,destinations_valid=True)
        controller.step(**inputs)
        controller.exploration_finished('MISSION_READY_WITH_RESIDUALS')
        inputs['exploration_quiescent']=False
        self.assertEqual(controller.step(**inputs),('STOP_EXPLORATION',))
        self.assertEqual(controller.step(**inputs),('STOP_EXPLORATION',))
        inputs.update(exploration_quiescent=True,destinations_valid=False)
        self.assertEqual(controller.step(**inputs),())
        inputs['destinations_valid']=True
        self.assertEqual(controller.step(**inputs),('GRANT_DELIVERY',))
        self.assertEqual(controller.outcome,'MISSION_READY_WITH_RESIDUALS')

    def test_dual_grid_route_requires_stopping_clearance(self):
        labels={'room_1':(.35,.85)}
        valid,_=operational_routes(self.grid,self.grid,self.position,labels,.22,.2)
        self.assertFalse(valid)

    @unittest.skipUnless(sys.platform=='linux' and importlib.util.find_spec('rclpy'),
                         'native mission adapter requires Jazzy ROS imports')
    def test_node_revalidates_new_information_before_handover_with_still_valid_routes(self):
        import json
        import tempfile
        from types import SimpleNamespace as S
        from carehome_navigation.mission_node import MissionNode
        self.window()
        self.assertTrue(self.assess().ready)
        changed=room(tuple((x,y) for y in range(17,30) for x in range(17,30)))
        with tempfile.TemporaryDirectory() as directory:
            filename=Path(directory)/'labels.json'
            filename.write_text(json.dumps({'map_session_id':'sensor-session','frame_id':'map',
                'test_fixture':False,'provenance':'manual synthetic map label for adapter test',
                'destinations':{k:dict(x=v[0],y=v[1],yaw=0.) for k,v in self.labels.items()}}))
            stub=S(filename=str(filename),map_session_id='sensor-session',required_rooms=list(self.labels),
                grid=changed,clearance=.22,goal_tolerance=.2,
                controller=S(outcome='MISSION_READY_WITH_RESIDUALS',phase='WAITING_DESTINATIONS'),
                selection_used=S(grid=changed,stamp=60.),residual_readiness=self.rule,
                localisation_coherent=True,localisation=S(correction=(0.,0.,0.)),
                tf=S(lookup_transform=lambda *args:S(transform=S(translation=S(x=.85,y=.85)))),
                get_clock=lambda:S(now=lambda:S(nanoseconds=60_000_000_000)),_elapsed=lambda:60.)
            self.assertIsNone(MissionNode._validate_destinations(stub))
            self.assertIn('information',stub.last_validation_error)


class ReadinessReservationTests(unittest.TestCase):
    def setUp(self):
        from tests.test_exploration import RunnerTests
        RunnerTests.setUp(self)

    def decision(self):
        from carehome_navigation.readiness import ReadinessDecision
        return ReadinessDecision(True,'synthetic bounded residual test',{})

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
