"""Real selector/policy over recorded grids; synthetic tests are labelled below."""
import gzip
import json
import math
from pathlib import Path
import sys
import os
import subprocess
import tempfile
import importlib.util
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'ros2_ws/src/carehome_navigation'))
from carehome_navigation import exploration as ex
from carehome_navigation.start_transition import transition_segment


def recorded_case():
    return json.loads(gzip.decompress((Path(__file__).parent/'fixtures/candidate_exhaustion_jazzy.json.gz').read_bytes()))


def replay_history(policy,fixture):
    for i,row in enumerate(fixture['history'],1):
        g=row['goal'];x,y,yaw=g['pose']
        goal=ex.FrontierGoal(x,y,yaw,0.,g['candidate_evidence'],tuple(g['frontier']))
        choice=policy.choose(ex.Survey(82,(goal,),True,dual_grid=True),row['sent'],i)
        if choice.status!='GOAL':raise AssertionError((i,choice))
        policy.finished(goal,row['success'],row['result_time'])


class RecordedCandidateBudgetTests(unittest.TestCase):
    def test_runtime_survey_selects_untried_safe_connection_after_shared_bins_exhausted(self):
        # Catches using the aggregate 0.5 m bin count as a permanent pose quota.
        f=recorded_case();grids={k:ex.Grid(v['width'],v['height'],v['resolution'],tuple(v['data']),tuple(v['origin'])) for k,v in f.items() if k in ('slam','master')}
        p=ex.ExplorationPolicy();replay_history(p,f)
        view=ex.survey(grids['slam'],f['robot'],master=grids['master'],clearance=.22,
                       goal_tolerance=.2,tracking_allowance=.1,start_transition_m=.5)
        self.assertEqual((view.frontier_cells,len(view.goals)),(82,11))
        self.assertEqual(len({g.key for g in view.goals}),5)
        self.assertTrue(all(p.attempts[g.key]==3 for g in view.goals))
        tried={tuple(h['goal']['candidate_pose_key']) for h in f['history']}
        self.assertEqual(sum(g.pose_key not in tried for g in view.goals),8)
        choice=p.choose(view,f['final_s'],1040)
        self.assertEqual(choice.status,'GOAL')
        self.assertNotIn(choice.goal.pose_key,tried)
        target=(choice.goal.x,choice.goal.y)
        self.assertLessEqual(math.dist(f['robot'],target),.5)
        for grid in grids.values():
            self.assertTrue(grid.clear(*target,.42))
            self.assertTrue(transition_segment(grid,f['robot'],target,.22,.32))
        self.assertTrue(choice.goal.start_evidence)
        jitter=ex.survey(grids['slam'],(f['robot'][0]+.000001,f['robot'][1]),master=grids['master'],clearance=.22,goal_tolerance=.2,tracking_allowance=.1,start_transition_m=.5)
        self.assertEqual({g.pose_key:g.start_evidence for g in view.goals},{g.pose_key:g.start_evidence for g in jitter.goals})


class SyntheticWorkBudgetTests(unittest.TestCase):
    def goal(self,x=1.,evidence='goal',start='start'):
        return ex.FrontierGoal(x,1.,0.,1.,evidence,(),start_evidence=start)

    def view(self,*goals):return ex.Survey(10,goals,True,dual_grid=True)

    def test_initial_failure_is_scoped_to_its_endpoint_not_a_graph_seed(self):
        p=ex.ExplorationPolicy(timeout_s=100,retry_s=3);a=self.goal();b=self.goal(1.2)
        p.choose(self.view(a),0,1);p.reject_initial_connection(a,'current footprint clearance',.5);p.finished(a,False,1)
        self.assertEqual(p.choose(self.view(a),2,2).status,'WAIT')
        self.assertEqual(p.choose(self.view(b),2,2).status,'GOAL')

    def test_changed_start_only_permits_bounded_endpoint_retry(self):
        p=ex.ExplorationPolicy(timeout_s=100,retry_s=3,max_attempts=2);a=self.goal()
        p.choose(self.view(a),0,1);p.reject_initial_connection(a,'current footprint clearance',.5);p.finished(a,False,1)
        b=self.goal(start='changed')  # identical endpoint evidence
        self.assertEqual(p.choose(self.view(b),2,2).status,'WAIT')
        self.assertEqual(p.choose(self.view(b),5,3).status,'GOAL');p.finished(b,False,6)
        self.assertNotEqual(p.choose(self.view(self.goal(start='again')),10,4).status,'GOAL')

    def test_endpoint_failure_does_not_reopen_for_changed_start(self):
        p=ex.ExplorationPolicy(timeout_s=100,retry_s=3);a=self.goal()
        p.choose(self.view(a),0,1)
        self.assertFalse(p.reject_initial_connection(a,'endpoint clearance',.5));p.finished(a,False,1)
        self.assertEqual(p.choose(self.view(self.goal(start='changed')),5,2).status,'WAIT')

    def test_new_poses_and_changed_maps_cannot_reset_finite_total_work_budget(self):
        # Independent of time advancing: 2 attempts * ceil(12/2) retry windows.
        p=ex.ExplorationPolicy(timeout_s=12,retry_s=2,max_attempts=2)
        for i in range(12):
            g=self.goal(x=1.+i*.1,evidence=str(i),start=str(i))
            self.assertEqual(p.choose(self.view(g),0,i).status,'GOAL');p.finished(g,False,0)
        result=p.choose(self.view(self.goal(x=9.,evidence='fresh')),0,999)
        self.assertEqual(result.status,'PARTIAL')
        self.assertIn('work budget',result.reason)
        self.assertNotEqual(result.status,'COMPLETE')



class AdmissionCorrelationTests(unittest.TestCase):
    def test_only_matching_current_goal_admission_can_defer_a_connection(self):
        from tests.test_ros_boundary import FakeClient
        from carehome_task_manager.nav2_bridge import Nav2Bridge
        from task_manager.mocks import ManualClock
        clock=ManualClock(1);client=FakeClient();bridge=Nav2Bridge(client,lambda a:a.destination_id,steady_clock=clock)
        runner=ex.ExplorationRunner(bridge,clock,'run','session');bridge.manager=runner.manager
        goal=ex.FrontierGoal(1.,1.,0.,1.,'a',(),start_evidence='start')
        runner.tick(ex.Survey(10,(goal,),True,dual_grid=True),1);runner.goal_stamp=10.
        audit={'accepted':False,'initial_admission':True,'role':'planning','goal_stamp':10.,'requested_goal':[1.,1.],'reason':'current footprint clearance'}
        for patch in ({'goal_stamp':9.},{'goal_stamp':float('nan')},{'requested_goal':[1.2,1.]},{'accepted':True},{'role':'execution'},{'initial_admission':False}):
            self.assertFalse(runner.admission_rejected(dict(audit,**patch)),patch)
        for malformed in (None,[],{},dict(audit,accepted=None)):
            self.assertFalse(runner.admission_rejected(malformed))
        self.assertTrue(runner.admission_rejected(audit))
        self.assertFalse(runner.quiescent)  # admission observation is not a terminal result
        from tests.test_ros_boundary import FakeHandle
        from types import SimpleNamespace
        handle=FakeHandle();client.sent[0][1].set_result(handle)
        handle.result.set_result(SimpleNamespace(status=6,result=SimpleNamespace(error_code=0,error_msg='')))
        runner.tick(None,2);self.assertTrue(runner.quiescent)
        self.assertNotEqual(runner.policy.choose(ex.Survey(10,(goal,),True,dual_grid=True),5,2).status,'GOAL')


@unittest.skipUnless(sys.platform=='linux' and importlib.util.find_spec('rclpy'),
                     'requires installed Jazzy NavFn plugin; offline recorded-input check')
class RecordedNavfnIntegrationTests(unittest.TestCase):
    def test_selected_recorded_alternative_has_a_real_navfn_and_guard_certificate(self):
        root=Path(__file__).resolve().parents[1];fixture=recorded_case();p=ex.ExplorationPolicy();replay_history(p,fixture)
        grids={k:ex.Grid(v['width'],v['height'],v['resolution'],tuple(v['data']),tuple(v['origin'])) for k,v in fixture.items() if k in ('slam','master')}
        view=ex.survey(grids['slam'],fixture['robot'],master=grids['master'],clearance=.22,goal_tolerance=.2,tracking_allowance=.1,start_transition_m=.5)
        selected=p.choose(view,fixture['final_s'],1040);self.assertEqual(selected.status,'GOAL')
        with tempfile.TemporaryDirectory() as directory:
            folder=Path(directory)
            (folder/'CMakeLists.txt').write_text('cmake_minimum_required(VERSION 3.16)\nproject(recorded_candidate)\n'+''.join('find_package('+name+' REQUIRED)\n' for name in ('ament_cmake','rclcpp','rclcpp_lifecycle','nav2_navfn_planner','nav2_costmap_2d','tf2_ros'))+'add_executable(check "'+str(root/'tests/candidate_navfn_check.cpp')+'")\ntarget_compile_features(check PRIVATE cxx_std_17)\ntarget_include_directories(check PRIVATE "'+str(root/'ros2_ws/src/carehome_navigation/include')+'")\nament_target_dependencies(check rclcpp rclcpp_lifecycle nav2_navfn_planner nav2_costmap_2d tf2_ros)\n')
            for cmd in (['cmake','-S',directory,'-B',str(folder/'build')],['cmake','--build',str(folder/'build'),'-j2']):
                result=subprocess.run(cmd,capture_output=True,text=True,timeout=60);self.assertEqual(result.returncode,0,result.stdout+result.stderr)
            values=[]
            for name in ('slam','master'):
                grid=fixture[name];values.extend([grid['width'],grid['height'],grid['resolution'],*grid['origin'],*grid['data']])
            values.extend(fixture['master_raw']);values.extend([*fixture['robot'],selected.goal.x,selected.goal.y,selected.goal.yaw,fixture['remaining_transition_m']])
            (folder/'input.txt').write_text(' '.join(map(str,values)))
            result=subprocess.run([str(folder/'build/check'),str(folder/'input.txt'),str(folder/'result.json')],env=dict(os.environ,ROS_DOMAIN_ID='153',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST'),capture_output=True,text=True,timeout=20)
            self.assertEqual(result.returncode,0,result.stdout+result.stderr+(folder/'result.json').read_text() if (folder/'result.json').exists() else result.stdout+result.stderr)
            data=json.loads((folder/'result.json').read_text());self.assertEqual(data['reason'],'');self.assertEqual(data['execution_reason'],'');self.assertTrue(data['raw_path']);self.assertLessEqual(data['transition_m'],data['remaining_budget_m'])


if __name__=='__main__':unittest.main()
