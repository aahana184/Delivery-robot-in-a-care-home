"""Recorded grids and synthetic negatives; no live navigation claims."""
import gzip
import json
import math
from pathlib import Path
import sys
import unittest
import importlib.util

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'ros2_ws/src/carehome_navigation'))
from carehome_navigation import exploration as ex


def recorded(filename="custom_startup_jazzy.json.gz"):
    f=json.loads(gzip.decompress((Path(__file__).parent/'fixtures'/filename).read_bytes()))
    grids={}
    for name in ('slam','master'):
        g=f[name];values=tuple(v for value,count in g['data_runs'] for v in [value]*count)
        if name=='master':values=tuple(-1 if v==255 else 100 if v==254 else 0 for v in values)
        grids[name]=ex.Grid(g['width'],g['height'],g['resolution'],values,tuple(g['origin']))
    return f,grids


class SubcellFrontierTests(unittest.TestCase):
    def setUp(self):self.f,self.g=recorded()

    def view(self,**changes):
        opts=dict(clearance=.42,goal_tolerance=.2,tracking_allowance=.1,
                  master=self.g['master'],robot_yaw=0.,yaw_tolerance=.4,sensing_turn=.1)
        opts.update(changes)
        try:return ex.survey(self.g['slam'],self.f['robot'],**opts)
        except TypeError as exc:self.fail('missing subcell/heading support: '+str(exc))

    def test_recorded_cell_centres_reject_but_refined_endpoint_is_discovered(self):
        self.assertEqual(len(self.g['slam'].eroded_cells(.62)),0)
        # Hand-preserved original strongest centre; it must remain rejected.
        self.assertFalse(self.g['slam'].clear(.05878857487509026,.002911893958188916,.62))
        view=self.view();self.assertTrue(view.goals,'recorded startup still has no sensing goal')
        self.assertTrue(all(g.refined for g in view.goals))
        for goal in view.goals:
            self.assertTrue(self.g['slam'].clear(goal.x,goal.y,.62))
            self.assertTrue(self.g['master'].clear(goal.x,goal.y,.62))
            if math.dist((goal.x,goal.y),self.f['robot'])<=.2:
                self.assertGreater(abs(math.remainder(goal.yaw,2*math.pi)),.5)
                self.assertTrue(goal.sensing_evidence)
        reasons=dict(view.rejections);self.assertGreater(reasons['slam_endpoint'],0)
        self.assertGreater(reasons['subcell_samples'],0)

    def test_new_live_snapshot_without_any_safe_subcell_stays_stopped(self):
        self.f,self.g=recorded('custom_startup_insufficient_jazzy.json.gz')
        grid=self.g['slam']
        # Any point is at most half a cell diagonal from its centre. If even
        # this necessary erosion is empty, no continuous .62 m endpoint exists.
        self.assertFalse(grid.eroded_cells(.62-grid.resolution*math.sqrt(2)/2))
        view=self.view();self.assertTrue(view.start_valid)
        self.assertFalse(view.goals);self.assertGreater(view.frontier_cells,0)
        self.assertGreater(dict(view.rejections)['slam_endpoint'],0)
        self.assertEqual(dict(view.rejections)['subcell_samples'],0)
        policy=ex.ExplorationPolicy()
        self.assertEqual(policy.choose(view,0.,1).status,'WAIT')
        self.assertEqual(policy.choose(view,16.,2).status,'PARTIAL')
        self.assertEqual(policy.total_attempts,0)

    def test_unsafe_master_and_unknown_start_cannot_authorise_refined_goal(self):
        master=self.g['master'];data=list(master.data);x,y=master.cell(.65,0.)
        data[y*master.width+x]=100
        unsafe=ex.Grid(master.width,master.height,master.resolution,tuple(data),master.origin)
        self.assertTrue(unsafe.clear(*self.f['robot'],.52))
        self.assertFalse(self.view(master=unsafe).goals)
        self.assertFalse(self.view(master=ex.Grid(master.width,master.height,
            master.resolution,(-1,)*len(master.data),master.origin)).goals)

    def test_same_inputs_are_deterministic_and_safety_inputs_unchanged(self):
        before={k:g.data for k,g in self.g.items()}
        self.assertEqual(self.view(),self.view())
        self.assertEqual(before,{k:g.data for k,g in self.g.items()})

    def test_rotated_translated_grids_still_refine_in_their_actual_frame(self):
        angle=.7;c,s=math.cos(angle),math.sin(angle)
        def moved(x,y):return (4+c*x-s*y,-2+s*x+c*y)
        for name,g in list(self.g.items()):
            self.g[name]=ex.Grid(g.width,g.height,g.resolution,g.data,
                (*moved(*g.origin[:2]),g.origin[2]+angle))
        self.f['robot']=moved(*self.f['robot'])
        view=self.view(robot_yaw=angle);self.assertTrue(view.goals)
        for goal in view.goals:
            self.assertTrue(self.g['slam'].clear(goal.x,goal.y,.62))
            self.assertTrue(self.g['master'].clear(goal.x,goal.y,.62))
            self.assertGreater(abs(math.remainder(goal.yaw-angle,2*math.pi)),.5)

    def test_no_heading_evidence_cannot_offer_an_already_satisfied_sensing_goal(self):
        self.assertFalse(self.view(robot_yaw=None).goals)
        self.assertFalse(self.view(yaw_tolerance=math.pi).goals)

    def test_successful_sensing_does_not_repeat_with_unchanged_local_evidence(self):
        policy=ex.ExplorationPolicy();view=self.view();choice=policy.choose(view,0.,1)
        self.assertEqual(choice.status,'GOAL');goal=choice.goal
        policy.finished(goal,True,1.)
        again=self.view(robot_yaw=goal.yaw)
        # All in-place alternatives share observed-start evidence; a successful
        # turn without mapping change cannot loop through tiny target offsets.
        for g in again.goals:self.assertFalse(policy.can_attempt(g,20.))
        self.assertNotEqual(policy.choose(again,20.,2).status,'GOAL')
        self.assertEqual(policy.choose(again,36.,3).status,'PARTIAL')
        self.assertEqual(policy.total_attempts,1)
        self.assertEqual(sum(policy.pose_attempts.values()),1)

    def test_transient_execution_evidence_failure_retains_existing_bounded_retry(self):
        policy=ex.ExplorationPolicy();view=self.view();goal=policy.choose(view,0.,1).goal
        policy.finished(goal,False,1.,defer_unchanged=False)
        self.assertFalse(policy.can_attempt(goal,2.))
        self.assertTrue(policy.can_attempt(goal,16.))
        self.assertEqual(policy.total_attempts,1)

    def test_mapping_change_reconsiders_sensing_without_renewing_attempt_limits(self):
        policy=ex.ExplorationPolicy();goal=policy.choose(self.view(),0.,1).goal
        policy.finished(goal,True,1.)
        grid=self.g['slam'];values=list(grid.data);x,y=grid.cell(1.2,1.2)
        self.assertLess(values[y*grid.width+x],0);values[y*grid.width+x]=0
        self.g['slam']=ex.Grid(grid.width,grid.height,grid.resolution,tuple(values),grid.origin)
        changed=self.view();self.assertTrue(changed.goals)
        self.assertTrue(any(policy.can_attempt(g,16.) for g in changed.goals))
        self.assertEqual(policy.total_attempts,1)

    def test_refinement_work_is_bounded_even_when_no_sample_is_safe(self):
        w,h=240,80
        values=tuple(0 if 10<=x<230 and 30<=y<55 else -1 for y in range(h) for x in range(w))
        grid=ex.Grid(w,h,.05,values)
        try:view=ex.survey(grid,(3.,2.125),master=grid,clearance=.42,
            goal_tolerance=.205,tracking_allowance=.1,robot_yaw=0.,yaw_tolerance=.4,sensing_turn=.1)
        except TypeError as exc:self.fail('missing bounded refinement: '+str(exc))
        self.assertFalse(view.goals)
        reasons=dict(view.rejections)
        self.assertGreater(reasons['subcell_samples'],0)
        self.assertLessEqual(reasons['subcell_cells'],32)
        self.assertLessEqual(reasons['subcell_samples'],768)

    def test_turtlebot_cell_centred_choices_are_retained(self):
        from tests.test_exploration import room
        grid=room();old=ex.survey(grid,(.8,1.),master=grid,clearance=.22,
            goal_tolerance=.2,tracking_allowance=.1)
        self.assertTrue(old.goals)
        self.assertEqual(dict(old.rejections).get('subcell_samples',0),0)
        self.assertTrue(all(not g.refined for g in old.goals))
        for goal in old.goals:
            x,y=grid.world(*grid.cell(goal.x,goal.y))
            self.assertAlmostEqual(goal.x,x);self.assertAlmostEqual(goal.y,y)


@unittest.skipUnless(sys.platform=='linux' and importlib.util.find_spec('rclpy'),
                     'offline installed Jazzy NavFn/native certification check')
class SubcellNativeTests(unittest.TestCase):
    def test_discovered_recorded_goal_passes_navfn_and_native_while_centre_rejects(self):
        import tempfile,subprocess,os
        f,grids=recorded();root=Path(__file__).resolve().parents[1]
        view=ex.survey(grids['slam'],f['robot'],master=grids['master'],clearance=.42,
            goal_tolerance=.2,tracking_allowance=.1,robot_yaw=0.,yaw_tolerance=.4,sensing_turn=.1)
        self.assertTrue(view.goals);goal=view.goals[0]
        with tempfile.TemporaryDirectory() as directory:
            p=Path(directory)
            (p/'CMakeLists.txt').write_text('cmake_minimum_required(VERSION 3.16)\nproject(subcell_recorded)\n'+
                ''.join('find_package('+name+' REQUIRED)\n' for name in
                        ('ament_cmake','rclcpp','rclcpp_lifecycle','nav2_navfn_planner','nav2_costmap_2d','tf2_ros'))+
                'add_executable(check "'+str(root/'tests/candidate_navfn_check.cpp')+'")\n'+
                'target_compile_features(check PRIVATE cxx_std_17)\n'+
                'target_include_directories(check PRIVATE "'+str(root/'ros2_ws/src/carehome_navigation/include')+'")\n'+
                'ament_target_dependencies(check rclcpp rclcpp_lifecycle nav2_navfn_planner nav2_costmap_2d tf2_ros)\n')
            for cmd in (['cmake','-S',directory,'-B',str(p/'build')],['cmake','--build',str(p/'build'),'-j2']):
                result=subprocess.run(cmd,capture_output=True,text=True,timeout=60)
                self.assertEqual(result.returncode,0,result.stdout+result.stderr)
            values=[]
            for name in ('slam','master'):
                g=grids[name];values.extend([g.width,g.height,g.resolution,*g.origin,*g.data])
            values.extend(v for value,count in f['master']['data_runs'] for v in [value]*count)
            for label,target,want in [('refined',(goal.x,goal.y),0),
                    ('centre',(.05878857487509026,.002911893958188916),1)]:
                (p/'input').write_text(' '.join(map(str,values+[*f['robot'],*target,goal.yaw,.5])))
                result=subprocess.run([str(p/'build/check'),str(p/'input'),str(p/'result'),'.42'],
                    capture_output=True,text=True,timeout=20,
                    env=dict(os.environ,ROS_DOMAIN_ID='154',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST'))
                data=json.loads((p/'result').read_text())
                self.assertEqual(result.returncode,want,result.stdout+result.stderr+str(data))
                self.assertEqual(data['reason'],'' if want==0 else 'endpoint clearance')
                if want==0:self.assertEqual(data['execution_reason'],'')


if __name__=='__main__':unittest.main()
