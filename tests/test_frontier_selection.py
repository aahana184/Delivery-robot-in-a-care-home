"""Synthetic dual-grid selection/policy checks; not autonomous mission evidence."""
import math
import json
from pathlib import Path
import random
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'ros2_ws/src/carehome_navigation'))
from carehome_navigation import exploration as ex
from tests.test_exploration import room


class DualGridSurveyTests(unittest.TestCase):
    def test_recorded_rejections_keep_safe_approaches_without_outputs_directory(self):
        fixture=json.loads((Path(__file__).parent/'fixtures/frontier_rejections_jazzy.json').read_text())
        for case in fixture['cases']:
            with self.subTest(guard_sequence=case['guard_sequence']):
                grids={}
                for name,g in case['grids'].items():
                    values=tuple(v for value,count in g['data_runs'] for v in [value]*count)
                    grids[name]=ex.Grid(g['width'],g['height'],g['resolution'],values,tuple(g['origin']))
                slam,master=grids['slam'],grids['master']
                self.assertFalse(master.clear(*case['requested'],.42))
                view=ex.survey(slam,case['robot'],master=master,clearance=.22,goal_tolerance=.2)
                tags={tuple(t) for t in case['associated_frontiers']}
                self.assertTrue([g for g in view.goals if g.frontier in tags])
                self.assertTrue(all(slam.clear(g.x,g.y,.42) and master.clear(g.x,g.y,.42) for g in view.goals))

    def test_master_blocked_first_pose_has_safe_alternatives_for_same_frontier(self):
        slam=room();old=ex.survey(slam,(.8,1.),clearance=.22,goal_tolerance=.2).goals[0]
        data=list(slam.data);x,y=slam.cell(old.x,old.y);data[y*slam.width+x]=100
        master=ex.Grid(slam.width,slam.height,slam.resolution,tuple(data))
        view=ex.survey(slam,(.8,1.),master=master,clearance=.22,goal_tolerance=.2)
        self.assertGreater(view.frontier_cells,0)
        self.assertTrue(view.goals,'safe alternative stand-offs were discarded with the first pose')
        self.assertLessEqual(len(view.goals),3)
        self.assertTrue(all(master.clear(g.x,g.y,.42) and slam.clear(g.x,g.y,.42) for g in view.goals))
        self.assertTrue(all(g.pose_key!=old.pose_key for g in view.goals))

    def test_master_connectivity_blocks_route_without_erasing_raw_frontiers(self):
        slam=room();data=list(slam.data)
        for y in range(slam.height):data[y*slam.width+12]=100
        view=ex.survey(slam,(.8,1.),master=ex.Grid(slam.width,slam.height,.1,tuple(data)),clearance=.22,goal_tolerance=.2)
        self.assertTrue(view.start_valid);self.assertGreater(view.frontier_cells,0)
        self.assertFalse(view.goals)

    def test_offset_grid_fast_clearance_matches_actual_world_disk(self):
        rng=random.Random(72);source=ex.Grid(24,23,.1,(0,)*(24*23),(.013,-.027,.2))
        for origin in ((-.041,-.009,.2),(-.041,-.009,-.3)):
            master=ex.Grid(31,30,.1,tuple(0 if rng.random()>.03 else rng.choice((-1,100)) for _ in range(31*30)),origin)
            cells={(x,y) for y in range(source.height) for x in range(source.width)}
            for radius in (.22,.42):
                expected={c for c in cells if master.clear(*source.world(*c),radius)}
                self.assertEqual(source.cells_clear_in(master,radius,cells),expected)


class CandidateEvidenceTests(unittest.TestCase):
    def goal(self,x=1.,evidence='a'):
        return ex.FrontierGoal(x,1.,0.,1.,evidence=evidence)

    def test_unchanged_failure_tries_alternative_then_bounded_partial(self):
        p=ex.ExplorationPolicy(timeout_s=100,retry_s=3)
        a,b=self.goal(),self.goal(1.2)
        view=ex.Survey(10,(a,b),True,dual_grid=True)
        first=p.choose(view,0,1);self.assertEqual(first.goal,a);p.finished(a,False,1)
        second=p.choose(view,1,2);self.assertEqual(second.goal,b);p.finished(b,False,2)
        self.assertEqual(p.choose(view,5,10).status,'WAIT')
        self.assertEqual(p.choose(view,8,11).status,'PARTIAL')
        self.assertEqual(p.attempts[a.key],2)

    def test_changed_local_evidence_permits_bounded_retry_after_cooldown(self):
        p=ex.ExplorationPolicy(timeout_s=100,retry_s=3,max_attempts=2)
        a=self.goal();view=ex.Survey(10,(a,),True,dual_grid=True)
        self.assertEqual(p.choose(view,0,1).status,'GOAL');p.finished(a,False,1)
        self.assertEqual(p.choose(view,4,20).status,'WAIT') # stamps alone do not reset it
        changed=self.goal(evidence='b');updated=ex.Survey(10,(changed,),True,dual_grid=True)
        self.assertEqual(p.choose(updated,5,21).status,'GOAL');p.finished(changed,False,5)
        self.assertNotEqual(p.choose(ex.Survey(10,(self.goal(evidence='c'),),True,dual_grid=True),20,22).status,'GOAL')

    def test_relevant_fingerprint_ignores_remote_changes_and_rolling_resize(self):
        g=ex.Grid(60,60,.1,(0,)*3600)
        data=list(g.data);data[59*60+59]=100
        changed=ex.Grid(60,60,.1,tuple(data))
        self.assertEqual(g.fingerprint(1.,1.,.8),changed.fingerprint(1.,1.,.8))
        data[10*60+10]=100;near=ex.Grid(60,60,.1,tuple(data))
        self.assertNotEqual(g.fingerprint(1.,1.,.8),near.fingerprint(1.,1.,.8))
        moved=ex.Grid(70,70,.1,(0,)*4900,(-.5,-.5,0))
        self.assertEqual(g.fingerprint(1.,1.,.8),moved.fingerprint(1.,1.,.8))

    def test_float32_resolution_does_not_make_cell_aligned_roll_new_evidence(self):
        # Jazzy reports float32 resolution but retains double rolling origins.
        r=.05000000074505806
        g=ex.Grid(480,480,r,(0,)*(480*480),(-12.,-12.,0.))
        rolled=ex.Grid(480,480,r,(0,)*(480*480),(-11.95,-12.,0.))
        self.assertEqual(g.fingerprint(1.,1.,1.22),rolled.fingerprint(1.,1.,1.22))
        corrected=ex.Grid(480,480,r,g.data,(-11.945,-12.,0.))
        self.assertNotEqual(g.fingerprint(1.,1.,1.22),corrected.fingerprint(1.,1.,1.22))

    def test_float32_patterned_roll_keeps_crop_phase_at_negative_and_boundary_poses(self):
        r=.05000000074505806
        def pattern(start):
            return tuple(100 if (x+start)%17==0 and (y-60)%19==0 else
                         -1 if (x+start)%23==0 else 0 for y in range(120) for x in range(120))
        a=ex.Grid(120,120,r,pattern(-60),(-3.,-3.,0.))
        b=ex.Grid(120,120,r,pattern(-59),(-2.95,-3.,0.))
        for x,y in [(-1.,-.05),(-1.000001,.3),(-.999999,.3),(0.,0.),(.000001,-.4),(-.000001,-.4)]:
            with self.subTest(pose=(x,y)):
                self.assertEqual(a.fingerprint(x,y,.8),b.fingerprint(x,y,.8))

    def test_blocked_candidates_wait_for_changes_then_partial_never_complete(self):
        p=ex.ExplorationPolicy(timeout_s=100,retry_s=3)
        blocked=ex.Survey(10,(),True,dual_grid=True)
        self.assertEqual(p.choose(blocked,0,1).status,'WAIT')
        self.assertEqual(p.choose(blocked,2,2).status,'WAIT')
        self.assertEqual(p.choose(ex.Survey(10,(self.goal(),),True,dual_grid=True),2.5,3).status,'GOAL')
        p=ex.ExplorationPolicy(timeout_s=100,retry_s=3)
        self.assertEqual(p.choose(blocked,0,1).status,'WAIT')
        self.assertEqual(p.choose(blocked,3,20).status,'PARTIAL')


if __name__=='__main__':unittest.main()
