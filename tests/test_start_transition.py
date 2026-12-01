"""Synthetic exact-geometry regressions; never real navigation evidence."""
from pathlib import Path
import json,subprocess,sys,tempfile,unittest
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'ros2_ws/src/carehome_navigation'))
from carehome_navigation.exploration import Grid,survey


def wall_grid():
    w,h=80,60;data=[0]*(w*h)
    for y in range(h):
        for x in range(0,11):data[y*w+x]=100
    return Grid(w,h,.05,tuple(data),(-1.,-1.5,0.))  # wall ends x=-.45


class StartTransitionTests(unittest.TestCase):
    def test_safe_bounded_away_connection_reaches_normal_graph(self):
        from carehome_navigation.start_transition import transition_seeds,transition_segment
        g=wall_grid();p=(-.15,0.)  # .30m wall clearance
        self.assertTrue(g.clear(*p,.22));self.assertFalse(g.clear(*p,.32))
        self.assertTrue(transition_segment(g,p,(.05,0.),.22,.32))
        self.assertTrue(transition_segment(g,(-.21,.02),(-.20,0.),.22,.32))
        self.assertTrue(transition_segment(g,(-.21,.02),(-.21,-.02),.22,.32))
        self.assertTrue(transition_segment(g,p,(p[0]-4e-16,-4e-16),.22,.32))
        self.assertFalse(transition_segment(g,p,(p[0]-1e-6,0.),.22,.32))
        seeds=transition_seeds(g,g,p,g.eroded_cells(.32),.22,.32,.5)
        self.assertTrue(seeds)
        self.assertTrue(all(g.clear(*g.world(*c),.32) for c in seeds))

    def test_unsafe_start_approach_and_hidden_mid_segment_obstacle_rejected(self):
        from carehome_navigation.start_transition import transition_segment
        g=wall_grid()
        self.assertFalse(transition_segment(g,(-.24,0.),(.1,0.),.22,.32))
        self.assertFalse(transition_segment(g,(-.15,0.),(-.16,.2),.22,.32))
        data=list(g.data);data[30*g.width+24]=100
        blocked=Grid(g.width,g.height,g.resolution,tuple(data),g.origin)
        self.assertTrue(blocked.clear(-.15,0.,.22));self.assertTrue(blocked.clear(.9,0.,.22))
        self.assertFalse(transition_segment(blocked,(-.15,0.),(.9,0.),.22,.32))
        data=list(g.data);data[35*g.width+32]=100
        approaching=Grid(g.width,g.height,g.resolution,tuple(data),g.origin)
        self.assertFalse(transition_segment(approaching,(-.15,0.),(.9,0.),.22,.32))

    def test_narrow_corridor_has_no_bounded_reserve_exit(self):
        from carehome_navigation.start_transition import transition_seeds
        g=wall_grid();data=[0]*(g.width*g.height)
        for y in range(g.height):
            for x in range(g.width):
                wy=g.world(x,y)[1]
                if abs(wy)>.275:data[y*g.width+x]=100
        g=Grid(g.width,g.height,g.resolution,tuple(data),g.origin)
        self.assertTrue(g.clear(0.,0.,.22));self.assertFalse(g.clear(0.,0.,.32))
        self.assertFalse(transition_seeds(g,g,(0.,0.),g.eroded_cells(.32),.22,.32,.5))

    def test_selection_does_not_stop_at_nominally_safe_band_pose(self):
        g=wall_grid();data=list(g.data)
        for y in range(g.height):
            for x in range(65,g.width):data[y*g.width+x]=-1
        g=Grid(g.width,g.height,g.resolution,tuple(data),g.origin)
        view=survey(g,(-.15,0.),clearance=.22,goal_tolerance=.2,tracking_allowance=.1,master=g)
        self.assertTrue(view.start_valid)
        self.assertTrue(view.goals,'bounded away connection was never considered')

    def test_recorded_deadlock_has_a_certified_connection_without_changing_maps(self):
        from carehome_navigation.start_transition import transition_seeds,transition_segment
        f=json.loads((ROOT/'tests/fixtures/start_transition_jazzy.json').read_text())
        slam,master=(Grid(**f[k]) for k in ('slam','master'));p=tuple(f['robot'])
        self.assertTrue(slam.clear(*p,.22) and master.clear(*p,.22))
        self.assertFalse(master.clear(*p,.32))
        safe=slam.cells_clear_in(master,.32,slam.eroded_cells(.32))
        seeds=transition_seeds(slam,master,p,safe,.22,.32,.5)
        self.assertTrue(seeds)
        self.assertLess(min(seeds.values())*slam.resolution,.03)
        self.assertTrue(all(transition_segment(g,p,f['goal'],.22,.32) for g in (slam,master)))

    def test_native_planning_checks_complete_prefix_and_distance_bound(self):
        with tempfile.TemporaryDirectory() as d:
            executable=str(Path(d)/'check')
            cmd=['c++','-std=c++17','-O2','-I',str(ROOT/'ros2_ws/src/carehome_navigation/include'),
                 str(ROOT/'tests/start_transition_check.cpp'),'-o',executable]
            r=subprocess.run(cmd,capture_output=True,text=True)
            self.assertEqual(r.returncode,0,r.stderr)
            r=subprocess.run([executable],capture_output=True,text=True)
            self.assertEqual(r.returncode,0,r.stdout+r.stderr)
            fixture=json.loads((ROOT/'tests/fixtures/start_transition_jazzy.json').read_text())
            contents=[]
            for name in ('slam','master'):
                g=fixture[name]
                contents.extend([str(g['width']),str(g['height']),repr(g['resolution']),
                                 *(repr(v) for v in g['origin']),*(str(v) for v in g['data'])])
            contents.extend([*(repr(v) for v in fixture['robot']),'2',
                             *(repr(v) for v in fixture['robot']),*(repr(v) for v in fixture['goal'])])
            path=Path(d)/'recorded.txt';path.write_text(' '.join(contents)+'\n')
            r=subprocess.run([executable,str(path)],capture_output=True,text=True)
            self.assertEqual(r.returncode,0,r.stdout+r.stderr)


if __name__=='__main__':unittest.main()
