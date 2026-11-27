"""Offline geometry/exploration checks; not auto-run by Docker build."""
import math
from types import SimpleNamespace as S
import unittest
import numpy as np
from go1_navigation.frontiers import FrontierMap,temporary_frontier_retry
from go1_navigation.geometry import rotation,wrap


def message(grid,res=.1,angle=0.):
    return S(info=S(resolution=res,width=grid.shape[1],height=grid.shape[0],
                    origin=S(position=S(x=0.,y=0.),orientation=S(x=0.,y=0.,z=math.sin(angle/2),w=math.cos(angle/2)))),data=grid.ravel().tolist())


class Frontiers(unittest.TestCase):
    def test_cooldown_only_is_distinguished_from_unreachable_geometry(self):
        calls=[]
        def candidates(robot,goal,excluded):
            calls.append(excluded)
            return [{'xy':(2.,1.)}]
        grid=S(candidates=candidates)
        excluded=[((2.,1.),25.),((5.,5.),float('inf'))]
        self.assertEqual(temporary_frontier_retry(grid,(1.,1.),(10.,1.),excluded,10.),25.)
        self.assertEqual(calls,[[(5.,5.)]])

    def test_cooldown_does_not_make_an_unreachable_approach_reachable(self):
        grid=S(candidates=lambda *args:[])
        self.assertIsNone(temporary_frontier_retry(grid,(1.,1.),(10.,1.),[((2.,1.),25.)],10.))

    def test_expired_cooldown_never_delays_a_retry(self):
        grid=S(candidates=lambda *args:self.fail('No active cooldown should not rerun frontier search'))
        self.assertIsNone(temporary_frontier_retry(grid,(1.,1.),(10.,1.),[((2.,1.),9.)],10.))

    def test_only_cooldowns_covering_reachable_candidates_determine_wait(self):
        grid=S(candidates=lambda *args:[{'xy':(2.,1.)}])
        excluded=[((20.,20.),11.),((2.,1.),25.)]
        self.assertEqual(temporary_frontier_retry(grid,(1.,1.),(10.,1.),excluded,10.),25.)

    def test_unknown_branch_has_reachable_approach(self):
        a=np.full((40,50),100);a[10:30,5:35]=0;a[10:30,35:]=-1
        m=FrontierMap(message(a),.34);items=m.candidates((1.5,2.),(4.5,2.))
        self.assertTrue(items)
        for item in items:
            self.assertTrue(m.safe[m.cell(item['xy'])]);self.assertLess(item['xy'][0],3.5)
            self.assertGreater(item['yaw'],-math.pi/2);self.assertLess(item['yaw'],math.pi/2)

    def test_narrow_passage_not_entered(self):
        a=np.full((40,50),100);a[10:30,3:20]=0;a[18:23,20:35]=0;a[10:30,35:]=-1
        m=FrontierMap(message(a),.34)
        self.assertEqual(m.candidates((1.,2.),(4.,2.)),[])

    def test_known_map_has_no_frontiers(self):
        a=np.full((30,30),100);a[2:-2,2:-2]=0
        self.assertEqual(FrontierMap(message(a)).candidates((1.5,1.5),(2.,2.)),[])

    def test_visited_frontier_approach_is_excluded(self):
        a=np.full((40,50),100);a[10:30,5:35]=0;a[10:30,35:]=-1
        m=FrontierMap(message(a));items=m.candidates((1.5,2.),(4.5,2.))
        excluded=[item['xy'] for item in items]
        for item in m.candidates((1.5,2.),(4.5,2.),excluded):
            self.assertTrue(all(math.dist(item['xy'],p)>=.55 for p in excluded))

    def test_rotated_map_coordinates_roundtrip(self):
        m=FrontierMap(message(np.zeros((30,30)),angle=.8))
        for cell in ((0,0),(15,20),(29,29)):self.assertEqual(m.cell(m.world(cell)),cell)

    def test_unknown_start_is_rejected(self):
        a=np.full((40,50),-1);a[10:30,5:35]=0
        self.assertEqual(FrontierMap(message(a)).candidates((.1,.1),(4.,2.)),[])

    def test_grid_edge_cannot_be_used_as_free_space(self):
        m=FrontierMap(message(np.zeros((30,30))),.34)
        self.assertFalse(m.safe[0,0]);self.assertTrue(m.safe[15,15])

    def test_yaw_and_quaternion_validation(self):
        self.assertAlmostEqual(wrap(2*math.pi+.2),.2)
        np.testing.assert_allclose(rotation(S(x=0.,y=0.,z=0.,w=2.)),np.eye(3))
        with self.assertRaises(ValueError):rotation(S(x=0.,y=0.,z=0.,w=0.))

    def test_diagnostics_distinguish_unknown_start_and_clearance(self):
        a=np.full((40,50),100);a[10:30,5:35]=0;a[10:30,35:]=-1
        grid=FrontierMap(message(a))
        for xy,reason in (((4.,2.),'start_unknown'),((.55,1.05),'start_clearance_too_low'),
                         ((.1,.1),'start_occupied'),((-1.,2.),'start_outside_map')):
            with self.subTest(reason=reason):
                self.assertEqual(grid.candidates(xy,(5.,2.)),[])
                self.assertEqual(grid.candidate_diagnostics['reachable_reason'],reason)
                self.assertEqual(grid.candidate_diagnostics['reachable_cells'],0)

    def test_diagnostics_explain_completed_view_memory_rejection(self):
        from go1_navigation.frontier_ranking import FrontierRanking
        a=np.full((40,50),100);a[10:30,5:35]=0;a[10:30,35:]=-1
        grid=FrontierMap(message(a));ranking=FrontierRanking(strict=False,reject_low_information=True)
        ranking.visible_unknown=lambda *a:{(15,35),(16,35),(17,35),(18,35)}
        items=grid.candidates((1.5,2.),(5.,2.),ranking=ranking)
        self.assertTrue(items);ranking.record(items[0])
        self.assertEqual(grid.candidates((1.5,2.),(5.,2.),ranking=ranking),[])
        diagnostic=grid.candidate_diagnostics
        self.assertGreater(diagnostic['reachable_cells'],0)
        self.assertGreater(diagnostic['ranking_rejections']['completed_view_memory'],0)
        self.assertEqual(diagnostic['candidates_chosen'],0)

    def test_diagnostics_distinguish_exclusions_from_absent_frontiers(self):
        a=np.full((40,50),100);a[10:30,5:35]=0;a[10:30,35:]=-1
        grid=FrontierMap(message(a))
        grid.candidates((1.5,2.),(5.,2.),excluded=[(3.,y/10.) for y in range(10,31)])
        self.assertGreater(grid.candidate_diagnostics['approaches_excluded'],0)
        self.assertGreater(grid.candidate_diagnostics['frontier_groups'],0)
        a[a<0]=100;grid=FrontierMap(message(a));grid.candidates((1.5,2.),(5.,2.))
        self.assertEqual(grid.candidate_diagnostics['frontier_cells'],0)
        self.assertEqual(grid.candidate_diagnostics['frontier_groups'],0)

    def test_successful_search_diagnostics_survive_route_queries(self):
        a=np.full((40,50),100);a[10:30,5:35]=0;a[10:30,35:]=-1
        grid=FrontierMap(message(a));items=grid.candidates((1.5,2.),(5.,2.))
        before=dict(grid.candidate_diagnostics)
        grid.route_to((1.5,2.),items[0]['xy'])
        self.assertEqual(grid.candidate_diagnostics,before)
        self.assertEqual(before['candidates_chosen'],len(items))


if __name__=='__main__':unittest.main()
