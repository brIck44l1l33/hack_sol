"""Replay a stationary startup map: keep information thresholds, try other views."""
import json
import math
from pathlib import Path
from types import SimpleNamespace as S
import unittest

from go1_navigation.frontiers import FrontierMap
from go1_navigation.frontier_ranking import FrontierRanking
from go1_navigation.footprint_collision import FootprintCollision
from go1_navigation.route_geometry import pose_variants


class StartFrontierRegression(unittest.TestCase):
    def setUp(self):
        self.snapshot=json.loads((Path(__file__).parent/'fixtures/t5_start_map_regression.json').read_text())
        s=self.snapshot
        msg=S(data=[value for value,count in s['runs'] for _ in range(count)],
              info=S(width=s['width'],height=s['height'],resolution=s['resolution'],
                     origin=S(position=S(x=s['origin'][0],y=s['origin'][1]),
                              orientation=S(x=0.,y=0.,z=0.,w=1.))))
        self.grid=FrontierMap(msg,.245)
        self.robot=s['robot'];self.goal=s['goal']
        self.ranking=FrontierRanking(strict=False,reject_low_information=True,
                                    min_unknown_area=.08,min_new_boundary=.25)

    def test_reachable_start_is_not_the_cause_of_empty_selection(self):
        costs=self.grid.reachable_costs(self.robot[:2])
        self.assertGreater(len(costs),500)
        self.assertEqual(self.grid.grid[self.grid.cell(self.robot)],0)

    def test_another_view_opens_frontier_without_lowering_information_threshold(self):
        items=self.grid.candidates(self.robot[:2],self.goal,ranking=self.ranking)
        self.assertTrue(items)
        self.assertGreater(items[0]['xy'][0],self.robot[0])
        self.assertFalse(items[0]['backtracking'])
        self.assertTrue(all(i['new_unknown_boundary_m']>=.25 for i in items))
        self.assertTrue(all(not i['low_information'] for i in items))

    def test_selected_frontier_has_full_body_observation_pose(self):
        item=self.grid.candidates(self.robot[:2],self.goal,ranking=self.ranking)[0]
        collision=FootprintCollision(self.grid,*self.snapshot['half_size'])
        variants=pose_variants(item,self.robot)
        bearing=math.atan2(item['xy'][1]-self.robot[1],item['xy'][0]-self.robot[0])
        for offset in (.1,.2):
            xy=(item['xy'][0]-offset*math.cos(bearing),item['xy'][1]-offset*math.sin(bearing))
            variants.extend(pose_variants({**item,'xy':xy},self.robot))
        valid=[v for v in variants if collision.pose_clear(v) and self.ranking.assess(
            self.grid,{**item,'xy':v[:2],'yaw':v[2]},self.robot[:2],self.goal) is not None]
        self.assertTrue(valid)
        # This selects an observation endpoint; the native planner/controller
        # must still find and check the actual swept path, not its straight chord.
        self.assertTrue(all(self.grid.route_distance(self.robot[:2],v[:2]) is not None for v in valid))

    def test_remembered_viewpoints_still_prevent_redundant_selection(self):
        items=self.grid.candidates(self.robot[:2],self.goal,ranking=self.ranking)
        for item in items:self.ranking.record(item)
        retried=self.grid.candidates(self.robot[:2],self.goal,ranking=self.ranking)
        for item in retried:
            self.assertGreaterEqual(item['new_unknown_boundary_m'],.25)


if __name__=='__main__':unittest.main()
