import unittest
from task_manager.adaptive_demo import run_scenarios


class AdaptiveDemoTests(unittest.TestCase):
    def test_a_safe_reorder_restores_urgent_priority(self):
        demo=run_scenarios()['A']
        self.assertEqual(demo['deliveries'],['room_1','room_2','room_3'])
        self.assertEqual(demo['attempts']['room_2'],2)
        self.assertEqual(demo['cancellations'],1)
        self.assertEqual(demo['states']['room_2'],'DELIVERED')

    def test_b_temporary_blockage_does_not_reorder(self):
        demo=run_scenarios()['B']
        self.assertEqual(demo['deliveries'],['room_2','room_1','room_3'])
        self.assertEqual(demo['cancellations'],0)

    def test_c_persistent_blockage_exhausts_budget_with_one_alert(self):
        demo=run_scenarios()['C']
        self.assertEqual(demo['states']['room_2'],'FAILED')
        self.assertEqual(demo['attempts']['room_2'],3)
        self.assertEqual(demo['alerts'],['attempt_budget_exhausted'])
