"""Pure evidence-oracle regressions, not real navigation evidence."""
import unittest
from simulation.corner_evidence import controller_states, terminal_controller_state


def message(uid,stamp,status):
    return {'status_list':[{'goal_info':{'goal_id':{'uuid':[uid]*16},
             'stamp':{'sec':int(stamp),'nanosec':int((stamp-int(stamp))*1e9)}},'status':status}]}


class CornerControllerEvidenceTests(unittest.TestCase):
    def test_empty_or_stale_sensing_results_cannot_confirm_controller_completion(self):
        self.assertFalse(terminal_controller_state({}))
        self.assertEqual(controller_states([{'status_list':[]},message(1,10,4)],set(),20),{})
        self.assertFalse(terminal_controller_state(controller_states([message(1,10,4)],set(),20)))

    def test_only_new_request_correlated_terminal_result_confirms_release(self):
        old=bytes([1]*16).hex()
        records=[message(1,21,4),message(2,21,2),message(2,21,3)]
        active=controller_states(records,{old},20)
        self.assertEqual(active,{bytes([2]*16).hex():3})
        self.assertFalse(terminal_controller_state(active))
        records.append(message(2,21,5))
        self.assertTrue(terminal_controller_state(controller_states(records,{old},20)))


if __name__=='__main__':unittest.main()
