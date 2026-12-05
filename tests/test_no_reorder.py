import unittest

from carehome_task_manager.no_reorder import delivered_order, evaluate, expected_order
from carehome_task_manager.request_schedule import ScheduledRequest

def s2_requests():
    return [
        ScheduledRequest(request_id='s2-r1', destination_id='room_2', priority=3, send_at_s=0.0),
        ScheduledRequest(request_id='s2-r2', destination_id='room_1', priority=2, send_at_s=0.0),
        ScheduledRequest(request_id='s2-r3', destination_id='room_3', priority=1, send_at_s=0.0),
    ]

def delivered(*ids):
    return [(request_id, 'DELIVERED', 10.0 * n, '') for n, request_id in enumerate(ids, 1)]


class NoReorderTest(unittest.TestCase):

    def test_expected_order_is_highest_priority_first(self):
        self.assertEqual(expected_order(s2_requests()), ['s2-r1', 's2-r2', 's2-r3'])

    def test_in_order_delivery_passes(self):
        report = evaluate(delivered('s2-r1', 's2-r2', 's2-r3'), s2_requests(), [])
        self.assertTrue(report['passed'], report['problems'])

    def test_swapped_order_fails(self):
        report = evaluate(delivered('s2-r2', 's2-r1', 's2-r3'), s2_requests(), [])
        self.assertFalse(report['passed'])
        self.assertIn('differs from expected', report['problems'][0])

    def test_undelivered_request_fails(self):
        statuses = delivered('s2-r1', 's2-r2') + [('s2-r3', 'FAILED', 40.0, 'timeout')]
        report = evaluate(statuses, s2_requests(), [])
        self.assertFalse(report['passed'])
        self.assertIn('s2-r3 ended FAILED', report['problems'][0])

    def test_blocked_room_fails_even_in_order(self):
        report = evaluate(delivered('s2-r1', 's2-r2', 's2-r3'), s2_requests(), ['room_1'])
        self.assertFalse(report['passed'])
        report = evaulate(delivered('s2-r1', 's2-r2', 's2-r3'), s2_requests(), ['room_1'])        self.assertIn('room_1 was reported blocked', report['problems'][0])

    def test_repeated_statuses_count_once(self):
        statuses = delivered('s2-r1') + delivered('s2-r1', 's2-r2', 's2-r3')
        self.assertEqual(delivered_order(statuses), ['s2-r1', 's2-r2', 's2-r3'])


if __name__ == '__main__':
    unittest.main()