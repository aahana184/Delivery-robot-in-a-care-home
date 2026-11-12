import json
import subprocess
import sys
import unittest


class DemoTests(unittest.TestCase):
    def test_three_deliveries_are_deterministic_and_report_mock_arrivals(self):
        def run():
            return subprocess.check_output(
                [sys.executable, "-m", "task_manager.demo"], text=True,
            )
        first = run()
        self.assertEqual(first, run())
        records = [json.loads(line) for line in first.splitlines()]
        self.assertEqual([r["destination_id"] for r in records],
                         ["room_2", "room_1", "room_3"])
        self.assertEqual([r["completed_at"] for r in records], [2, 5, 9])
        self.assertTrue(all(r["state"] == "DELIVERED" and r["mode"] == "mock"
                            for r in records))
        self.assertEqual(len({r["attempt_id"] for r in records}), 3)


if __name__ == "__main__":
    unittest.main()
