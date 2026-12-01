"""Synthetic service responses verify freshness/semantics, not navigation success."""
from concurrent.futures import Future
import importlib
from types import SimpleNamespace as NS
from pathlib import Path
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'ros2_ws/src/carehome_navigation'))

def message(frame='map',stamp=10,cost=0):
    return NS(header=NS(frame_id=frame,stamp=NS(sec=stamp,nanosec=0)),
              metadata=NS(size_x=20,size_y=20,resolution=.1,
                origin=NS(position=NS(x=-1.,y=-1.),orientation=NS(x=0.,y=0.,z=0.,w=1.))),
              data=[cost]*400)

class Client:
    def __init__(self):self.pending=[];self.removed=[]
    def service_is_ready(self):return True
    def call_async(self,request):
        f=Future();self.pending.append(f);return f
    def remove_pending_request(self,future):self.removed.append(future)

class SelectionSnapshotTests(unittest.TestCase):
    def api(self):return importlib.import_module('carehome_navigation.selection')

    def test_raw_costs_preserve_lethal_and_unknown_without_double_inflation(self):
        api=self.api()
        for value,expected in [(0,0),(100,0),(253,0),(254,100),(255,-1)]:
            self.assertEqual(api.master_grid(message(cost=value)).data[0],expected)
        with self.assertRaises(ValueError):api.master_grid(message(frame='odom'))

    def test_complete_service_snapshot_is_consumed_once_then_refreshed(self):
        api=self.api();client=Client();published=[]
        feed=api.SelectionCostmap(client,lambda:object(),published.append)
        self.assertIsNone(feed.poll(10,0));self.assertEqual(len(client.pending),1)
        self.assertIsNone(feed.poll(10,.1));self.assertEqual(len(client.pending),1)
        client.pending[0].set_result(NS(map=message()))
        snapshot=feed.poll(10,.2);self.assertEqual(snapshot.stamp,10);self.assertEqual(len(published),1)
        self.assertIsNone(feed.poll(10,.3));self.assertEqual(len(client.pending),2)

    def test_stale_future_invalid_and_missing_snapshots_never_authorize_selection(self):
        api=self.api()
        for reply in (message(stamp=1),message(stamp=11),message(frame='odom')):
            client=Client();feed=api.SelectionCostmap(client,lambda:object(),lambda m:None)
            self.assertIsNone(feed.poll(10,0));client.pending[0].set_result(NS(map=reply))
            self.assertIsNone(feed.poll(10,.2))
            with self.assertRaises(RuntimeError):feed.poll(10,5.)
        client=Client();feed=api.SelectionCostmap(client,lambda:object(),lambda m:None)
        self.assertIsNone(feed.poll(10,0));self.assertIsNone(feed.poll(10,1.1))
        self.assertEqual(client.removed,client.pending)
        with self.assertRaises(RuntimeError):feed.poll(10,5.)

if __name__=='__main__':unittest.main()
