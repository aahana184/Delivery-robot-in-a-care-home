"""Complete current master snapshots for frontier selection; no obstacle expiry."""
from dataclasses import dataclass
import math
from .exploration import Grid


def master_grid(message):
    i=message.metadata;o=i.origin;q=o.orientation
    if (message.header.frame_id!='map' or not (abs(q.x)+abs(q.y)<1e-5 and
            abs(q.w*q.w+q.z*q.z-1.)<1e-3) or any(v<0 or v>255 for v in message.data)):
        raise ValueError('invalid master frame/origin/costs')
    # Exactly the execution guard's raw-cost interpretation. Inflation includes
    # robot size already; only lethal geometry and unknown constrain the disks.
    return Grid(i.size_x,i.size_y,i.resolution,
                tuple(-1 if v==255 else 100 if v==254 else 0 for v in message.data),
                (o.position.x,o.position.y,2*math.atan2(q.z,q.w)))


@dataclass(frozen=True)
class CostmapSnapshot:
    grid: Grid
    stamp: float
    received: float


class SelectionCostmap:
    """Nonblocking GetCostmap; no stale full-topic/incremental-update race.

    Each returned snapshot is used once. Missing/invalid snapshots hold new
    submissions, fail after five steady seconds, and cannot extend run budgets.
    Snapshot stamps are response times, never renewed sensor observation ages.
    """
    def __init__(self,client,request,publish):
        self.client,self.request,self.publish=client,request,publish
        self.pending=None
        self.waiting_since=None
        self.error='waiting for complete selection costmap'

    def poll(self,now,steady):
        if self.waiting_since is None:self.waiting_since=steady
        if steady-self.waiting_since>=5.:
            raise RuntimeError('selection costmap unavailable for 5 s: '+self.error)
        if self.pending is not None:
            future,sent=self.pending
            if future.done():
                self.pending=None
                try:
                    message=future.result().map
                    stamp=message.header.stamp.sec+message.header.stamp.nanosec/1e9
                    if not stamp>0 or not -.5<=now-stamp<=5. or steady-sent>5.:
                        raise ValueError('stale or future selection costmap')
                    grid=master_grid(message)
                    self.publish(message)
                    self.waiting_since=None
                    self.error=''
                    return CostmapSnapshot(grid,stamp,steady)
                except Exception as exc:self.error=str(exc)
            elif steady-sent>=1.:
                self.client.remove_pending_request(future)
                self.pending=None;self.error='selection costmap service timeout'
            return None
        if self.client.service_is_ready():
            self.pending=(self.client.call_async(self.request()),steady)
        else:self.error='selection costmap service not ready'
        return None
