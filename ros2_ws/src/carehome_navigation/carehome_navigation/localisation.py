"""Scan-time, motion-compensated estimator consistency; no absolute truth.

M_i is SLAM's committed map->base pose and O_i is odom->base at the SAME
scan stamp. Predict M_i from M_(i-1) * inv(O_(i-1)) * O_i. Integrate the
signed map-axis position/heading innovations, not map->odom coordinates.
Passive odometry-origin changes cancel; passive map rotation rotates the
position innovations without changing their norm. Constant corrections plus
ordinary robot motion contribute zero. Coherent systematic bias is undetected.
"""
import math


def compose(a,b):
    c,s=math.cos(a[2]),math.sin(a[2])
    return (a[0]+c*b[0]-s*b[1],a[1]+s*b[0]+c*b[1],a[2]+b[2])


def inverse(a):
    c,s=math.cos(a[2]),math.sin(a[2])
    return (-c*a[0]-s*a[1],s*a[0]-c*a[1],-a[2])


class ScanLocalisation:
    def __init__(self):
        self.stamp=None
        self.map_pose=self.odom_pose=self.transform=self.correction=None

    def accept(self,stamp,map_pose,odom_pose):
        if not all(math.isfinite(v) for v in (stamp,*map_pose,*odom_pose)):
            raise ValueError('nonfinite scan-time localisation pair')
        if self.stamp is not None and stamp<self.stamp:
            raise ValueError('out-of-order scan-time localisation pair')
        if stamp==self.stamp and map_pose==self.map_pose and odom_pose==self.odom_pose:
            return False
        if self.stamp is None:
            self.correction=(0.,0.,0.)
        else:
            prediction=compose(self.map_pose,compose(inverse(self.odom_pose),odom_pose))
            dx,dy=map_pose[0]-prediction[0],map_pose[1]-prediction[1]
            dyaw=math.remainder(map_pose[2]-prediction[2],2*math.pi)
            self.correction=tuple(a+b for a,b in zip(self.correction,(dx,dy,dyaw)))
        self.stamp,self.map_pose,self.odom_pose=stamp,tuple(map_pose),tuple(odom_pose)
        self.transform=compose(map_pose,inverse(odom_pose))
        return True

    def coherent(self,live_transform):
        # Numeric pairing tolerance, not a localisation/safety threshold. The
        # SLAM TF publisher can temporarily label its old matrix with a new scan
        # stamp. A committed /pose + exact odometry pair must agree before grant.
        return bool(self.transform is not None and live_transform is not None and
                    all(math.isfinite(v) for v in live_transform) and
                    math.dist(self.transform[:2],live_transform[:2])<=1e-5 and
                    abs(math.remainder(self.transform[2]-live_transform[2],2*math.pi))<=1e-5)


class ScanPoseBuffer:
    """Bounded callback-order tolerance; never pair a pose with latest TF.

    Five seconds bounds waiting for exact scan-time odometry, independently of
    map plateau duration. Pending/malformed/stale evidence cannot authorize a
    grant. Holding an unchanged committed correction while stationary is allowed
    only with live TF coherence and the separate raw scan/TF/health checks.
    """
    def __init__(self):
        self.estimate=ScanLocalisation()
        self.pending=[]
        self.reason='waiting for committed scan-time localisation pair'

    @property
    def correction(self):
        return self.estimate.correction

    def enqueue(self,stamp,pose):
        if not all(math.isfinite(v) for v in (stamp,*pose)):
            self.reason='nonfinite committed SLAM pose';return
        if len(self.pending)>=100:
            self.reason='scan-time localisation queue overflow';self.pending.clear()
        self.pending.append((stamp,tuple(pose)))

    def drain(self,lookup,now):
        updates=[]
        while self.pending:
            stamp,pose=self.pending[0]
            if not -.5<=now-stamp<=5.:
                self.pending.pop(0);self.reason='stale/future committed SLAM pose';continue
            try:
                odom=lookup(stamp)
            except LookupError:
                self.reason='waiting for exact scan-time odometry';break
            self.pending.pop(0)
            try:
                if self.estimate.accept(stamp,pose,odom):updates.append(self.correction)
                self.reason=''
            except ValueError as exc:
                self.reason=str(exc)
        return updates

    def coherent(self,live_transform):
        return not self.pending and not self.reason and self.estimate.coherent(live_transform)
