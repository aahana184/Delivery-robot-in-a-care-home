"""Frontiers from a live occupancy grid only. No ROS or world geometry inputs."""
from collections import deque
from dataclasses import dataclass
import hashlib
import heapq
import math


@dataclass(frozen=True)
class Grid:
    width: int
    height: int
    resolution: float
    data: tuple
    origin: tuple = (0.0, 0.0, 0.0)

    def __post_init__(self):
        if (self.width <= 0 or self.height <= 0 or len(self.data) != self.width*self.height
                or not math.isfinite(self.resolution) or self.resolution <= 0
                or len(self.origin) != 3 or not all(math.isfinite(v) for v in self.origin)
                or any(v < -1 or v > 100 for v in self.data)):
            raise ValueError('invalid occupancy grid')

    def cell(self, x, y):
        dx, dy = x-self.origin[0], y-self.origin[1]
        c, s = math.cos(self.origin[2]), math.sin(self.origin[2])
        return (math.floor((c*dx+s*dy)/self.resolution),
                math.floor((-s*dx+c*dy)/self.resolution))

    def world(self, x, y):
        dx, dy = (x+0.5)*self.resolution, (y+0.5)*self.resolution
        c, s = math.cos(self.origin[2]), math.sin(self.origin[2])
        return (self.origin[0]+c*dx-s*dy, self.origin[1]+s*dx+c*dy)

    def free(self, x, y):
        return (0 <= x < self.width and 0 <= y < self.height
                and 0 <= self.data[y*self.width+x] <= 20)

    def neighbours(self, cell):
        x, y = cell
        return ((x-1, y), (x+1, y), (x, y-1), (x, y+1))

    def disk(self, radius, offset=(0.0, 0.0)):
        # Circle-to-cell rectangles at a cell-centred pose, as in clear().
        # Adding half a diagonal to every centre distance over-rejects axis-aligned
        # openings (a 0.45 m opening incorrectly rejected the 0.22 m disk).
        cells = radius/self.resolution
        n = math.ceil(cells+0.5+max(abs(v) for v in offset))
        return tuple((x, y) for y in range(-n, n+1) for x in range(-n, n+1)
                     if math.hypot(max(x-.5-offset[0],0,offset[0]-x-.5),
                                   max(y-.5-offset[1],0,offset[1]-y-.5)) <= cells)

    def eroded_cells(self, radius, offset=(0.0, 0.0)):
        """The same conservative disk erosion, using row bits instead of per-cell floods."""
        if not math.isfinite(radius) or radius < 0:
            raise ValueError('invalid erosion radius')
        rows = [sum(1 << x for x in range(self.width) if self.free(x, y))
                for y in range(self.height)]
        offsets = self.disk(radius, offset)
        result = set()
        for y in range(self.height):
            bits = rows[y]
            for dx, dy in offsets:
                if not 0 <= y+dy < self.height:
                    bits = 0
                    break
                other = rows[y+dy]
                bits &= other >> dx if dx >= 0 else other << -dx
                if not bits:
                    break
            while bits:
                lowest = bits & -bits
                result.add((lowest.bit_length()-1, y))
                bits ^= lowest
        return result

    def cells_clear_in(self, other, radius, cells):
        """Check actual world-space disks, including differing grid phases.

        Equal-resolution/orientation grids permit an exact row-bit erosion at
        their fractional offset. Other geometries use the same exact clear()
        predicate. Never borrow indices or add a blanket half-cell margin.
        """
        if (self.resolution == other.resolution and
                abs(math.remainder(self.origin[2]-other.origin[2],2*math.pi))<1e-12):
            wx,wy=self.world(0,0);dx,dy=wx-other.origin[0],wy-other.origin[1]
            c,s=math.cos(other.origin[2]),math.sin(other.origin[2]);r=other.resolution
            sx,sy=(c*dx+s*dy)/r,(-s*dx+c*dy)/r
            ix,iy=math.floor(sx),math.floor(sy)
            safe=other.eroded_cells(radius,(sx-ix-.5,sy-iy-.5))
            return {cell for cell in cells if (cell[0]+ix,cell[1]+iy) in safe}
        return {cell for cell in cells if other.clear(*self.world(*cell),radius)}

    def fingerprint(self,x,y,radius):
        """Local feasibility evidence, independent of stamps or distant resize."""
        dx,dy=x-self.origin[0],y-self.origin[1];c,s=math.cos(self.origin[2]),math.sin(self.origin[2])
        # ROS serializes resolution as float32 while rolling origins retain
        # the configured double cell step. Recover its seven significant
        # decimal digits for HASH COORDINATES ONLY, including crop and phase.
        # Exact original resolution remains in the hash and all safety checks.
        canonical=float(format(self.resolution,'.7g'))
        sx,sy=(c*dx+s*dy)/canonical,(-s*dx+c*dy)/canonical
        sx,sy=round(sx,9),round(sy,9);ix,iy=math.floor(sx),math.floor(sy)
        n=math.ceil(radius/self.resolution)+1
        values=bytes(255 if not (0<=xx<self.width and 0<=yy<self.height) or
                     self.data[yy*self.width+xx]<0 else
                     0 if self.data[yy*self.width+xx]<=20 else 100
                     for yy in range(iy-n,iy+n+1) for xx in range(ix-n,ix+n+1))
        geometry=(self.resolution,round(float(self.origin[2]),9),round(sx-ix,9),round(sy-iy,9))
        return hashlib.blake2b(repr(geometry).encode()+values,digest_size=12).hexdigest()

    def clear(self, x, y, clearance):
        if not all(math.isfinite(v) for v in (x, y, clearance)) or clearance < 0:
            return False
        dx, dy = x-self.origin[0], y-self.origin[1]
        c, s = math.cos(self.origin[2]), math.sin(self.origin[2])
        lx, ly = c*dx+s*dy, -s*dx+c*dy
        r = self.resolution
        # Check circle-to-cell rectangles at the actual pose, not the centre of
        # its containing grid cell (RViz labels and TF poses are not cell-centred).
        for cy in range(math.floor((ly-clearance)/r), math.floor((ly+clearance)/r)+1):
            for cx in range(math.floor((lx-clearance)/r), math.floor((lx+clearance)/r)+1):
                distance = math.hypot(max(cx*r-lx, 0, lx-(cx+1)*r),
                                      max(cy*r-ly, 0, ly-(cy+1)*r))
                if distance <= clearance and not self.free(cx, cy):
                    return False
        return True


@dataclass(frozen=True)
class FrontierGoal:
    x: float
    y: float
    yaw: float
    path_length: float
    evidence: str = ''
    frontier: tuple = ()
    start_evidence: str = ''
    refined: bool = False
    sensing_evidence: str = ''
    narrow: bool = False   # route needs a passage narrower than the stopping disc
    look_in: bool = False  # wide-side stand-off that looks through such a passage

    @property
    def pose_key(self):
        return (round(self.x/.05),round(self.y/.05))

    @property
    def key(self):
        # World-space bins remain meaningful when SLAM resizes/repositions its grid.
        return (round(self.x/0.5), round(self.y/0.5))


@dataclass(frozen=True)
class Survey:
    frontier_cells: int
    goals: tuple
    start_valid: bool
    dual_grid: bool = False
    rejections: tuple = ()
    blocked_start: str = ''
    # Preflight held narrow (room) goals back for a wide goal that is cooling
    # down: waiting, not "nothing left to try" (corridor first only).
    held: bool = False


def _subcell_goals(grid, master, position, associations, distances, *,
                   goal_clearance, route_clearance, reach, robot_yaw,
                   goal_tolerance, yaw_tolerance, sensing_turn, approach_m,
                   start_evidence, max_goals, rejected):
    """Bounded endpoint sampling fallback; never a path certificate.

    At most32 cells x24 samples. The support erosion is a necessary bound:
    moving a centre by d cannot improve its obstacle clearance by more than d.
    Every positive still uses exact disks and the usual native planner/check.
    """
    radius=grid.resolution
    support=max(0.,goal_clearance-.4*radius*math.sqrt(2))
    cells=grid.cells_clear_in(master,support,grid.eroded_cells(support))
    cells=sorted(cells & associations.keys(),key=lambda c:(distances[c],c))[:32]
    rejected['subcell_cells']=len(cells)
    offsets=[(x/5,y/5) for x in range(-2,3) for y in range(-2,3) if x or y]
    c,s=math.cos(grid.origin[2]),math.sin(grid.origin[2])
    samples=[]
    for cell in cells:
        cx,cy=grid.world(*cell)
        for dx,dy in offsets:
            rejected['subcell_samples']+=1
            distance=math.hypot(dx,dy)*radius
            x,y=cx+(c*dx-s*dy)*radius,cy+(s*dx+c*dy)*radius
            if not grid.clear(x,y,goal_clearance):
                rejected['slam_endpoint']+=1;continue
            if not master.clear(x,y,goal_clearance):
                rejected['master_endpoint']+=1;continue
            # This enclosing disk contains the COMPLETE centre-to-sample sweep,
            # rather than inferring a connection from two safe endpoints.
            if not (grid.clear(cx,cy,route_clearance+distance) and
                    master.clear(cx,cy,route_clearance+distance)):
                rejected['route_or_robot_clearance']+=1;continue
            near=math.dist(position,(x,y))<=goal_tolerance
            associated=None
            for depth,boundary,cluster in associations[cell]:
                if depth*radius+distance>reach*radius:continue
                fx,fy=grid.world(*boundary);yaw=math.atan2(fy-y,fx-x)
                if near and (robot_yaw is None or
                        abs(math.remainder(yaw-robot_yaw,2*math.pi))<=yaw_tolerance+sensing_turn):
                    continue
                associated=(yaw,cluster);break
            if associated is None:
                rejected['subcell_heading']+=1;continue
            samples.append((x,y,associated[0],distances[cell]*radius+distance,
                            associated[1],near))
    # Prefer the interior of the sampled admissible region over its first
    # barely-clear edge. Do not fill the result with tiny equivalent offsets.
    goals=[]
    while samples and len(goals)<max_goals:
        mx=sum(p[0] for p in samples)/len(samples);my=sum(p[1] for p in samples)/len(samples)
        point=min(samples,key=lambda p:((p[0]-mx)**2+(p[1]-my)**2,p[3],p[0],p[1],p[2]))
        x,y,yaw,length,cluster,near=point
        key=(round(x/.05),round(y/.05));anchor=(key[0]*.05,key[1]*.05)
        evidence=(grid.fingerprint(*anchor,approach_m+goal_clearance+.05*math.sqrt(2))+
                  master.fingerprint(*anchor,approach_m+goal_clearance+.05*math.sqrt(2)))
        sensing=''
        if near:
            start_key=(round(position[0]/.05),round(position[1]/.05))
            start_anchor=(start_key[0]*.05,start_key[1]*.05)
            sensing=(repr(start_key)+grid.fingerprint(*start_anchor,approach_m+goal_clearance+goal_tolerance)+
                     master.fingerprint(*start_anchor,approach_m+goal_clearance+goal_tolerance))
        goals.append(FrontierGoal(x,y,yaw,length,evidence,cluster,start_evidence,True,sensing))
        samples=[p for p in samples if math.dist(p[:2],(x,y))>=.25 and
                 (round(p[0]/.05),round(p[1]/.05))!=key]
    return goals


def _wide_cells(grid, goal_safe, distances, slack=10):
    """Stopping-disc cells the robot reaches without a passage narrower than the disc.

    A 4-connected flood inside goal_safe and distances, seeded by the reachable
    goal_safe cells within `slack` cells of route distance of the nearest one.
    For the custom robot a 1.2 m room door is narrower than its 0.62 m stopping
    disc, so the rooms fall outside the corridor's wide set. Empty when no
    reachable cell fits the disc. Ranking only: it proves nothing about paths.
    """
    reachable={cell for cell in distances if cell in goal_safe}
    if not reachable:return set()
    nearest=min(distances[cell] for cell in reachable)
    wide={cell for cell in reachable if distances[cell]<=nearest+slack}
    queue=deque(sorted(wide))
    while queue:
        for other in grid.neighbours(queue.popleft()):
            if other in reachable and other not in wide:
                wide.add(other);queue.append(other)
    return wide


def _nearest_wide(grid, free, wide, limit):
    """Free-space steps to the nearest wide cell, and that cell, for free cells within `limit`.

    One breadth-first flood out of `wide` through known free cells, so it never
    looks through a wall or unknown space. A frontier cluster's look-in is the
    wide cell nearest to any of its cells: the first one a flood from it meets.
    """
    nearest={cell:(0,cell) for cell in wide}
    queue=deque(sorted(wide))
    while queue:
        here=queue.popleft();depth,source=nearest[here]
        if depth>=limit:continue
        for other in grid.neighbours(here):
            if other in free and other not in nearest:
                nearest[other]=(depth+1,source);queue.append(other)
    return nearest


def survey(grid, position, *, clearance=0.22, approach_m=0.8, goal_tolerance=0.0,
           master=None, max_approaches=3, tracking_allowance=0.0, start_transition_m=0.5,
           remaining_transition_m=None, start_admission=None, robot_yaw=None,
           yaw_tolerance=.4, sensing_turn=.1, corridor_first=False):
    """Four-connected, footprint-eroded free-space reachability; unknown is blocked.

    A frontier is a free cell adjacent to unknown. Goals stand back in known free
    space. This proves grid reachability, not Nav2 success; Nav2 still checks its
    live costmaps and collision monitor. Even small/unreachable frontiers count
    as residual work and therefore prevent a false full-completion claim.
    """
    if (not math.isfinite(clearance) or clearance <= 0 or approach_m <= clearance
            or not math.isfinite(goal_tolerance) or goal_tolerance < 0
            or not math.isfinite(tracking_allowance) or tracking_allowance < 0
            or not math.isfinite(start_transition_m) or start_transition_m <= 0
            or not math.isfinite(yaw_tolerance) or yaw_tolerance<0
            or not math.isfinite(sensing_turn) or sensing_turn<0
            or (robot_yaw is not None and not math.isfinite(robot_yaw))
            or type(max_approaches) is not int or not 1<=max_approaches<=3):
        raise ValueError('invalid clearance or frontier approach distance')
    remaining = start_transition_m if remaining_transition_m is None else remaining_transition_m
    if not math.isfinite(remaining) or not 0 <= remaining <= start_transition_m:
        raise ValueError('invalid remaining start-transition allowance')
    free = {(x, y) for y in range(grid.height) for x in range(grid.width) if grid.free(x, y)}
    frontier = {cell for cell in free if any(
        not (0 <= x < grid.width and 0 <= y < grid.height) or grid.data[y*grid.width+x] == -1
        for x, y in grid.neighbours(cell))}
    allowance=0.
    if start_admission is not None:
        if not start_admission.valid:raise ValueError('invalid authoritative start admission')
        if not start_admission.accepted:
            reason=start_admission.reason or 'BLOCKED_START: native start admission rejected'
            valid=all(math.isfinite(v) for v in position) and grid.clear(*position,clearance) and (master is None or master.clear(*position,clearance))
            return Survey(len(frontier),(),valid,master is not None,(('controller_start_admission',1),),reason)
        allowance=start_admission.stopping_allowance
        if not math.isfinite(allowance) or allowance<=0:raise ValueError('invalid authoritative stopping allowance')
    route_clearance = clearance+tracking_allowance
    safe = grid.eroded_cells(route_clearance)
    # Nav2 may finish anywhere within its configured XY tolerance. Reserve that
    # additional disk at the target so a legitimate early stop remains safe.
    # Tracking reserve is inside the stopping disk, not added to it twice.
    goal_clearance = clearance+max(goal_tolerance,tracking_allowance)
    goal_safe = grid.eroded_cells(goal_clearance)
    slam_goal_safe=goal_safe
    if master is not None:
        safe=grid.cells_clear_in(master,route_clearance,safe)
        goal_safe=grid.cells_clear_in(master,goal_clearance,goal_safe)
    if not all(math.isfinite(v) for v in position):
        return Survey(len(frontier), (), False,master is not None,(),
                      'BLOCKED_START: invalid current pose' if start_admission is not None else '')
    start = grid.cell(*position)
    centre = grid.world(*start)
    if (not grid.clear(*position,clearance) or
            (master is not None and not master.clear(*position,clearance)) or
            (tracking_allowance==0 and (not grid.clear(*centre,clearance) or
                (master is not None and not master.clear(*centre,clearance))))):
        return Survey(len(frontier), (), False,master is not None,(),
                      'BLOCKED_START: current grids invalidate execution clearance' if start_admission is not None else '')
    distances = {start: 0}
    if (start not in safe or not grid.clear(*position,route_clearance) or
            (master is not None and not master.clear(*position,route_clearance))):
        from .start_transition import transition_seeds
        protected=clearance+allowance
        if allowance and (not grid.clear(*position,protected) or (master is not None and not master.clear(*position,protected))):
            return Survey(len(frontier),(),True,master is not None,(('controller_start_admission',1),),'BLOCKED_START: current grids invalidate stopping clearance')
        # transition_seeds needs a positive distance; with only the stopping allowance
        # left there is no protected connection, so report BLOCKED_START, not an error.
        distances=(transition_seeds(grid,master,position,safe,protected,route_clearance,remaining-allowance)
                   if remaining>allowance else {})
        if not distances:
            return Survey(len(frontier), (), True,master is not None,
                          (('tracking_start_clearance',1),),
                          'BLOCKED_START: no protected connection to normal reserve' if start_admission is not None else '')
    # Anchor evidence to the observed cell, not submillimetre TF jitter. This
    # scopes reconsideration of one failed endpoint; it is NOT a NavFn prefix.
    start_evidence=('' if master is None else
        grid.fingerprint(*centre,start_transition_m+route_clearance)+
        master.fingerprint(*centre,start_transition_m+route_clearance))
    queue=[(distance,cell) for cell,distance in distances.items()]
    heapq.heapify(queue)
    while queue:
        distance,here=heapq.heappop(queue)
        if distance!=distances[here]:continue
        for other in grid.neighbours(here):
            if other in safe and distance+1<distances.get(other,float('inf')):
                distances[other]=distance+1
                heapq.heappush(queue,(distance+1,other))
    # Corridor first: a target outside `wide` needs a passage narrower than the
    # stopping disc (a room door for the custom robot) and is marked narrow.
    # Off unless the robot asks for it (robots.json exploration_corridor_first);
    # off, there is no wide set, no narrow goal and no look-in: the survey is
    # exactly as before.
    wide=_wide_cells(grid,goal_safe,distances) if corridor_first else set()
    unserved,target_cells=[],set()
    remaining, goals = set(frontier), []
    rejected={'slam_endpoint':0,'master_endpoint':0,'route_or_robot_clearance':0,
              'subcell_cells':0,'subcell_samples':0,'subcell_heading':0}
    associations={}
    reach = math.ceil(approach_m/grid.resolution)
    while remaining:
        first = min(remaining)
        remaining.remove(first)
        cluster, queue = [first], deque([first])
        while queue:
            for other in grid.neighbours(queue.popleft()):
                if other in remaining:
                    remaining.remove(other)
                    cluster.append(other)
                    queue.append(other)
        cx = sum(c[0] for c in cluster)/len(cluster)
        cy = sum(c[1] for c in cluster)/len(cluster)
        centroid=grid.world(cx,cy)
        cluster_key=(round(centroid[0]/.05),round(centroid[1]/.05),len(cluster))
        # Associate a stand-off goal with a frontier using only a short free-space
        # flood. A Euclidean-only association could look through an intervening wall.
        candidates = {}
        queue = deque((cell, 0, cell) for cell in cluster)
        seen = set(cluster)
        while queue:
            here, depth, boundary = queue.popleft()
            if here in distances and here in goal_safe:
                candidates[here] = (depth, boundary)
            elif here not in slam_goal_safe:
                rejected['slam_endpoint']+=1
            else:
                rejected['master_endpoint' if here not in goal_safe else 'route_or_robot_clearance']+=1
            if master is not None and here in distances and here in safe:
                prior=associations.get(here,[])
                associations[here]=sorted(set(prior+[(depth,boundary,cluster_key)]))[:3]
            if depth < reach:
                for other in grid.neighbours(here):
                    if other in free and other not in seen:
                        seen.add(other)
                        queue.append((other, depth+1, boundary))
        targets=[]
        if candidates:
            ranked=sorted(candidates,key=lambda c:(candidates[c][0],distances[c],
                          (c[0]-cx)**2+(c[1]-cy)**2,c))
            targets=[ranked[0]]
            if master is not None:
                for target in ranked[1:]:
                    if len(targets)>=max_approaches:break
                    if all(math.dist(target,t)*grid.resolution>=.25 for t in targets):
                        targets.append(target)
                    if len(targets)>=max_approaches:break
                for target in ranked:
                    if len(targets)>=max_approaches:break
                    if target not in targets:targets.append(target)
            for target in targets:
                x,y=grid.world(*target);fx,fy=grid.world(*candidates[target][1])
                evidence=('' if master is None else
                          grid.fingerprint(x,y,approach_m+goal_clearance)+
                          master.fingerprint(x,y,approach_m+goal_clearance))
                goals.append(FrontierGoal(x,y,math.atan2(fy-y,fx-x),
                             distances[target]*grid.resolution,evidence,cluster_key,
                             start_evidence,narrow=bool(wide) and target not in wide))
            target_cells.update(targets)
        if not any(target in wide for target in targets):
            unserved.append((cluster,cluster_key))  # only narrow stand-offs, or none
    # Look in from the corridor before going through a narrow door. Only when
    # some target is narrow; otherwise the survey is exactly as before (the
    # TurtleBot's stopping disc fits the 1.2 m doors). Each cluster without a
    # wide stand-off gets the first wide cell its free-space flood meets, facing
    # it. Wide cells are already in goal_safe and distances: ordinary stand-offs
    # under the same stopping-disc and route contract. Keep at most six, at
    # least 0.5 m apart, serving the most frontier cells (nearest first in ties).
    found={}
    if any(g.narrow for g in goals):
        nearest=_nearest_wide(grid,free,wide,math.ceil(6.0/grid.resolution))
        for cluster,cluster_key in unserved:
            reached=[(nearest[cell][0],cell) for cell in cluster if cell in nearest]
            if not reached:continue
            boundary=min(reached)[1];cell=nearest[boundary][1]
            if cell in target_cells or math.dist(position,grid.world(*cell))<=goal_tolerance:
                continue  # already a target, or the robot is already there
            # Face the largest cluster it serves; rank it by all the cells it serves.
            served,size,facing,key=found.get(cell,(0,0,boundary,cluster_key))
            if len(cluster)>size:size,facing,key=len(cluster),boundary,cluster_key
            found[cell]=(served+len(cluster),size,facing,key)
    chosen=[]
    for cell in sorted(found,key=lambda c:(-found[c][0],distances[c],c)):
        if len(chosen)<6 and all(math.dist(cell,other)*grid.resolution>=.5 for other in chosen):
            chosen.append(cell)
    for cell in chosen:
        _served,_size,boundary,cluster_key=found[cell]
        x,y=grid.world(*cell);fx,fy=grid.world(*boundary)
        evidence=('' if master is None else
                  grid.fingerprint(x,y,approach_m+goal_clearance)+
                  master.fingerprint(x,y,approach_m+goal_clearance))
        goals.append(FrontierGoal(x,y,math.atan2(fy-y,fx-x),distances[cell]*grid.resolution,
                                  evidence,cluster_key,start_evidence,look_in=True))
    if not goals and master is not None:
        goals=_subcell_goals(grid,master,position,associations,distances,
            goal_clearance=goal_clearance,route_clearance=route_clearance,
            reach=reach,robot_yaw=robot_yaw,goal_tolerance=goal_tolerance,
            yaw_tolerance=yaw_tolerance,sensing_turn=sensing_turn,approach_m=approach_m,
            start_evidence=start_evidence,max_goals=max_approaches,rejected=rejected)
    return Survey(len(frontier),tuple(sorted(goals,key=lambda g:(g.path_length,g.x,g.y))),
                  True,master is not None,tuple(rejected.items()))


@dataclass(frozen=True)
class Choice:
    status: str
    reason: str
    goal: object = None


class ExplorationPolicy:
    def __init__(self, *, timeout_s=1200.0, settle_s=5.0, max_attempts=3, retry_s=15.0):
        if (any(not math.isfinite(v) or v <= 0 for v in (timeout_s, settle_s, retry_s))
                or type(max_attempts) is not int or max_attempts < 1):
            raise ValueError('invalid exploration budget')
        self.timeout_s, self.settle_s = timeout_s, settle_s
        self.max_attempts, self.retry_s = max_attempts, retry_s
        self.started = None
        self.empty_since = None
        self.empty_revision = None
        self.attempts = {}
        # Coarse bin counts provide service fairness, not a quota shared by
        # different stand-offs. Neither pose nor total work budgets reset when
        # SLAM, TF, obstacle evidence or candidate identities change.
        self.pose_attempts = {}
        self.total_attempts = 0
        self.work_limit = max_attempts*math.ceil(timeout_s/retry_s)
        self.initial_failures = {}
        self.eligible = {}
        self.unsafe_since = None
        self.unsafe_revision = None
        self.deferred = {}
        self.deferred_since = None
        self.blocked_start_since = None
        self.sensed = set()

    def holding(self, goals, skip=None):
        """True while some wide goal is still open, so narrow goals wait.

        A wide goal stays open until its pose or its 0.5 m region reaches
        max_attempts, it is deferred with unchanged evidence or it is sensed; a
        cooldown (at most retry_s) does not release it. So the hold is bounded:
        each wide goal is attempted or runs out of attempts, and evidence churn
        that keeps making new poses in a visited region cannot renew it.
        skip(goal) marks goals the caller cannot try in its current context
        (the preflight negative memo); they hold nothing back.
        """
        return any(not g.narrow and self.pose_attempts.get(g.pose_key,0)<self.max_attempts
                   and self.attempts.get(g.key,0)<self.max_attempts and not self._unchanged(g)
                   and not (g.sensing_evidence and g.sensing_evidence in self.sensed)
                   and not (skip and skip(g)) for g in goals)

    def ranked_goals(self, goals, skip=None):
        """Least-attempted regions first, shortest safe path within ties; while a
        wide goal is open (holding), wide goals come before narrow ones.

        Once no wide goal is open, narrow goals compete on attempts like any
        other, so a wide goal re-created at fresh poses in an exhausted region
        cannot starve them. Evidence churn must not indefinitely starve an
        unvisited region. Counts never exclude distinct poses or renew
        pose/total/preflight budgets.
        """
        hold=self.holding(goals,skip)
        return sorted(goals,key=lambda g:(g.narrow and hold,self.attempts.get(g.key,0),
                                          g.path_length,g.x,g.y))

    def admissible(self, goals, skip=None):
        """ranked_goals(goals), without narrow goals while a wide goal is open."""
        ranked=self.ranked_goals(goals,skip)
        return [g for g in ranked if not g.narrow] if self.holding(goals,skip) else ranked

    def choose(self, view, now, revision):
        if self.started is None:
            self.started = now
        if now-self.started >= self.timeout_s:
            return Choice('TIMEOUT', 'exploration run budget exhausted')
        blocked=getattr(view,'blocked_start','')
        if blocked:
            if self.blocked_start_since is None:self.blocked_start_since=now
            bound=self.retry_s if view.start_valid else 5.
            if now-self.blocked_start_since>=bound:
                return Choice('FAILED',blocked+'; bounded start reassessment exhausted')
            return Choice('WAIT',blocked+'; awaiting changed map/TF or motion evidence')
        self.blocked_start_since=None
        if (not view.start_valid or (self.unsafe_since is not None
                                     and revision == self.unsafe_revision)):
            self.empty_since = None
            if self.unsafe_since is None:
                self.unsafe_since, self.unsafe_revision = now, revision
            # SLAM publishes corrected TF before its next 1 Hz occupancy grid.
            # Hold stationary with no active goal; never infer unknown is free.
            if now-self.unsafe_since >= 5.0:
                return Choice('FAILED', 'map/TF footprint did not reconcile within 5 s')
            return Choice('WAIT', 'waiting for a fresh map with safe robot footprint')
        self.unsafe_since = self.unsafe_revision = None
        if view.frontier_cells == 0:
            if self.empty_since is None:
                self.empty_since, self.empty_revision = now, revision
            if now-self.empty_since >= self.settle_s and revision != self.empty_revision:
                return Choice('COMPLETE', 'no free/unknown boundaries across fresh stable maps')
            return Choice('WAIT', 'confirming stable frontier exhaustion')
        self.empty_since = None
        if self.total_attempts >= self.work_limit:
            return Choice('PARTIAL','finite exploration work budget exhausted with residual frontiers')
        candidates = [g for g in self.admissible(view.goals)
                      if self.pose_attempts.get(g.pose_key, 0) < self.max_attempts and
                      not (g.sensing_evidence and g.sensing_evidence in self.sensed)]
        for goal in candidates:
            if self.can_attempt(goal, now):
                self.attempts[goal.key] = self.attempts.get(goal.key, 0)+1
                self.pose_attempts[goal.pose_key] = self.pose_attempts.get(goal.pose_key, 0)+1
                self.total_attempts += 1
                self.deferred_since=None
                return Choice('GOAL', 'reachable frontier in known free space', goal)
        if view.dual_grid:
            if getattr(view,'held',False):
                # Room goals wait for a corridor goal that is cooling down. That
                # wait must not run down the PARTIAL window below, or the room
                # goals would get one preflight context once the hold ends. The
                # hold is bounded: the corridor goal is tried after its cooldown
                # (at most retry_s) or runs out of attempts, and timeout_s bounds
                # the run.
                self.deferred_since=None
                return Choice('WAIT','corridor goal cooling down; room goals held until it is tried')
            if any(self.deferred.get(g.pose_key)!=g.evidence or (
                    (initial:=self.initial_failures.get(g.pose_key)) and
                    initial[0]==g.evidence and initial[1]!=g.start_evidence)
                    for g in candidates):
                return Choice('WAIT','frontier retry cooldown; rechecking both grids')
            if self.deferred_since is None:self.deferred_since=now
            if now-self.deferred_since<self.retry_s:
                return Choice('WAIT','deferred or blocked approaches; awaiting changed feasibility evidence')
            return Choice('PARTIAL','residual frontiers blocked, unchanged or attempt budgets exhausted')
        if candidates:
            return Choice('WAIT', 'frontier retry cooldown; rechecking live map')
        return Choice('PARTIAL', 'residual frontiers unreachable or attempt budgets exhausted')

    def can_attempt(self, goal, now):
        if goal.sensing_evidence and goal.sensing_evidence in self.sensed:return False
        if self.total_attempts>=self.work_limit or self.pose_attempts.get(goal.pose_key,0)>=self.max_attempts:
            return False
        eligibility=goal.pose_key if goal.evidence else goal.key
        return not self._unchanged(goal) and now>=self.eligible.get(eligibility,0)

    def _unchanged(self, goal):
        """Deferred with the same endpoint evidence, unless only the start changed."""
        unchanged=bool(goal.evidence) and self.deferred.get(goal.pose_key)==goal.evidence
        initial=self.initial_failures.get(goal.pose_key)
        if initial and initial[0]==goal.evidence and initial[1]!=goal.start_evidence:
            unchanged=False
        return unchanged

    def finished(self, goal, succeeded, now, *, defer_unchanged=True):
        if succeeded and goal.sensing_evidence:self.sensed.add(goal.sensing_evidence)
        # Success without new map information must also be bounded.
        self.eligible[goal.pose_key if goal.evidence else goal.key] = now+self.retry_s
        # Missing execution evidence is not a negative endpoint observation.
        # Retry still needs cooldown, finite pose/work budgets and fresh native
        # preflight; geometry failures and successful no-gain visits stay scoped.
        if goal.evidence and (succeeded or defer_unchanged):
            self.deferred[goal.pose_key]=goal.evidence
        if succeeded or self.initial_failures.get(goal.pose_key)!=(goal.evidence,goal.start_evidence):
            self.initial_failures.pop(goal.pose_key,None)

    def reject_initial_connection(self, goal, reason, now):
        if (reason not in ('current footprint clearance',
                'start transition approaches obstacle or is obstructed',
                'start transition distance exhausted',
                'start transition does not establish reserve') or
                not goal.start_evidence):
            return False
        self.initial_failures[goal.pose_key]=(goal.evidence,goal.start_evidence)
        return True


class ExplorationRunner:
    """Use the delivery core's reservation and Nav2Bridge for exploration too."""
    def __init__(self, navigation, clock, run_id, map_session_id, *, goal_timeout_s=90.0,
                 **policy_options):
        from carehome_task_manager.integration import DestinationRegistry
        from task_manager import TaskManager
        if not math.isfinite(goal_timeout_s) or goal_timeout_s <= 0:
            raise ValueError('goal timeout must be positive finite seconds')
        self.navigation, self.clock = navigation, clock
        self.destinations = DestinationRegistry(map_session_id, 'map', {})
        self.manager = TaskManager(navigation, self.destinations, clock=clock, run_id=run_id)
        self.manager.set_readiness(True, 'exploration/'+map_session_id)
        self.policy = ExplorationPolicy(**policy_options)
        self.goal_timeout_s = goal_timeout_s
        self.current = None
        self.started_at = None
        self.count = 0
        self.outcome = ''
        self.reason = ''
        self.stopped = False
        self.last_choice = None
        self.goal_stamp = None
        self.evidence_interrupted = False

    def admission_rejected(self, details):
        """Correlate current failures; transient evidence does not poison geometry."""
        if (self.current is None or self.goal_stamp is None or not isinstance(details,dict)
                or type(details.get('accepted')) is not bool):return False
        try:
            if (details.get('role')!='planning' or
                    not math.isfinite(float(details['goal_stamp'])) or
                    abs(float(details['goal_stamp'])-self.goal_stamp)>1e-6 or
                    not all(math.isfinite(v) for v in details['requested_goal']) or
                    math.dist(details['requested_goal'],
                              (self.current[1].x,self.current[1].y))>1e-6):return False
            reason=details.get('reason','')
            self.evidence_interrupted=(details['accepted'] is False and
                isinstance(reason,str) and reason.startswith('EVIDENCE_UNAVAILABLE:'))
            # False means no initial-endpoint deferral event. Keep the slot
            # until its matching terminal; a later real geometry failure wins.
            if details['accepted'] or self.evidence_interrupted:return False
            if details.get('initial_admission') is not True:return False
            return self.policy.reject_initial_connection(self.current[1],details['reason'],self.clock())
        except (KeyError,TypeError,ValueError):return False

    @property
    def quiescent(self):
        return self.manager.active is None

    @property
    def needs_survey(self):
        return not self.stopped and self.quiescent

    def stop(self):
        if not self.stopped:
            self.stopped = True
            self.manager.set_readiness(False)

    def finish_readiness(self, decision):
        # Readiness is not timeout recovery and cannot discard an active slot.
        if (not decision.ready or self.stopped or not self.quiescent or
                self.started_at is None or
                self.clock()-self.started_at >= self.policy.timeout_s):
            return False
        self.outcome,self.reason=decision.outcome,decision.reason
        self.last_choice=Choice(decision.outcome,decision.reason)
        self.stop()
        return True

    def reconcile(self):
        """Record the goal that has just ended, if there is one.

        tick() does the same, but the mission node calls tick() only after its
        frontier survey and candidate preflight. It calls reconcile() before
        them, so they already see the ended goal's cooldown and deferral and do
        not plan that same goal again straight away.

        Returns True when it recorded a goal. Each goal is recorded only once,
        so calling reconcile() again, or tick() afterwards, is safe.
        """
        if self.current is None or self.stopped or not self.quiescent:
            return False
        now = self.clock()
        if (self.started_at is not None and now-self.started_at >= self.policy.timeout_s
                and not self.outcome):
            # tick() ends the run with TIMEOUT before it records the goal.
            # Leave this case to tick() so the result stays exactly the same.
            return False
        self._record_finished(now)
        return True

    def _record_finished(self, now):
        """Tell the policy how the ended goal went. The slot must be quiescent."""
        from task_manager import RequestState
        request_id, goal, _sent_at = self.current
        terminal = self.manager.state_of(request_id)
        succeeded = terminal == RequestState.DELIVERED
        self.policy.finished(goal, succeeded, now, defer_unchanged=not (
            self.evidence_interrupted and terminal == RequestState.FAILED))
        self.evidence_interrupted = False
        self.current = None

    def tick(self, view, revision):
        from carehome_task_manager.integration import Destination
        from task_manager import DeliveryRequest, PathCost, CostStatus, RequestState
        now = self.clock()
        if self.started_at is None:
            self.started_at = now
        if now-self.started_at >= self.policy.timeout_s and not self.outcome:
            self.outcome, self.reason = 'TIMEOUT', 'exploration run budget exhausted'
            self.stop()
        if self.stopped:
            return
        if self.current is not None:
            request_id, _goal, sent_at = self.current
            if not self.quiescent:
                if (now-sent_at >= self.goal_timeout_s
                        and self.manager.state_of(request_id) != RequestState.CANCELLING):
                    self.manager.cancel(request_id)
                return
            # Same terminal handling as reconcile(), for callers that skip it.
            self._record_finished(now)
        if not self.navigation.available:
            return
        if view is None:
            return # waiting for a complete current selection costmap; budgets still run
        choice = self.policy.choose(view, now, revision)
        self.last_choice=choice
        self.reason = choice.reason
        if choice.status == 'GOAL' and self.navigation.available:
            self.count += 1
            request_id = 'exploration-frontier-%d' % self.count
            goal = choice.goal
            self.destinations.poses[request_id] = Destination(goal.x, goal.y, goal.yaw,
                                                            PathCost(CostStatus.UNKNOWN))
            self.manager.add(DeliveryRequest(request_id, request_id, 1, now))
            self.current = (request_id, goal, now)
            self.manager.dispatch()
        elif choice.status not in ('GOAL', 'WAIT'):
            self.outcome = choice.status
            self.stop()
