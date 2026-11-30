"""Conservative operational readiness, separate from full frontier exhaustion.

Unknown occupancy is never modified. Frontier-adjacent unknown component area is
an upper bound on potentially useful sensing information, not predicted gain.
Large/unbounded ambiguous regions fail closed, even with exhausted retries.
"""
from collections import deque
from dataclasses import dataclass
import math
from .exploration import Grid


def connected(grid, cells, start):
    result = {start} if start in cells else set()
    queue = deque(result)
    while queue:
        for cell in grid.neighbours(queue.popleft()):
            if cell in cells and cell not in result:
                result.add(cell)
                queue.append(cell)
    return result


def operational_routes(grid, master, position, labels, clearance, tolerance):
    """Current dual-grid geometric route proof, not a Nav2 action result.

    The extra half cell step bounds the entire swept disk between four-connected
    cell centres. Endpoint disks use the unchanged clearance + stop tolerance.
    Nav2's actual returned path is still independently validated at execution.
    """
    if master is None or not labels:
        return False, 'required labels or current master grid missing'
    for name, pose in labels.items():
        if not (grid.clear(*pose[:2],clearance+tolerance) and
                master.clear(*pose[:2],clearance+tolerance)):
            return False, name+' destination stopping disk not observed/clear in both grids'
    radius = clearance+grid.resolution/2
    safe = grid.cells_clear_in(master,radius,grid.eroded_cells(radius))
    start = grid.cell(*position)
    reachable = connected(grid,safe,start)
    # The actual robot need not be cell-centred. Cover its connection to the
    # first centre with the half-diagonal displacement bound as well.
    centre=grid.world(*start)
    connection_radius=clearance+grid.resolution/math.sqrt(2)
    if (not reachable or not grid.clear(*position,clearance) or
            not master.clear(*position,clearance) or
            not grid.clear(*centre,connection_radius) or
            not master.clear(*centre,connection_radius)):
        return False, 'current footprint has no conservative dual-grid route'
    for name, pose in labels.items():
        if grid.cell(*pose[:2]) not in reachable:
            return False, name+' has no current dual-grid route'
    return True, ''


def residual_information(grid):
    """Bound ALL residuals, including unreachable/deferred/unattempted ones.

    No retry counts, semantic furniture assumptions, obstacle age or map-growth
    metric may remove an unknown component from this assessment. A small opening
    into a large unknown room therefore remains potentially useful information.
    Fully enclosed unknown with no free/unknown boundary remains explicitly in
    the unknown inventory; it is not claimed explored or occupied.
    """
    free = {(x,y) for y in range(grid.height) for x in range(grid.width) if grid.free(x,y)}
    unknown = {(x,y) for y in range(grid.height) for x in range(grid.width)
               if grid.data[y*grid.width+x] < 0}
    frontier = set()
    seeds = set()
    unbounded = False
    for cell in free:
        for other in grid.neighbours(cell):
            x,y = other
            if not (0<=x<grid.width and 0<=y<grid.height):
                frontier.add(cell)
                unbounded = True
            elif other in unknown:
                frontier.add(cell)
                seeds.add(other)
    relevant = set()
    components = []
    while seeds:
        part = connected(grid,unknown,seeds.pop())
        relevant.update(part)
        seeds.difference_update(part)
        edge = any(x in (0,grid.width-1) or y in (0,grid.height-1) for x,y in part)
        unbounded |= edge
        components.append({'cells':len(part),'area_m2':len(part)*grid.resolution**2,
                           'touches_extent':edge})
    return {'residual_frontier_cells':len(frontier),
            'residual_unknown_m2':len(unknown)*grid.resolution**2,
            'frontier_information_upper_bound_m2':len(relevant)*grid.resolution**2,
            'information_unbounded':unbounded,'unknown_frontier_components':components}


def possible_new_connectivity(grid, position, clearance):
    """Possibility test ONLY. This hypothetical grid NEVER routes navigation.

    A single unknown door cell may unlock a whole already observed area, so
    immediate unknown area is not a bound on useful operational information.
    Erase unknown ONLY in a private optimistic counterfactual to reject readiness
    if resolving it could join disconnected known-safe space. Occupied evidence
    stays blocked and the real occupancy grid remains byte-for-byte unchanged.
    """
    safe=grid.eroded_cells(clearance)
    start=grid.cell(*position)
    current=connected(grid,safe,start)
    hypothetical=Grid(grid.width,grid.height,grid.resolution,
                      tuple(0 if v<0 else v for v in grid.data),grid.origin)
    possible=connected(hypothetical,hypothetical.eroded_cells(clearance),start)
    return len((possible & safe)-current)


@dataclass(frozen=True)
class ReadinessDecision:
    ready: bool
    reason: str
    details: dict

    @property
    def outcome(self):
        return 'MISSION_READY_WITH_RESIDUALS' if self.ready else ''


class ResidualReadiness:
    def __init__(self, *, window_s=60., growth_m2=.05, information_m2=.05,
                 correction_m=.1, correction_rad=.05, clearance=.22, tolerance=.2):
        if any(not math.isfinite(v) or v<=0 for v in
               (window_s,growth_m2,information_m2,correction_m,correction_rad,clearance)):
            raise ValueError('readiness windows and thresholds must be positive finite values')
        if not math.isfinite(tolerance) or tolerance<0:
            raise ValueError('invalid stopping tolerance')
        self.window_s,self.growth_m2,self.information_m2=window_s,growth_m2,information_m2
        self.correction_m,self.correction_rad=correction_m,correction_rad
        self.clearance,self.tolerance=clearance,tolerance
        self.history=[]
        self.stops=[]
        self.geometry=None

    def navigation_stop(self, now, position):
        if all(math.isfinite(v) for v in (now,*position)):
            self.stops.append((now,tuple(position)))

    def localisation_stable(self, correction):
        """Correction is the integrated scan-time innovation, not raw map->odom."""
        if not self.history or correction is None or not all(math.isfinite(v) for v in correction):
            return False
        ref=self.history[0][2]
        return (math.dist(correction[:2],ref[:2])<=self.correction_m and
                abs(correction[2]-ref[2])<=self.correction_rad)

    def observe(self, now, grid, position, correction, *, healthy, scan_fresh):
        if (not healthy or not scan_fresh or
                not all(math.isfinite(v) for v in (now,*position,*correction))):
            self.history.clear()
            self.stops.clear()
            return
        # World cell centres survive integer-cell grid resize/crop. A change of
        # resolution/orientation/phase invalidates this comparison window.
        r=float(format(grid.resolution,'.7g'))
        geometry=(r,round(grid.origin[2],6),*(round(v/r%1,4) for v in grid.origin[:2]))
        if self.history:
            ref=self.history[0][2]
            unstable=(math.dist(correction[:2],ref[:2])>self.correction_m or
                      abs(correction[2]-ref[2])>self.correction_rad)
            if geometry!=self.geometry or now<self.history[-1][0] or unstable:
                self.history.clear()
        self.geometry=geometry
        if self.history and now-self.history[-1][0]<5.:
            return
        safe=grid.eroded_cells(self.clearance)
        cells=connected(grid,safe,grid.cell(*position))
        free={tuple(round(v/r,4) for v in grid.world(*c)) for c in cells}
        self.history.append((now,free,tuple(correction)))
        # Keep a sample at/before the beginning of the complete window.
        while len(self.history)>1 and self.history[1][0]<=now-self.window_s:
            self.history.pop(0)
        self.stops=[s for s in self.stops if s[0]>=now-self.window_s]

    def assess(self, grid, master, position, labels, now, *, labels_valid=True):
        details={'window_s':self.window_s,'growth_limit_m2':self.growth_m2,
                 'information_limit_m2':self.information_m2}
        def reject(reason):return ReadinessDecision(False,reason,details)
        if not labels_valid or not labels:
            return reject('required same-session manual room labels not valid')
        routes,reason=operational_routes(grid,master,position,labels,self.clearance,self.tolerance)
        if not routes:return reject('required route invalid: '+reason)
        if (len(self.history)<3 or now-self.history[-1][0]>5. or
                self.history[-1][0]-self.history[0][0]<self.window_s):
            return reject('waiting for complete fresh stable mapping/sensor window')
        recent=[p for t,p in self.stops if now-self.window_s<=t<=now]
        if not any(math.dist(a,b)>=.25 for a in recent for b in recent):
            return reject('no recent successful navigation to distinct sensing positions; possible stall')
        persistent=set.intersection(*(h[1] for h in self.history[-3:]))
        growth=len(persistent-self.history[0][1])*grid.resolution**2
        # Also bound all newly connected free cells seen during the window;
        # net area subtraction alone can conceal gains offset by map corrections.
        union=set.union(*(h[1] for h in self.history))
        union_growth=len(union-self.history[0][1])*grid.resolution**2
        details.update(persistent_connected_free_growth_m2=growth,
                       observed_connected_free_growth_upper_bound_m2=union_growth,
                       successful_sensing_stops=len(recent))
        if growth>=self.growth_m2 or union_growth>=self.growth_m2:
            return reject('mapping still produces potentially useful connected free space')
        details.update(residual_information(grid))
        new_connections=possible_new_connectivity(grid,position,self.clearance)
        details['possible_new_connected_known_safe_cells']=new_connections
        if new_connections:
            return reject('resolving residual unknown may expose useful new route connectivity')
        if (details['information_unbounded'] or
                details['frontier_information_upper_bound_m2']>=self.information_m2):
            return reject('residual sensing information potential unresolved; attempts do not remove it')
        if not details['residual_frontier_cells']:
            return reject('no residual frontier; retain the existing COMPLETE decision')
        return ReadinessDecision(True,'operational routes observed; stable sensing plateau; '
                                 'bounded residual information remains explicitly unknown',details)
