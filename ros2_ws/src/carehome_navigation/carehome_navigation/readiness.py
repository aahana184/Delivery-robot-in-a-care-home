"""Operational delivery readiness, separate from full frontier exhaustion.

Project design revision: observed required destinations may be served while
useful exploration remains. Unknown occupancy stays blocked and is inventoried;
no coverage-complete or insignificant-residual claim follows from readiness.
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
    """Historical offline possibility test; not an operational readiness barrier.

    This hypothetical grid NEVER routes navigation.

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
        return 'READY_FOR_DELIVERY_WITH_RESIDUALS' if self.ready else ''


class ResidualReadiness:
    """Current evidence/routes certificate for the fresh-SLAM mission launch.

    The launcher supplies autonomous mapping from no saved map/state; the adapter
    validates semantic labels against its current session and exact scan-time TF.
    This policy neither detects room semantics nor asserts exhaustive coverage.
    """
    def __init__(self, *, clearance=.22, tolerance=.2,
                 required_rooms=('room_1','room_2','room_3')):
        if not math.isfinite(clearance) or clearance<=0:
            raise ValueError('clearance must be positive finite')
        if not math.isfinite(tolerance) or tolerance<0:
            raise ValueError('invalid stopping tolerance')
        self.clearance,self.tolerance=clearance,tolerance
        self.required_rooms=tuple(required_rooms)
        if not self.required_rooms:raise ValueError('required destinations missing')
        self.observed_at=None

    def observe(self, now, grid, position, correction, *, healthy, scan_fresh):
        # healthy includes the adapter's CURRENT scan-time TF coherence. No
        # cumulative-correction window, raster-phase window or floor flood here.
        if (not healthy or not scan_fresh or
                not all(math.isfinite(v) for v in (now,*position,*correction)) or
                (self.observed_at is not None and now<self.observed_at)):
            self.observed_at=None
            return
        self.observed_at=now

    def assess(self, grid, master, position, labels, now, *, labels_valid=True):
        details={'readiness_policy':'observed_destinations_v1',
                 'readiness_scope':'required_observed_destinations',
                 'coverage_complete':False,'unknown_space_traversable':False,
                 'required_destinations':list(self.required_rooms)}
        def reject(reason):return ReadinessDecision(False,reason,details)
        if not labels_valid or not set(self.required_rooms).issubset(labels):
            return reject('required same-session manual room labels not valid')
        if (self.observed_at is None or not math.isfinite(now) or
                not 0<=now-self.observed_at<=5.):
            return reject('current fresh coherent mapping/sensor evidence unavailable')
        details['mapping_evidence_age_s']=now-self.observed_at
        routes,reason=operational_routes(grid,master,position,labels,self.clearance,self.tolerance)
        if not routes:return reject('required route invalid: '+reason)
        # Inventory is disclosure, not an exhaustive-information veto. Even an
        # extent-connected unknown component may remain useful and unresolved.
        details.update(residual_information(grid))
        details['useful_exploration_may_remain']=bool(details['residual_frontier_cells'])
        return ReadinessDecision(True,'observed destinations have current known-free routes; '
                                 'remaining exploration is explicitly unresolved',details)
