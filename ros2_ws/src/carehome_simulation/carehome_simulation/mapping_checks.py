"""Verification of sensor clearance and sensor-built occupancy grids; no world input."""
import math


def occupancy_stats(data, width, height, resolution):
    if (width <= 0 or height <= 0 or len(data) != width*height
            or not math.isfinite(resolution) or resolution <= 0
            or any(value < -1 or value > 100 for value in data)):
        raise ValueError('invalid occupancy grid')
    known = sum(value >= 0 for value in data)
    return {'known_cells':known, 'occupied_cells':sum(value >= 65 for value in data),
            'free_cells':sum(0 <= value <= 25 for value in data),
            'known_area_m2':known*resolution*resolution,
            'width':width, 'height':height, 'resolution_m':resolution}


def scan_clearance(ranges, angle_min, increment, range_min, range_max, *, turning=False):
    if (len(ranges) < 180 or not all(math.isfinite(x) for x in
            (angle_min, increment, range_min, range_max)) or increment <= 0
            or not 0 < range_min < range_max):
        raise ValueError('missing or invalid LiDAR geometry')
    selected=[]
    for i,value in enumerate(ranges):
        angle=angle_min+i*increment
        if not turning and abs(math.atan2(math.sin(angle),math.cos(angle))) > .5:
            continue
        if math.isnan(value) or value < range_min:
            raise ValueError('blind or below-minimum LiDAR return')
        selected.append(min(value,range_max))
    if len(selected)<10:
        raise ValueError('insufficient LiDAR coverage for motion')
    return min(selected)


def alignment_score(data, width, height, resolution, origin_x, origin_y, points, *, tolerance_cells=3):
    if not points:
        raise ValueError('no scan endpoints to compare')
    matches=0
    for x,y in points:
        col=math.floor((x-origin_x)/resolution)
        row=math.floor((y-origin_y)/resolution)
        def nearby_occupied(dx,dy):
            c,r=col+dx,row+dy
            if not (0 <= c < width and 0 <= r < height) or data[r*width+c]<65:
                return False
            left,bottom=origin_x+c*resolution,origin_y+r*resolution
            gap_x=max(left-x,0,x-left-resolution)
            gap_y=max(bottom-y,0,y-bottom-resolution)
            return gap_x*gap_x+gap_y*gap_y <= (tolerance_cells*resolution)**2
        matches+=any(nearby_occupied(dx,dy)
                     for dx in range(-tolerance_cells,tolerance_cells+1)
                     for dy in range(-tolerance_cells,tolerance_cells+1))
    return matches/len(points)


def tf_owners(records, publisher_by_gid, expected):
    observed={}
    for record in records:
        edge=(record['parent'],record['child'])
        observed.setdefault(edge,set()).add(record['gid'])
    parents={}
    for (parent,child),providers in observed.items():
        if len(providers)!=1:
            raise ValueError('duplicate TF publisher for '+repr((parent,child)))
        parents.setdefault(child,set()).add(parent)
    if any(len(values)!=1 for values in parents.values()):
        raise ValueError('conflicting parents in TF tree')
    result={}
    for edge,owner in expected.items():
        providers=observed.get(edge,set())
        if len(providers)!=1 or publisher_by_gid.get(next(iter(providers),''))!=owner:
            raise ValueError('missing, duplicate or incorrect TF publisher for '+repr(edge))
        result[' -> '.join(edge)]=owner
    return result
