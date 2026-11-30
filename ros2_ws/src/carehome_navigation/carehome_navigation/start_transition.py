"""Short straight connections into the reserve-eroded graph; no map edits."""
import math


def _local(grid,p):
    dx,dy=p[0]-grid.origin[0],p[1]-grid.origin[1]
    c,s=math.cos(grid.origin[2]),math.sin(grid.origin[2])
    return c*dx+s*dy,-s*dx+c*dy


def _rectangle_distance(a,b,x,y,r):
    vx,vy=b[0]-a[0],b[1]-a[1];low,high=0.,1.
    for p,v,edge in ((a[0],vx,x),(a[1],vy,y)):
        if abs(v)<1e-15:
            if not edge<=p<=edge+r:break
        else:
            t0,t1=sorted(((edge-p)/v,(edge+r-p)/v))
            low,high=max(low,t0),min(high,t1)
            if low>high:break
    else:return 0.
    def point_rect(p):
        return max(x-p[0],0,p[0]-x-r)**2+max(y-p[1],0,p[1]-y-r)**2
    best=min(point_rect(a),point_rect(b));n=vx*vx+vy*vy
    for cx,cy in ((x,y),(x+r,y),(x,y+r),(x+r,y+r)):
        f=max(0.,min(1.,((cx-a[0])*vx+(cy-a[1])*vy)/n)) if n else 0.
        best=min(best,(cx-a[0]-f*vx)**2+(cy-a[1]-f*vy)**2)
    return best


def _dominates(a,b,witness,other,r):
    """Continuous piecewise-quadratic distance comparison, not sampling."""
    v=(b[0]-a[0],b[1]-a[1]);cuts=[0.,1.]
    for cell in (witness,other):
        for axis in (0,1):
            if v[axis]:
                cuts.extend(t for edge in (cell[axis],cell[axis]+r)
                            if 0<(t:=(edge-a[axis])/v[axis])<1)
    cuts.sort()
    def coefficients(cell,t):
        q=[0.,0.,0.]
        for axis in (0,1):
            p,d,edge=a[axis],v[axis],cell[axis];z=p+t*d
            if edge<=z<=edge+r:continue
            offset=p-(edge if z<edge else edge+r)
            q[0]+=d*d;q[1]+=2*d*offset;q[2]+=offset*offset
        return q
    for lo,hi in zip(cuts,cuts[1:]):
        if lo==hi:continue
        good,bad=coefficients(witness,(lo+hi)/2),coefficients(other,(lo+hi)/2)
        A,B,C=(y-x for x,y in zip(good,bad))
        value=lambda t:(A*t+B)*t+C
        minimum=min(value(lo),value(hi))
        if A>0 and lo<(t:=-B/(2*A))<hi:minimum=min(minimum,value(t))
        roundoff=32*math.ulp(1.)*max(1.,abs(A)+abs(B)+abs(C))
        if minimum < -roundoff:return False
    return True


def transition_segment(grid,a,b,execution,reserve):
    """Exact swept disk plus convex-rectangle monotonicity certificate.

    An already reserved grid must retain that reserve. Otherwise the blocked
    union's distance must not fall: an approached rectangle requires proof of
    a continuously closer, non-approached witness.
    This is a sufficient conservative test; unknown and map exterior are blocked.
    """
    if (not all(math.isfinite(v) for v in (*a,*b,execution,reserve)) or
            execution<=0 or reserve<execution or not grid.clear(*a,execution)):
        return False
    full=grid.clear(*a,reserve)
    a,b=_local(grid,a),_local(grid,b);r=grid.resolution
    roundoff=16*math.ulp(max(1.,*(abs(v) for v in (*a,*b))))
    stationary=math.dist(a,b)<=roundoff
    def certify(a,b):
        increasing,approaching=[],[]
        for y in range(math.floor((min(a[1],b[1])-reserve)/r),math.floor((max(a[1],b[1])+reserve)/r)+1):
            for x in range(math.floor((min(a[0],b[0])-reserve)/r),math.floor((max(a[0],b[0])+reserve)/r)+1):
                if grid.free(x,y):continue
                d=_rectangle_distance(a,b,x*r,y*r,r)
                if d<=execution*execution:return False
                if d<=reserve*reserve:
                    if full:return False
                    ax=a[0]-min(max(a[0],x*r),(x+1)*r)
                    ay=a[1]-min(max(a[1],y*r),(y+1)*r)
                    (approaching if not stationary and ax*(b[0]-a[0])+ay*(b[1]-a[1])<0
                     else increasing).append((x*r,y*r))
        return all(any(_dominates(a,b,witness,cell,r) for witness in increasing) for cell in approaching)
    if certify(a,b):return True
    cuts=[0.,1.];v=(b[0]-a[0],b[1]-a[1])
    for axis in (0,1):
        if not v[axis]:continue
        for k in range(math.floor(min(a[axis],b[axis])/r)+1,math.floor(max(a[axis],b[axis])/r)+1):
            t=(k*r-a[axis])/v[axis]
            if 0<t<1:cuts.append(t)
    cuts.sort()
    return all(certify((a[0]+lo*v[0],a[1]+lo*v[1]),(a[0]+hi*v[0],a[1]+hi*v[1]))
               for lo,hi in zip(cuts,cuts[1:]) if hi>lo)



def transition_seeds(grid,master,position,safe,execution,reserve,limit):
    if not math.isfinite(limit) or limit<=0:raise ValueError('invalid start-transition distance')
    grids=(grid,) if master is None else (grid,master)
    if not all(g.clear(*position,execution) for g in grids):return {}
    seeds={}
    for cell in sorted(safe):
        target=grid.world(*cell);distance=math.dist(position,target)
        if distance<=limit and all(transition_segment(g,position,target,execution,reserve) for g in grids):
            seeds[cell]=distance/grid.resolution
    return seeds
