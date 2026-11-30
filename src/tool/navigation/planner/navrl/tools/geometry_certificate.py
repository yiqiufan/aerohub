"""Independent distance oracle for a point moving over a fixed two-second interval.

``distance(position, velocity, box)`` returns the minimum Euclidean distance to
an axis-aligned box [xmin, ymin, zmin, xmax, ymax, zmax]. Subtract the physical
radius only at the caller. This checks ideal constant velocity, not actual
vehicle dynamics, unknown space or source-map identity. Inputs must already be
finite, in one frame and paired to the exact immutable map epoch.
"""
import math
def distance(p,v,b):
    times={0.,2.}
    for i in range(3):
        if v[i]:
            for x in [b[i],b[i+3]]:
                t=(x-p[i])/v[i]
                if 0<t<2:times.add(t)
    ts=sorted(times)
    def square(t):return sum(max(b[i]-p[i]-v[i]*t,p[i]+v[i]*t-b[i+3],0.)**2 for i in range(3))
    candidates=list(ts)
    for low,high in zip(ts,ts[1:]):
        mid=(low+high)/2;aa=bb=0.
        for i in range(3):
            x=p[i]+v[i]*mid
            edge=b[i] if x<b[i] else b[i+3] if x>b[i+3] else None
            if edge is not None:aa+=v[i]**2;bb+=v[i]*(p[i]-edge)
        if aa:candidates.append(max(low,min(high,-bb/aa)))
    return math.sqrt(min(square(t) for t in candidates))
