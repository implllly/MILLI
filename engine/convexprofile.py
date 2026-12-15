"""Convex partition of a simple 2D polygon for thin extruded mechanical features.
Ear clipping followed by deterministic area-preserving merges. Coordinates are in mm.
"""
from collections import Counter
from functools import lru_cache
EPS=1.e-10
def orient(a,b,c):return (b[0]-a[0])*(c[1]-a[1])-(c[0]-a[0])*(b[1]-a[1])
def edges(p):return zip(p,p[1:]+p[:1])
def area(p):return .5*sum(a[0]*b[1]-a[1]*b[0]for a,b in edges(p))
def inside(a,b,c,x):
    return min(orient(a,b,x),orient(b,c,x),orient(c,a,x))>=-EPS
def split_ears(p):
    while len(p)>3:
        best=-1;quality=0.
        for i,b in enumerate(p):
            a,c=p[i-1],p[(i+1)%len(p)]
            det=orient(a,b,c)
            if det<=EPS:continue
            d=det/sum((u[0]-v[0])**2+(u[1]-v[1])**2 for u,v in edges([a,b,c]))
            if d<=quality or any(inside(a,b,c,v)for v in p if v not in (a,b,c)):continue
            best=i;quality=d
        if best<0:raise ValueError('self intersection or degenerate profile')
        yield (p[best-1],p[best],p[(best+1)%len(p)])
        p=p[:best]+p[best+1:]
    yield p
def stitch(a,b):
    for i,(x,y)in enumerate(edges(a)):
        if y not in b:continue
        j=b.index(y)
        if b[(j+1)%len(b)]!=x:continue
        # Gluing two regions with a common edge keeps all other boundary edges.
        merged=(a[i+1:]+a[:i])+(b[j+1:]+b[:j])
        if len(set(merged))!=len(merged):continue
        if all(orient(merged[k-1],u,v)>=-EPS for k,(u,v)in enumerate(edges(merged))):
            return merged
@lru_cache(None)
def _partition(p):
    if len(p)<3 or len(set(p))!=len(p)or abs(area(p))<=EPS:raise ValueError('empty profile')
    if area(p)<0.:p=p[::-1]
    faces=list(split_ears(p))
    while True:
        best=None;weight=-1.
        for i,f in enumerate(faces):
            for j in range(i+1,len(faces)):
                other=faces[j]
                if len(set(f).intersection(other))!=2:continue
                z=stitch(f,other)
                if not z:continue
                u,v=sorted(set(f).intersection(other))
                value=(u[0]-v[0])**2+(u[1]-v[1])**2
                if value>weight:best=(i,j,z);weight=value
        if best is None:break
        i,j,z=best;faces[i]=z;faces.pop(j)
    assert abs(sum(area(f)for f in faces)-area(p))<1.e-7
    assert all(area(f)>EPS for f in faces)
    counts=Counter(e for f in faces for e in edges(f))
    for e in edges(p):
        assert counts[e]==1,e
        del counts[e]
    assert all(n==1 and counts[v,u]==1 for (u,v),n in counts.items())
    assert all(min(orient(a,b,c)for a,b in edges(f)for c in f)>-EPS for f in faces)
    return tuple(faces)
def partition(outline):return _partition(tuple(tuple(t)for t in outline))
