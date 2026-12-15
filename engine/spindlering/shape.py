"""Prismatic volume of the split ring. Both tooling holes run through the full thickness."""
from .curve import *
from convexprofile import area,partition
from functools import lru_cache
def annulus(c,sign,first,last,k):
    # Keep the inner polygon tangent to the specified free bore.
    n=k;delta=(last-first)/n
    v=np.linspace(first,last,n+1)
    dirs=unit(v)*[1.,sign]
    inside=dirs*(c.radius/math.cos(delta*.5))
    outside=dirs*(c.radius+c.width(v))[:,None]
    return inside,outside
def split(p,h):
    pts=np.array(p)
    lo=[];hi=[]
    for a,b in zip(pts,np.roll(pts,-1,axis=0)):
        if a[1]<=h:lo.append(a)
        if a[1]>=h:hi.append(a)
        if (a[1]-h)*(b[1]-h)<0:
            t=a+(b-a)*((h-a[1])/(b[1]-a[1]));t[1]=h
            lo.append(t);hi.append(t)
    return lo,hi
def inset(half,c,down,nh=24):
    # Split at the two intersections of the horizontal diameter with the outer boundary.
    x,y=c.eye
    v=next(i for i,o in enumerate(half) if abs(o[1]-y)<1.e-9 and abs(half[i-1][1]-y)<1.e-9)
    h=half[v:]+half[:v]
    t=(np.arange(nh//2)+.5)*(math.tau/nh)
    ring=unit(t)*(c.bore/math.cos(math.pi/nh))*[1.,-1. if down else 1.]+[x,y]
    ar=list(ring) if h[-1][0]>x else list(reversed(ring))
    assert (h[0][0]-x)*(h[-1][0]-x)<-1.06
    return [list(q)for q in partition(h+[[x+math.copysign(c.bore,h[-1][0]-x),y]]+ar+[[x+math.copysign(c.bore,h[0][0]-x),y]])]
def lobe(c,a,k):
    sa=math.radians
    bend=sa(150.)
    left=max(.001,bend-a)
    n=max(2,round(k*(c.edge-a)/c.pitch))
    edge=np.linspace(a,c.edge,n+1);inner=unit(edge)*c.radius/math.cos((c.edge-a)/n/2.)
    base=unit(a)*(c.radius+c.width(a))
    # The lug height and eye are defined separately from the azimuth chosen for the hinge.
    outer=[base]
    if a<bend-1.e-6:outer.append(unit(bend)*(c.radius+c.width(bend)))
    r=c.radius+c.outer
    # Smooth outer radius into the flared lug. No notch is cut into the inner bearing surface.
    start=max(a,bend)
    t=np.linspace(start,c.edge,10)[1:-1]
    f=(t-start)/(c.edge-start)
    W=c.width(start)+(c.outer-c.width(start))*(np.clip((f-.01)/.616,0,1)**2*(3.-2.*np.clip((f-.01)/.616,0,1)))
    outer.extend(unit(t)*(c.radius+W)[:,None])
    outer.append(np.array([-math.sqrt(r*r-(c.split*.5)**2),c.split*.5]))
    poly=[*inner,*reversed(outer)]
    lo,hi=split(poly,c.lug_y)
    return inset(lo,c,True)+inset(hi,c,False)
@lru_cache(None)
def panels(c,i):
    c.validate();a,b=c.segment(i)
    if i==c.n:return tuple(map(tuple,lobe(c,a,c.facets)))
    if not i:a=-b
    inner,outer=annulus(c,1.,a,b,c.facets)
    return tuple(tuple(tuple(q)for q in [inner[j],inner[j+1],outer[j+1],outer[j]])for j in range(c.facets))
def parts(c,i,side=1):
    return [np.array(poly)*[1.,side]for poly in panels(c,i)]
def mass(c,polys):
    # Exact area, centroid and inertia of extruded convex parts, 7850 kg/m3.
    result=np.zeros(6)
    for p in polys:
        u,v=p[:,0],p[:,1]
        X,Y=np.roll(u,-1),np.roll(v,-1)
        A=u*Y-v*X
        if A.sum()<0:A=-A
        result+=np.array([A.sum()/2.,(A*(u+X)).sum()/6.,(A*(v+Y)).sum()/6.,
            (A*(u*u+u*X+X*X)).sum()/12.,(A*(v*v+v*Y+Y*Y)).sum()/12.,
            (A*(2.*u*v+u*Y+X*v+2.*X*Y)).sum()/24.])
    H,i,j,l,m,k=result
    assert H>0.
    x=i/H;y=j/H;u=l/H-x*x;v=m/H-y*y;w=k/H-x*y
    M=H*c.t*7.85e-6
    I=M*1.e-6*np.array([v+c.t*c.t/12.,u+c.t*c.t/12.,u+v,-w,0.,0.])
    assert (I[:3]>0).all()
    return M,[x,y,0.],I
if __name__=='__main__':
    for n in (4,5,6,8,10,12,16,24):
        c=Band(n=n)
        metrics=[mass(c,parts(c,i))for i in range(n+1)]
        print(n,len(parts(c,n)),1000.*(2*sum(m[0]for m in metrics)-metrics[0][0]),metrics[-1][:2],flush=True)
