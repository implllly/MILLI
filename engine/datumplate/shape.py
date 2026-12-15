"""Drawing-derived pin envelopes and complete watertight stock partition.
All construction in millimetres. Vertices are transformed only once when compiled by MuJoCo.
"""
from .layout import *
from functools import lru_cache
def outline(c):
    x=.5*c.pitch;l=.5*c.lug;w=c.waist*.5;b=c.outer*.5;v=c.chamfer
    pos=[[-x-l,-b+v],[-x-l+v,-b],[-x+l-v,-b],[-x+l,-b+v],[-x+l,-w],
         [x-l,-w],[x-l,-b+v],[x-l+v,-b],[x+l-v,-b],[x+l,-b+v]]
    return np.array(pos+[[u,-y]for u,y in reversed(pos)])
def area_moments(p):
    # Area, first moments and quadratic moments of a CCW polygon.
    x,y=p.T;a,b=np.roll(p,-1,axis=0).T
    z=x*b-y*a
    return np.array([.5*z.sum(),np.sum(z*(x+a))/6.,np.sum(z*(y+b))/6.,
        np.sum(z*(x*x+x*a+a*a))/12.,np.sum(z*(y*y+y*b+b*b))/12.,
        np.sum(z*(2*x*y+x*b+y*a+2*a*b))/24.])
def inertia_plate(c):
    v=area_moments(outline(c))*c.thick
    I=np.r_[v,v[0]*c.thick**2/12]
    # Both bore chamfers are 45 degrees. Three Gaussian nodes integrate every term here.
    a,w=np.polynomial.legendre.leggauss(3);l=c.thick*.5;z=l-c.edge;r=c.bore*.5
    for x,y in c.centers:
        for lo,hi in ((0.,z),(z,l)):
            t=(hi+lo+(hi-lo)*a)*.5
            R=r+np.maximum(0.,t-z);V=np.pi*R**2*w*(hi-lo)
            q=np.sum(V);second=np.dot(V,R**2)/4.
            I-=[q,x*q,y*q,second+x*x*q,second+y*y*q,x*y*q,np.dot(V,t**2)]
    v,x,y,xx,yy,xy,zz=I;bx=x/v;by=y/v
    xx-=v*bx**2;yy-=v*by**2;xy-=v*bx*by
    J=np.array([[yy+zz,-xy,0.],[-xy,xx+zz,0.],[0.,0.,xx+yy]])
    return v*c.rho*1.e-9,np.array([bx,by,0.]),J*c.rho*1.e-15
def outer_blocks(c):
    # Lobes, four corner breaks on each and a central web. Remove the two square lands.
    b=c.outer*.5;w=c.waist*.5;v=c.chamfer;l=c.lug*.5;x=c.pitch*.5;d=c.land
    assert b-v>=w and x>l
    yield 'bridge',[[-x+l,-w],[x-l,-w],[x-l,w],[-x+l,w]]
    for j,(X,Y)in enumerate(c.centers):
        a=(2*j-1)*x-l;g=a+2*l;M=X-d;P=X+d;i=Y-d;k=Y+d
        assert a+v<M<P<g-v and -b+v<i<k<b-v
        yield f'cheek{j}a',[[a,-b+v],[a+v,-b],[M,-b],[M,b],[a+v,b],[a,b-v]]
        yield f'cheek{j}b',[[P,-b],[g-v,-b],[g,-b+v],[g,b-v],[g-v,b],[P,b]]
        yield f'cheek{j}c',[[M,-b],[P,-b],[P,i],[M,i]]
        yield f'cheek{j}d',[[M,k],[P,k],[P,b],[M,b]]
def prism(v,z0,z1):
    return np.array([[x,y,z]for z in (z0,z1)for x,y in v])
def facets(c):
    # Angular normals. Extra facets near the bearing-to-relief junction.
    n=c.density-8*c.refine
    a=(np.arange(n//8)+.5)*(2.*np.pi/n)
    if c.refine:
        m=np.arcsin(c.flat/c.diameter)
        lo=max(0,np.searchsorted(a,m-.012)-1)
        hi=min(len(a)-1,np.searchsorted(a,m+.034))
        assert hi>lo
        a=np.r_[a[:lo],np.linspace(a[lo],a[hi],hi-lo+1+c.refine),a[hi+1:]]
    q=np.r_[a,np.pi*.5-a[::-1]]
    assert len(q)*4==c.density and np.all(np.diff(q)>1.e-4)
    return q
def wall_sectors(c):
    # Quarter circle repeated at 90° intervals. Every section ends at the same exact square.
    d=c.land;r=c.bore*.5;a=c.thick*.5;b=c.edge;phi=facets(c)
    edges=np.r_[0.,.5*(phi[1:]+phi[:-1]),np.pi*.5]
    for j in range(c.density//4):
        v=[]
        angle=phi[j]
        for theta in edges[j:j+2]:
            u=np.array([np.cos(theta),np.sin(theta)])
            u[np.abs(u)<1.e-13]=0.
            outside=d/max(abs(u));inside=1./np.cos(theta-angle)
            for z,rad in [(-a,outside),(-a,(r+b)*inside),(-a+b,r*inside),(a-b,r*inside),(a,(r+b)*inside),(a,outside)]:
                v.append([u[0]*rad,u[1]*rad,z])
        yield j,np.array(v)
def side(c):
    a=c.flat*.5;R=c.rub
    return (R-c.relief-a)/math.sqrt(R*R-a*a)
def limit_radius(c,angles,profile):
    if profile=='round':return np.full_like(angles,c.rub,dtype=float)
    return np.minimum(c.rub,(c.rub-c.relief)/(np.abs(np.cos(angles))+side(c)*np.abs(np.sin(angles))))
def ring_angles(c,profile):
    v=np.arange(c.sides)*2*np.pi/c.sides
    if profile=='diamond':
        edge=math.acos(.5*c.flat/c.rub)
        v=np.r_[v,edge,np.pi-edge,np.pi+edge,2.*np.pi-edge]
    return np.unique(np.round(v,13))
def heads(c,j):
    """Convex intersection of a D1 cylinder, a tapered lead and, for C, four relieved facets."""
    profile=c.profile if j else 'round'
    if profile=='missing':return None
    angle=ring_angles(c,profile)
    R=c.rub;h=c.heights[j];tip=R-c.lead*math.tan(math.radians(c.alpha))
    radius=limit_radius(c,angle,profile)
    tau=math.tan(math.radians(c.alpha));z=h-(radius-tip)/tau
    assert radius.min()>tip
    xy=np.stack((np.cos(angle),np.sin(angle)),axis=1)
    elev=np.full(len(angle),h)
    pts=np.vstack((np.column_stack((xy*radius[:,None],np.full(len(angle),-c.standoff))),
                  np.column_stack((xy*radius[:,None],z)),np.column_stack((xy*tip,elev))))
    return pts@Rz(c.clock if j else 0.).T
def spec_limits(c):
    """Coplanar centered sections only. Not a bound on tilted insertion."""
    d=c.delta
    if d<0:return None
    a=.5*c.flat
    # At the junction of the round bearing and the facet, x is a.
    # The apex along x may bind first with a shallow relief.
    along=min(c.relief+d,math.sqrt(a*a+2*c.rub*d+d*d)-a)
    band=d+along
    return dict(radius=d,primary_motion=d,secondary_motion=along,double_round=2*d,aligned=band,
        rectified=2*d if c.profile=='round'or abs(c.clock)%180==90 else band)
def tolerance(c):
    q=facets(c);s=max(np.max(np.diff(q))*.5,q[0]);a=c.bore*.5*(1./math.cos(s)-1.)
    b=c.rub*(1.-math.cos(math.pi/c.sides))
    return a,b,a+b
def verify(c):
    c.check();a=area_moments(outline(c))
    blocks=sum((area_moments(np.asarray(v))for _,v in outer_blocks(c)),np.zeros(6))
    box=np.array([[-1.,-1.],[1.,-1.],[1.,1.],[-1.,1.]])*c.land
    for p in c.centers:blocks+=area_moments(box+p)
    np.testing.assert_allclose(blocks,a,atol=1.e-7,rtol=1.e-12)
    mass,com,tensor=inertia_plate(c)
    assert mass>0.and np.linalg.eigvalsh(tensor).min()>0.
    walls=list(wall_sectors(c));s=c.bore*.5
    for j,points in walls:
        angle=facets(c)[j]
        t=points[:,:2]@[math.cos(angle),math.sin(angle)]
        d=np.maximum(0.,abs(points[:,2])-c.thick*.5+c.edge)+s
        np.testing.assert_allclose(t[[1,2,3,4,7,8,9,10]],d[[1,2,3,4,7,8,9,10]],rtol=0.,atol=1.e-12)
        assert np.min(t-d)>-1.e-10
        if j:np.testing.assert_allclose(points[:6],walls[j-1][1][6:],rtol=0.,atol=1.e-10)
    np.testing.assert_allclose(walls[0][1][:6]@Rz(90.).T,walls[-1][1][6:],rtol=0.,atol=1.e-9)
    for j in range(2):
        u=heads(c,j)
        if u is None:continue
        dz=np.maximum(0.,c.lead+u[:,2]-c.heights[j])
        rad=np.linalg.norm(u[:,:2],axis=1)
        assert max(rad+dz*math.tan(math.radians(c.alpha)))<c.rub+1.e-9
        if j==1 and c.profile=='diamond':
            xy=np.abs(u@Rz(c.clock))[:,:2]
            assert max(xy[:,0]+side(c)*xy[:,1])<=c.rub-c.relief+1.e-9
    return mass,com,tensor
if __name__=='__main__':
    for d in (-.38,0.,.053,.31):
        c=Nest(bore=10.01,spacing_error=d,normal_error=.02)
        mass,a,t=verify(c);print(d,round(mass,7),a,np.linalg.eigvalsh(t))
    print('fits',spec_limits(c))
    for n in (48,96,192,384,768):
        c=replace(c,density=n,refine=0,sides=2*n)
        verify(c);print(n,2*n,np.array(tolerance(c))*1000.)
