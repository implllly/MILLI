"""Use a single convex guide across a continuous inside wall. Coordinates in mm."""
from .geometry import *
from scipy.spatial import ConvexHull
def section():
    return [(-1.99,4.164),*UPPER,(.091,4.164)]
def verify():
    v=np.array(section())
    assert len(ConvexHull(v).vertices)==5
    h=ConvexHull(v)
    total=sum((b[0]-a[0])*(4.164-.5*(a[1]+b[1]))for a,b in CAP)
    assert abs(h.volume-total)<1.e-10
    x=np.linspace(-1.99,.091,15001)
    b=h.equations[:,1]<-1.e-9
    lb=np.max(-(h.equations[b,:1]*x+h.equations[b,2:3])/h.equations[b,1:2],axis=0)
    np.testing.assert_allclose(lb,np.interp(x,*np.array(UPPER).T),atol=1.e-10,rtol=0.)
    return total
def one(a,p):
    for i in range(2):
        n='ceiling%d'%i
        p.remove(p.find(f"geom[@name='{n}']"))
        a.assets.remove(a.assets.find(f"mesh[@name='{n}']"))
    r=a.c.slot/2
    a.wall(p,'canopy',section(),-r,r,HOUSING,SSD|END,.23)
if __name__=='__main__':print('cross section in mm^2',verify(),'volume in mm^3',verify()*Design().slot)
