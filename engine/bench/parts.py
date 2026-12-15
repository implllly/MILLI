"""Convex locator cartridges, paired with physical polygonal negative cavities.

Design dimensions in mm. Clearance means one-sided distance along a face normal.
Each cross-section is a convex polygon. The socket is the intersection of its
outward shifted half planes. Several closed convex pieces cover the material
between the throat and a square land. No mesh with a hole uses a convex hull.
"""
from dataclasses import dataclass
import numpy as np
from precision.arm import _add
from precision.cell import HEAD,LENGTH

PARTS=('round','flat','blade','twin')
DENSITY=7850.

def area(p):
    x,y=np.asarray(p).T
    return .5*(x@np.roll(y,-1)-y@np.roll(x,-1))
def unit(t):
    return np.stack([np.cos(t),np.sin(t)],-1)
def edges(p):
    v=np.roll(p,-1,axis=0)-p
    normal=v[:,[1,0]]*[1,-1]
    n=normal/np.linalg.norm(normal,axis=1)[:,None]
    b=(n*p).sum(axis=1)
    assert np.all(p@n.T-b<1.e-10)
    return n,b
def expand(p,c):
    n,h=edges(p)
    return np.linalg.solve(np.stack((np.roll(n,1,axis=0),n),axis=1),
        np.stack((np.roll(h,1)+c,h+c),axis=1)[:,:,None]).squeeze(-1)
def annulus(hole,origin,size):
    """Radial decomposition. Each part keeps all intervening square corners."""
    angles=np.arctan2(*(hole-origin).T[::-1])
    corners=size*np.array([[1,1],[-1,1],[-1,-1],[1,-1]])
    cdir=np.arctan2(*corners.T[::-1])
    start=(hole-origin)/size
    outside=origin+size*start/np.abs(start).max(1,keepdims=True)
    polys=[]
    for i,u in enumerate(angles):
        j=(i+1)%len(angles)
        w=(angles[j]-u)%(2*np.pi)
        assert 0.<w<np.pi
        t=(cdir-u)%(2*np.pi)
        seen=np.flatnonzero((t>1e-9)&(t<w-1.e-9))
        seen=seen[np.argsort(t[seen])]
        poly=np.concatenate((hole[i:i+1],outside[i:i+1],corners[seen]+origin,
                             outside[j:j+1],hole[j:j+1]))
        edges(poly)
        polys.append(poly)
    assert abs(sum(area(p) for p in polys)+area(hole)-4*np.prod(size))<1.e-8
    return polys

@dataclass(frozen=True)
class Part:
    kind:str
    n:int=72
    def __post_init__(self):
        assert self.kind in PARTS and 24<=self.n<=216 and self.n%24==0
    def sections(self):
        n=self.n
        if self.kind=='twin':
            # Two nominal diameter 1.4 mm dowels on 2.2 mm centers.
            for x in (-1.1,1.1):
                origin=np.array([x,0.])
                yield origin+.70*unit(np.arange(n//2)*(4*np.pi/n)),origin,np.array([1.1,2.2])
            return
        if self.kind=='round':
            poly=1.5*unit(np.arange(n)*(2*np.pi/n))
        elif self.kind=='flat':
            # Diameter 3, flat x=+.75, endpoints at +/-60 degrees.
            poly=1.5*unit(np.linspace(np.pi/3,5*np.pi/3,2*n//3+1))
        elif self.kind=='blade':
            centers=np.array([[1,1],[-1,1],[-1,-1],[1,-1]])*[1.38,.68]
            poly=np.concatenate([c+.27*unit(np.linspace(i,i+1,n//8+1)*np.pi/2)
                                 for i,c in enumerate(centers)])
        else:raise KeyError(self.kind)
        yield poly,np.zeros(2),np.array([2.2,2.2])
    def cavities(self,c):
        assert .025<=c<=.26
        for poly,origin,size in self.sections():
            hole=expand(poly,c)
            assert np.all(np.abs(hole-origin)<size-.02)
            yield poly,hole,annulus(hole,origin,size)
    def exit_margin_mm(self,head,rotation,target,angle,c):
        """All vertices at both ends in the socket frame, finite 3-D rotation.
        Negative if outside a side plane. Not a replacement for physics contact.
        """
        xy=np.array([[np.cos(angle),-np.sin(angle)],[np.sin(angle),np.cos(angle)]])
        best=np.inf
        for poly,_,_ in self.sections():
            normals,h=edges(poly)
            for z in (-HEAD,-HEAD-LENGTH):
                pts=poly@rotation[:2,:2].T+1000*(head[:2]-target[:2]+rotation[:2,2]*z)
                best=min(best,np.min(h+c-(pts@xy)@normals.T))
        return float(best)
    def attach(self,r,clearance,dt):
        """Keep the common 6 mm AF x 4.4 mm grip flange and the free body."""
        r.set('model','Locator | '+self.kind)
        plate=r.find("./worldbody/body[@name='fixture']")
        body=r.find("./worldbody/body[@name='screw']")
        asset=r.find('asset')
        for g in plate.findall('geom'):
            if g.get('name','').startswith('wall'):plate.remove(g)
        asset.remove(asset.find("mesh[@name='wedge']"))
        body.remove(body.find("geom[@name='shank']"))
        flange=body.find("geom[@name='cap']")
        flange.attrib.pop('mass')
        flange.set('density',str(DENSITY))
        ref=f'{max(.0005,2.*dt):.12g} 1'
        # Matched contact compliance for the full load-bearing interface.
        # With the stock 2 ms contact constant a free drop produced more
        # than 70 micrometres of numerical overlap on the upper land.
        for geom in [flange,*plate.findall("geom")]:
            geom.set('solref',ref)
        def mesh(name,p,z1,z2):
            assert area(p)>1.e-8 and z1<z2
            verts=np.concatenate([np.column_stack((p*.001,np.full(len(p),z))) for z in (z1,z2)])
            _add(asset,'mesh',name=name+'_mesh',vertex=verts.ravel())
            return dict(type='mesh',mesh=name+'_mesh',name=name,solref=ref,
                        solimp='.995 .999 .00005')
        idx=0
        for k,(p,h,parts) in enumerate(self.cavities(clearance*1000)):
            m=mesh('shank' if not k else f'dowel_{k}',p,-HEAD-LENGTH,-HEAD)
            _add(body,'geom',**m,density=DENSITY,rgba='.92 .64 .24 1',friction='.32 .00005 .00001')
            for piece in parts:
                m=mesh(f'wall{idx}',piece,-.016,-.00005)
                _add(plate,'geom',**m,rgba='.33 .52 .62 1',friction='.32 .00005 .00001')
                idx+=1
