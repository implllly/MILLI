"""Dimensional audit of two KiCad v9 STEP files and independent mating references.
All lengths below in mm. Transform STEP coordinates into a right-handed frame,
X facing into the receptacle and Z up. Positive Y faces the user's left looking into it.
"""
from .slice import cast,maps
import numpy as np
from pathlib import Path
from dataclasses import dataclass,asdict
import json
ROOT=Path('experiments/usbbay')
@dataclass(frozen=True)
class Datum:
    code:str
    cad:str
    ref:tuple
    shell:tuple
    plug:tuple
    exposed:float
    finger:float
    collar:tuple
    pins:tuple
    nominal:float
    def transform(self,v):return (np.asarray(v)-self.ref)@np.array([[0,-1,0],[1,0,0],[0,0,1.]])
C=Datum('c','usb4105',(0.,-3.675,1.73),(8.34,2.56),(8.25,2.40),6.65,13.2,(12.,7.),(-2.75,-1.25,-.75,-.25,.25,.75,1.25,2.75),4.80)
A=Datum('a','usbA67643',(3.5,-12.99,4.11),(12.50,5.12),(12.,4.50),12.,18.75,(14.5,7.5),(-3.5,-1.,1.,3.5),8.88)
CATALOG={s.code:s for s in (C,A)}
def study(p):
    m,ids=maps(p.cad)
    v=p.transform(m.vertices[m.faces])
    def ray(j,a,b):
        return cast(v,ids,j,np.array([a,b]))
    b=np.unique(ids)
    out={'spec':asdict(p),'parts':len(b),'triangles':len(v)}
    for yz in [[.012,.001],[1.21,1.09],[2.81,1.09],[.054,1.106],[1.5,1.15],[3.8,.015]]:
        print(p.code,'axial',yz,ray(0,*yz),flush=True)
    for depth in [.41,1.03,2.2,4.,4.789,4.82,8.84,8.91]:
        if p.code=='c' and depth>5.:continue
        print(p.code,'section',depth,ray(1,depth,.024),ray(2,depth,.078))
    rim=ray(1,.58,.001)
    side=ray(2,.58,.021)
    aperture=np.round([rim[-2][0]-rim[1][0],side[-2][0]-side[1][0]],4)
    np.testing.assert_allclose(aperture,p.shell,atol=.005)
    pin_ids=(1,2,3,4,5,6,7,8,19,20,21,22,23,24,25,26)if p is C else(7,8,9,10)
    coords=[]
    for i in pin_ids:
        q=v[ids==i].reshape(-1,3)
        coords.append(dict(solid=i,y=float((q[:,1].max()+q[:,1].min())/2),
                          low=q.min(0).round(5).tolist(),high=q.max(0).round(5).tolist()))
    np.testing.assert_allclose(sorted(c['y']for c in coords),sorted(list(p.pins)*(2 if p is C else 1)),atol=.001)
    out.update(aperture=aperture.tolist(),clearance=((aperture-p.plug)*.5).round(5).tolist(),pads=coords)
    print(p.code,'rim',aperture,'per side',out['clearance'],'pins',len(coords),flush=True)
    return out
if __name__=='__main__':
    ROOT.mkdir(exist_ok=True,parents=True)
    data=[study(p)for p in (C,A)]
    (ROOT/'cad.json').write_text(json.dumps(data,indent=2))
