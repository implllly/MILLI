"""Existing AC-One calibration and source Menagerie L5, PiPER and Panda models.
Positions in mm for assembly, m for simulation. Rotations map local to world.
"""
from dataclasses import replace
from types import SimpleNamespace
from engine.milli_robots.rig import base as robot_base, onboard_for
from engine.milli_robots.models.ac.adapter import mounted
import sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as R
from scipy.optimize import least_squares
import mujoco as mj
from .mechanics import *
from bench.robots import REGISTRY,Kinematics
ROOT=Path('workbench/precisioncell/data').resolve()
ARMS=['ac','l5','piper','panda']
BASE = {'panda': (-103., -50., 0.), 'l5': (5., -60., 5.), 'piper': (32., -72., 45.)}


def mount_plate(arm):
    """Single-arm bench support, millimetres. The mat starts at X=112."""
    x, y, z = BASE[arm]
    # PiPER's 42 mm riser is part of the robot. Both posts land on the
    # same plate as the arm, beyond the rear edge of the old square plate.
    riser, post_edge = {'piper': (42., 140.), 'l5': (0., 170.)}[arm]
    low = np.array([x - 84.5, y - 84.5, 0.])
    high = np.array([min(x + 84.5, 111.5), y + post_edge, z - riser])
    return 'base_mount', ((low + high) / 2).tolist(), (high - low).tolist()


def _fit_connector_pads(root, arm, fingers):
    """Install the jaw faces used to calibrate the industrial connector fixtures.

    USB clips the visual mesh at these faces to construct its registered contact
    hulls. ICSP adds a tip and a separate shell, and RJ45 fits a calibrated seat.
    Keeping the general-purpose guards here would duplicate the fixture contacts.
    """
    for finger, sign in zip(fingers, (-1, 1), strict=True):
        body = root.find(f".//body[@name='{finger}']")
        body.remove(body.find(f"body[@name='{finger}/guard']"))
        # Fixture coordinates and box half-extents in the finger frame, in mm.
        if arm == 'piper':
            boxes = (((0, sign * 15, -2.5), (12, 15, 2.5)),
                     ((0, sign * 45, -2.5), (15, 15, 2.5)))
        else:
            boxes = (((50, sign * 23, 0), (20, 2, 5.25)),
                     ((15, sign * 23, 0), (15, 2, 18)))
        for label, (center, half) in zip(('pad_tip', 'pad_inner'), boxes, strict=True):
            pad = body.find(f"geom[@name='{finger}/{label}']")
            # Each fixture assigns its own stable names to the load surfaces.
            del pad.attrib['name']
            pad.attrib.update(pos=fmt(mm(center)), size=fmt(mm(half)))
    asset = root.find('asset')
    for mesh in asset.findall('mesh'):
        if mesh.get('name', '').startswith('finger_guard_'):
            asset.remove(mesh)


A=np.deg2rad(-50)
H=R.from_euler('z',A).as_matrix()
U,V,Z=H.T
P=np.array([335.,77.,54.]);C=np.array([398.,-5.,68.])
S=np.array([0.,0.,16.25])
def rot(y=0,yaw=0,roll=0):return R.from_euler('xyz',[roll,y,yaw],degrees=True).as_matrix()
def make_root(k,dt,base=None,side="right"):
    """Mount the shared robot at the workstation. Apply the local contact calibration."""
    if k=='ac':
        root=mounted(side)
        spec=SimpleNamespace(wrist=side+("_link6" if side=="left" else "_link16"),
                             fingers=("left_link7","left_link8") if side=="left" else ("right_link17","right_link18"),
                             tcp=(.15297,.001786,0.),n=6,sign=1,bias=0.,
                             rotation=[[0,0,-1],[0,-1,0],[-1,0,0]])
        mask=JACK|PLUG|BLADE|TAB|CORD|FIX|NEAR
        for b in root.find("worldbody").iter("body"):
            idle=not b.get("name","").startswith(side+"_")
            for g in b.findall("geom[@group='3']"):
                g.attrib.update(contype=str(FINGER|1024 if idle else FINGER),
                                conaffinity=str(mask|FINGER if idle else mask))
        home=np.array([.65,2.,1.48,-1.,0.,-1.6])
    else:
        root,_,(chain,),_=robot_base(k)
        # Fixture planners measure clearance at the physical pad faces.
        # Panda uses the raised corners, whose offset from the slides is zero.
        spec=replace(REGISTRY[k],bias=0.) if k=='panda' else REGISTRY[k]
        if k in ('piper', 'l5'):
            _fit_connector_pads(root, k, spec.fingers)
        home=np.array(chain.home)
        if base is None:
            base=BASE[k]
        root.find('./worldbody/body').set('pos',fmt(mm(base)))
    root.find("option").set("timestep",str(dt))
    return root,spec,home

class Robot(Kinematics):
    def __init__(self,k,m,spec,home):
        super().__init__(m,spec,home)
        self.k=k
        self.fixed=np.asarray(spec.rotation,float)
        self.gapaxis=np.array([self.n,self.n+1])
        self.pads=np.flatnonzero(np.isin(m.geom_bodyid,[m.body(n).id for n in spec.fingers])&(m.geom_contype>0))
        self.wrist=m.body(spec.wrist).id
    def orient(self,beta=0,flip=False):
        self.att=H@rot(-beta)@rot(yaw=180*int(flip))@self.fixed
        return self
    def seedq(self,x,ntry=10):
        x=mm(x)
        rng=np.random.default_rng(247)
        best=1.e12,None,None
        for i in range(ntry):
            q=self.home if i==0 else (self.low+self.high)/2 if i==1 else rng.uniform(self.low,self.high)
            def fun(p):return np.r_[self.error(p,x),1.e-5*(p-self.home)]
            r=least_squares(fun,np.clip(q,self.low,self.high),bounds=(self.low,self.high),xtol=1.e-11,gtol=1.e-11,ftol=1.e-11,max_nfev=135)
            q=r.x
            err=np.linalg.norm(self.error(q,x))
            margin=np.minimum(q-self.low,self.high-q).min()
            score=err+max(0,.14-margin)*.00002
            if score<best[0]:best=score,q,margin
            if err<1.e-6 and margin>.12:break
        return best
    def grip(self,gap):return max(0.,(.001*gap-self.spec.bias)*.5)
    def joints(self,q,gap):
        t=self.grip(gap);return np.r_[q,t,t*self.spec.sign]
    def command(self,d,q,gap):
        d.ctrl[:self.n+2]=self.joints(q,gap)
    def xyz(self,d):return (d.xpos[self.wrist]+d.xmat[self.wrist].reshape(3,3)@self.local)*1000.
    def gap(self,d):return (d.qpos[self.n]+self.spec.sign*d.qpos[self.n+1]+self.spec.bias)*1.e3
def compile_root(root):return mj.MjModel.from_xml_string(xml.tostring(root,encoding='unicode'))
def vertices(m,d,i):
    g=m.geom(i);t=g.type.item()
    if t==5:
        v=np.array([[np.cos(a)*g.size[0],np.sin(a)*g.size[0],b*g.size[1]]for a in np.arange(0,2*math.pi,.12)for b in [-1,1]])
    elif t==6:v=np.array([[x,y,z]for x in [-1,1]for y in [-1,1]for z in [-1,1]])*g.size
    elif t==7:
        j=m.geom_dataid[i];k=m.mesh_vertadr[j];v=m.mesh_vert[k:k+m.mesh_vertnum[j]]
    else:return np.array([d.geom_xpos[i]])
    return v@d.geom_xmat[i].reshape(3,3).T+d.geom_xpos[i]
if __name__=='__main__':
 for k in ARMS:
    doc,spec,home=make_root(k,.00005)
    m=compile_root(doc);d=mj.MjData(m);arm=Robot(k,m,spec,home).orient()
    print(k,'n',arm.n,'ctrl',m.actuator_ctrlrange[-1],m.actuator_forcerange[-1],m.actuator_trnid[-1],flush=True)
    error,q,margin=arm.seedq(P)
    d.qpos[:arm.n+2]=arm.joints(q,10.42);mj.mj_forward(m,d)
    for i in range(m.ngeom):
        if m.geom_bodyid[i] not in [m.body(spec.fingers[0]).id,m.body(spec.wrist).id]:continue
        p=(vertices(m,d,i)-d.xpos[arm.wrist])@d.xmat[arm.wrist].reshape(3,3)
        x=(p-arm.local)@arm.fixed.T*1000
        print(i,m.geom(i).name,m.geom_contype[i],np.round(x.min(0),2),np.round(x.max(0),2))
    for beta in [0,12,24,36]:
        for f in (False,True):
            arm.orient(beta,f)
            sc,q,marg=arm.seedq(P,4)
            if sc>1.e-5:continue
            a=[]
            for dst in [P+Z*32,P+Z*64,C-36*U+S*2,C-14*U+S*2,C-14*U,C-14*U+70*Z]:
                try:
                    q=arm.solve(mm(dst),q)
                    a.append(round(np.minimum(q-arm.low,arm.high-q).min(),2))
                except ValueError:a.append('X')
            print(beta,f,round(marg,2),a)
