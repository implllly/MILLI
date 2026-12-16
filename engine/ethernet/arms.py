"""Existing AC-One calibration and source Menagerie L5, PiPER and Panda models.
Positions in mm for assembly, m for simulation. Rotations map local to world.
"""
from model_paths import model_path
import sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as R
from scipy.optimize import least_squares
import mujoco as mj
from .mechanics import *
from bench.robots import Rig,REGISTRY,Kinematics
from bench.mounted import MountedRig
ROOT=Path('workbench/precisioncell/data').resolve()
ARMS=['ac','l5','piper','panda']
A=np.deg2rad(-50)
H=R.from_euler('z',A).as_matrix()
U,V,Z=H.T
P=np.array([335.,77.,54.]);C=np.array([398.,-5.,68.])
S=np.array([0.,0.,16.25])
def rot(y=0,yaw=0,roll=0):return R.from_euler('xyz',[roll,y,yaw],degrees=True).as_matrix()
def make_root(k,dt,base=None,head=None):
    if k=='ac':
        from robot_views import complete_parked_left
        root=complete_parked_left(xml.parse(ROOT/'robot.xml').getroot(), ROOT)
        root.find('compiler').set('meshdir',model_path(ROOT))
        spec=type('Arm',(),dict(wrist='right_link16',fingers=['right_link17','right_link18'],tcp=(.15297,.001786,0.),n=6,sign=1,bias=0.,rotation=[[0,0,-1],[0,-1,0],[-1,0,0]]))
        for g in root.findall('.//worldbody//geom'):
            if g.get('group')=='3':
                g.attrib.update(contype=str(FINGER),conaffinity=str(JACK|PLUG|BLADE|TAB|CORD|FIX|NEAR))
        for b in root.findall('.//worldbody//body'):
            name=b.get('name')
            if name.startswith('right_link')and name not in spec.fingers or name.startswith('left_link'):
                node(b,'geom',name='guard_'+name,type='mesh',mesh=name,mass=0,contype=FINGER,conaffinity=FIX|NEAR|CORD|JACK|PLUG|BLADE|TAB,group=3,rgba='0 0 0 0')
        home=np.array([.65,2.,1.48,-1.,0.,-1.6])
    else:
        arm=(Rig if k=='l5'else MountedRig)(k)
        root=arm.root(dt)
        spec=arm.spec; home=arm.home
        if k=='panda':
            from dataclasses import replace
            # Calibrate against the inner raised pad corners which are in contact with the broad moulding.
            spec=replace(spec,bias=0.)
        b=root.find('./worldbody/body')
        if base is None:base=[-103.,-50.,0.] if k=='panda'else [5.,-60.,5.] if k=='l5' else [32.,-72.,45.]
        b.set('pos',fmt(mm(base)))
        if head is not None:
            eye,target=head[:2]
            forward=np.asarray(target)-np.asarray(eye);forward=forward/np.linalg.norm(forward)
            right=np.cross(forward,[0.,0.,1.]);right/=np.linalg.norm(right)
            up=np.cross(right,forward)
            node(b,'camera',name='head',pos=mm(np.array(eye)-base),xyaxes=np.r_[right,up],fovy=head[2],mode='fixed')
    return root,spec,np.array(home)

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
        t=self.grip(gap)
        d.ctrl[:self.n]=q
        d.ctrl[self.n:]=t*(255/.04 if self.k=='panda'else 1.)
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
