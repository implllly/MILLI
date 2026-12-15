"""Menagerie source models for the public workcell. No private geometry.
SI units. Keep original joint structure, masses, ranges, force limits and shapes.
The precision controller uses modified simulated drives, logged per actuator.
"""
from model_paths import model_path
import os,hashlib,json
import numpy as np
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
import mujoco as mj

REPO='https://github.com/google-deepmind/mujoco_menagerie'
REV='526cc497b73413ecd990200b926be9357c6e6b26'
PATH=Path(os.environ.get('MENAGERIE',Path(__file__).resolve().parents[1]/'references/menagerie'))
DOWN=((1,0,0),(0,-1,0),(0,0,-1))
SIDE=((0,0,1),(0,1,0),(-1,0,0))
@dataclass(frozen=True)
class Description:
    folder:str
    xml:str
    license:str
    wrist:str
    fingers:tuple
    origin:tuple
    tcp:tuple
    rotation:tuple
    sign:int
    bias:float
    n:int
REGISTRY={
'l5':Description('arx_l5','arx_l5.xml','BSD-3-Clause','link6',('link7','link8'),
        (0,-.25,0),(.15547,-.000002,-.00024363),SIDE,-1,-.000204,6),
'piper':Description('agilex_piper','piper.xml','MIT','link6',('link7','link8'),
        (.032,-.25,.045),(0,0,.13393),((-1,0,0),(0,1,0),(0,0,-1)),-1,0.,6),
'panda':Description('franka_emika_panda','panda.xml','Apache-2.0','hand',('left_finger','right_finger'),
        (-.115,-.25,0),(0,0,.1103),DOWN,1,.00266,7),
}
def numbers(x):return ' '.join(map(str,x))
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()

def inventory(key):
    spec=REGISTRY[key]
    base=PATH/spec.folder
    model=base/spec.xml
    assert (base/'LICENSE').exists()
    paths=[model,base/'LICENSE',base/'README.md']
    paths.extend(sorted({base/'assets'/g.attrib['file'] for g in ET.parse(model).findall(".//asset/*[@file]")}))
    # The source ZIP and Git checkout carry identical, unmodified upstream files.
    pin=Path(__file__).with_name('menagerie.json')
    assert digest(pin)=='f90c7a4e6c4b829030388bab366ad1395acbd85b9288b4935a8d465075b86b13'
    pins=json.loads(pin.read_text())
    assert pins['commit']==REV
    for p in paths:
        assert p.is_file() and p.resolve().is_relative_to(base.resolve())
        assert digest(p)==pins['files'][p.relative_to(PATH).as_posix()], str(p)
    return dict(model=key,licence=spec.license,source=f'{REPO}/tree/{REV}/{spec.folder}',
                hashes={p.relative_to(PATH).as_posix():digest(p) for p in paths})

def l5_wrist_pose(root):
    """Express the registered Menagerie wrist in its original compiled coordinates."""
    camera = root.find(".//body[@name='link6']/camera[@name='wrist_cam']")
    compiler = root.find('compiler')
    # The same Euler angles produced a one-ulp difference in two quaternion
    # components on macOS. Use the v1.1.0 MuJoCo quaternion in the model itself.
    # Only translate this exact source orientation and angle convention.
    if (camera is None or camera.get('euler') != '0 -1.1 -1.5708'
            or compiler.get('angle') != 'radian' or compiler.get('eulerseq', 'xyz') != 'xyz'):
        raise ValueError('Unregistered L5 wrist orientation')
    camera.attrib.pop('euler')
    camera.set('quat', '0.6028247635235479 0.3695963628162275 -0.3695950052154748 -0.6028269778266124')


class Rig:
    def __init__(self,name,mode='precision'):
        self.name=name
        self.spec=REGISTRY[name]
        assert mode in ('precision','stock')
        self.mode=mode
        self.home=None
    def root(self,dt):
        spec=self.spec
        root=ET.parse(PATH/spec.folder/spec.xml).getroot()
        root.find('compiler').set('meshdir',model_path((PATH/spec.folder/'assets').resolve()))
        if self.name == 'l5':
            l5_wrist_pose(root)
        opt=root.find('option')
        for k,v in dict(timestep=dt,integrator='implicitfast',cone='elliptic',impratio=10,
                        iterations=55,tolerance=1.e-10,gravity='0 0 -9.81').items():opt.set(k,str(v))
        key=root.find('keyframe')
        self.home=np.fromstring(key.find('key').get('qpos'),sep=' ')[:spec.n]
        root.remove(key)
        root.find('./worldbody/body').set('pos',numbers(spec.origin))
        mount=root.find(".//body[@name='%s']"%spec.wrist)
        ET.SubElement(mount,'site',name='grasp_center',size='.0001',pos=numbers(spec.tcp),rgba='0 0 0 0')
        for b in root.findall('.//worldbody//body'):
            if self.mode=='precision' and (b.find('joint') is not None or b.get('name')=='hand'):b.set('gravcomp','1')
            if b.get('name') in spec.fingers:
                for g in b.findall('geom'):
                    if g.get('class')=='visual':continue
                    g.set('solref','.002 1')
                    g.set('solimp','.995 .999 .00005')
        return root
    def drive(self,m):return OpenArm(self,m)

class Kinematics:
    """Use a scratch mjData for numerical IK. No changes to physical state."""
    def __init__(self,m,spec,home):
        self.m=m;self.d=mj.MjData(m)
        self.spec=spec
        self.mount=m.body(spec.wrist).id
        self.n=spec.n
        self.home=home.copy()
        self.low,self.high=m.jnt_range[:self.n].T
        self.local=np.array(spec.tcp)
        self.att=np.array(spec.rotation,dtype=float)
        self.jp=np.zeros((3,m.nv));self.jr=np.zeros_like(self.jp)
        self.pinv_failures=0
    def error(self,q,xyz):
        d=self.d
        d.qpos[:self.n]=q
        mj.mj_kinematics(self.m,d)
        R=d.xmat[self.mount].reshape(3,3)
        self.p=d.xpos[self.mount]+R@self.local
        rot=Rotation.from_matrix(R@self.att.T).as_rotvec()
        return np.concatenate((self.p-xyz,rot*.13))
    def seed(self,xyz):
        # Solve once near the centre of the fixture, then use local Jacobian steps.
        best=None
        rng=np.random.default_rng(384)
        for i in range(28):
            q=self.home if i==0 else (self.low+self.high)/2 if i==1 else rng.uniform(self.low,self.high)
            def fun(p):return np.r_[self.error(p,xyz),1.e-5*(p-self.home)]
            r=least_squares(fun,np.clip(q,self.low,self.high),bounds=(self.low+.0,self.high-.0),
                    xtol=1.e-12,gtol=1.e-12,ftol=1.e-12,max_nfev=240)
            x=r.x
            err=np.linalg.norm(self.error(x,xyz))
            margin=np.minimum(x-self.low,self.high-x).min()
            if best is None or err<best[0]:best=(err,x,margin)
            if err<1.e-6 and margin>.115:break
        else:err,x,margin=best
        if err>1.e-6:raise ValueError(('IK initial residual',err,x,margin))
        return x
    def solve(self,xyz,q):
        # Minimal norm correction; translation and scaled angular error.
        for i in range(15):
            r=self.error(q,xyz)
            if np.linalg.norm(r)<1.e-9:break
            mj.mj_comPos(self.m,self.d)
            mj.mj_jac(self.m,self.d,self.jp,self.jr,self.p,self.mount)
            J=np.vstack((self.jp[:,:self.n],self.jr[:,:self.n]*.13))
            step=J.T@np.linalg.solve(J@J.T+np.eye(6)*1.e-9,r)
            q=np.clip(q-np.clip(step,-.3,.3),self.low,self.high)
        if np.linalg.norm(self.error(q,xyz))>1.e-7:
            self.pinv_failures+=1
            raise ValueError(('unreachable',xyz,q))
        return q

class OpenArm:
    def __init__(self,rig,m):
        self.rig=rig
        self.model=m
        self.spec=spec=rig.spec
        self.site=m.site('grasp_center').id
        self.finger_names=spec.fingers
        self.gap_calibration=(spec.sign,spec.bias)
        self.n=spec.n
        self.qidx=np.arange(self.n+2)
        self.vidx=self.qidx.copy()
        self.aids=np.arange(m.nu)
        assert m.nu==self.n+1 and m.nv==self.n+2+6
        self.lo,self.hi=m.actuator_ctrlrange.T
        self.pad_ids=np.array([i for i in range(m.ngeom) if m.geom_bodyid[i] in
              [m.body(n).id for n in spec.fingers] and m.geom_contype[i]>0])
        self.ik=Kinematics(m,spec,rig.home)
        self.seed=self.ik.seed([.35,-.25,.06])
        self.prev=self.seed.copy()
        self.sat=0
        self.max_track=0.
        self.stock=(m.actuator_gainprm.copy(),m.actuator_biasprm.copy(),m.dof_frictionloss.copy())
        if rig.mode=='precision':
            # Simulation-only position servos, with original torque caps. Replace
            # dry joint friction with the servo's viscous terms under compensation.
            kp=np.array([1350,1700,1250,360,235,160] if self.n==6 else [4500,4500,3500,3500,2000,2000,2000])
            kv=np.array([28,32,23,5.5,4.,2.5] if self.n==6 else [92,105,76,62,36,34,31])
            m.dof_frictionloss[:self.n]=0.
            m.actuator_gainprm[:self.n,0]=kp
            m.actuator_biasprm[:self.n,1]=-kp
            m.actuator_biasprm[:self.n,2]=-kv
            # Original left-jaw drive on L5 and PiPER. Panda has its split tendon.
            scale=.04/255 if self.n==7 else 1.
            m.actuator_gainprm[-1,0]=3200.*scale
            m.actuator_biasprm[-1,1]=-3200.
            m.actuator_biasprm[-1,2]=-32.
            m.eq_solref[:,0]=.002
            m.eq_solimp[:,:3]=[.995,.999,.00005]
            # Match nominal friction assumption at the fingertips for all arms.
            m.geom_friction[self.pad_ids,0]=1.05
    def turn(self,angle):
        """Specify world-frame rotation around the commanded vertical TCP axis."""
        self.ik.att=Rotation.from_rotvec([0.,0.,angle]).as_matrix()@np.asarray(self.spec.rotation)
    def slide(self,gap):return max(0.,(gap-self.spec.bias)/2.)
    def reset(self,d,xyz,gap):
        self.prev=self.ik.solve(xyz,self.seed)
        pos=self.slide(gap)
        d.qpos[self.qidx]=np.r_[self.prev,pos,pos*self.spec.sign]
        d.qvel[self.vidx]=0.
        self.sat=0
        self.max_track=0.
        self.command(d,xyz,gap)
        mj.mj_forward(self.model,d)
    def command(self,d,xyz,gap):
        q=self.ik.solve(np.asarray(xyz),self.prev)
        self.prev=q.copy()
        grip=self.slide(gap)*(255/.04 if self.n==7 else 1.)
        targets=np.r_[q,grip]
        self.sat+=int(((targets<self.lo)|(targets>self.hi)).any())
        d.ctrl[:]=np.clip(targets,self.lo,self.hi)
    def tcp(self,d):return d.site_xpos[self.site].copy()
    def gap(self,d):return float(d.qpos[self.n]+self.spec.sign*d.qpos[self.n+1]+self.spec.bias)
