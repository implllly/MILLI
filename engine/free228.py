"""H228. AC-One and a free steel L-key. Grasp-only simulator, no screw grade or driver."""
import numpy as np
import mujoco as mj
import xml.etree.ElementTree as ET
from precision.key import key_xml
from precision.arm import Arm,vertical_ik,TCP_Y,_add
from precision.pick import ease
from math import cos,sin,pi,sqrt,radians,degrees
from functools import lru_cache
from pathlib import Path
import json,time,sys,csv,hashlib
from collections import Counter
R=Path('experiments/h228')
DEPOT=np.array([.326,-.020,.040])
# Steel L key axes: short leg down, long leg along +X, flat faces at Y=±1.25 mm.
AF=.0025
LEG=.015
CENTER=.0175
BAY=np.array([.400,-.093,.064])
DX=.00025
def turn(angle):
    c=cos(angle);s=sin(angle)
    return np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]])
def cradle(w,at=DEPOT):
    holder=_add(w,'body',name='key_holder',pos=at)
    def box(name,pos,size,angle=0):
        _add(holder,'geom',name='rack_'+name,type='box',rgba='.20 .28 .31 1',pos=pos,size=size,
            quat=(cos(angle/2),sin(angle/2),0.,0.),friction='.38 .00001 .00001',
            solref='.002 1',solimp='.995 .999 .00005')
    box('base',[.018,0.,-.0035],[.023,.009,.002])
    box('column',[.018,0.,-(at[2]+.0055)/2.],[.019,.007,(at[2]-.0055)/2])
    for i,x in enumerate([.0055,.032]):
        # V faces at ±30 degrees seat the hexagonal prism on both lower facets.
        box('post%d'%i,[x,0.,.0049],[.0015,.004,.0064])
        a=.0033;b=.0015
        for sign in (-1,1):
            angle=sign*pi/6
            v=sign*a*cos(angle)+b*sin(angle)
            z=LEG-AF/sqrt(3.)+sign*a*sin(angle)-b*cos(angle)
            box(f'{i}_{sign}',[x,v,z],[.0015,a,b],angle)
    return holder
def unmotorize(tree,at=DEPOT):
    w=tree.find('worldbody')
    key=w.find("body[@name='L_key']")
    key.set('gravcomp','0')
    for j in list(key.findall('joint')):key.remove(j)
    _add(key,'freejoint',name='key_free')
    key.set('pos',' '.join(map(str,at+[0.,0.,.00008])))
    cradle(w,at)
    return key
@lru_cache(maxsize=5)
def bare_xml():
    tree=ET.fromstring(key_xml(48,DX,.002,32,.00015,.00004,0.,0.,False,core_sides=192))
    w=tree.find('worldbody')
    for name in ('fixture','screw'):w.remove(w.find(f"body[@name='{name}']"))
    unmotorize(tree)
    used={g.get('mesh')for g in w.iter('geom')}
    asset=tree.find('asset')
    for v in list(asset):
        if v.tag=='mesh'and v.get('name')not in used:asset.remove(v)
    return ET.tostring(tree,encoding='unicode')
class Hand(Arm):
    def pose(self,xyz,gap,angle=0.):
        r=turn(angle);lever=np.array([0.,TCP_Y,0.])
        x=xyz+lever-r@lever
        q=np.r_[vertical_ik(x),gap*.5,gap*.5]
        q[5]-=angle
        if not np.all((q>=self.lo)&(q<=self.hi)):raise ValueError((q,self.lo,self.hi))
        return q
def equipment(m):
    key=m.body('L_key').id
    f=m.joint('key_free')
    assert m.body_gravcomp[key]==0. and int(f.type[0])==mj.mjtJoint.mjJNT_FREE
    assert m.nu==8 and m.neq==0 and m.ntendon==0 and len(m.body(key).mass)==1
    assert not np.any(m.dof_armature[int(f.dofadr[0]):int(f.dofadr[0])+6])
    return key
def bare(dt=DX):
    m=mj.MjModel.from_xml_string(bare_xml())
    m.opt.timestep=dt
    m.opt.ccd_tolerance=1.e-10
    m.opt.ccd_iterations=100
    assert m.nq==15 and m.nv==14
    equipment(m)
    return m
def selfcheck():
    m=bare();arm=Hand(m);d=mj.MjData(m)
    err=0.
    for pos in (DEPOT+[CENTER,0.,LEG],BAY+[0.,0.,LEG]):
        for angle in np.arange(-75.,115.,5.):
            yaw=radians(angle)
            q=arm.pose(pos,.004,yaw)
            d.qpos[arm.qidx]=q;mj.mj_forward(m,d)
            x=arm.tcp(d);rot=d.site_xmat[arm.site].reshape(3,3)
            err=max(err,np.linalg.norm(x-pos))
            np.testing.assert_allclose(rot,turn(yaw)@np.array([[0.,0.,1.],[0.,1.,0.],[-1.,0.,0.]]),atol=2e-12,rtol=0.)
    assert err<1.e-12
    key=equipment(m)
    assert len(np.flatnonzero(m.geom_bodyid==key))==12
    print('FREE',m.ngeom,m.njnt,'mass_g',m.body_mass[key]*1000,'error_nm',err*1e9,'com_mm',m.body_ipos[key]*1000,'inertia',m.body_inertia[key])
def key_pose(m,d):
    k=m.body('L_key').id
    return d.xpos[k].copy(),d.xmat[k].reshape(3,3).copy()
def angle_z(rot):return np.arctan2(rot[1,0],rot[0,0])
def key_ids(m):
    tag=np.zeros(m.ngeom,np.int32)
    for ident,v in enumerate(('right_link17','right_link18','L_key','key_holder'),1):
        tag[m.geom_bodyid==m.body(v).id]=ident
    return tag
def start(m,extra=(0.,0.,0.),theta=0.):
    arm=Hand(m);d=mj.MjData(m)
    site=DEPOT+np.array([CENTER,0.,LEG+.025])
    arm.reset(d,site,.012)
    j=int(m.joint('key_free').qposadr[0])
    d.qpos[j:j+3]+=np.array(extra)*.001
    d.qpos[j+3:j+7]=[cos(theta/2),0.,0.,sin(theta/2)]
    mj.mj_forward(m,d)
    assert d.ncon==0 and np.all(d.qvel==0.)
    return d,site
def targets(aim=DEPOT,finish=BAY,length=CENTER,bias=0.,yaw=0.,capture=.0013):
    grip=np.array([length,0.,LEG+bias])
    contact=aim+grip
    points=[
       ('settle',DEPOT+[CENTER,0.,LEG+.025],.012,0.,.14),
       ('align',contact+[0.,0.,.025],.012,0.,.14),
       ('approach',contact,.012,0.,.52),('wait',contact,.012,0.,.10),
       ('close',contact,capture,0.,.20),('grasp',contact,capture,0.,.12),
       ('lift',contact+[0.,0.,.030],capture,0.,.54),
       ('carry',finish+grip,capture,0.,.86),
       ('rotate',finish+turn(yaw)@grip,capture,yaw,.46),
       ('hold',finish+turn(yaw)@grip,capture,yaw,.40),
       ('unrotate',finish+grip,capture,0.,.46),
       ('restore',contact+[0.,0.,.030],capture,0.,.86),
       ('lower',contact+[0.,0.,.00012],capture,0.,.54),
       ('still',contact+[0.,0.,.00012],capture,0.,.10),
       ('open',contact+[0.,0.,.00012],.012,0.,.20),
       ('retract',contact+[0.,0.,.025],.012,0.,.52),
       ('rest',contact+[0.,0.,.025],.012,0.,.26)]
    return points
class Trial:
    def __init__(self,m,d,site):
        self.m=m;self.d=d;self.site=site;self.yaw=0.;self.gap=.012
        self.arm=Hand(m);self.id=equipment(m);self.tag=key_ids(m);self.t0=d.time
        self.dt=m.opt.timestep
        self.contacts=Counter();self.pen=Counter();self.t=0;self.tape=[];self.states=[];self.peak=[]
        self.contact=[0]*4
        self.iterations=0;self.peak_force=0.;self.buf=np.zeros(6);self.forces=np.zeros(2);self.last_contact=(0,0,0,0)
    def detect(self):
        d=self.d
        left=right=rack=hit=0
        self.forces.fill(0.)
        for n in range(d.ncon):
            c=d.contact[n]
            a,b=self.tag[c.geom1],self.tag[c.geom2]
            event=None
            if a==3 or b==3:
                other=int(a+b)-3
                if other==1:left=1;event='jaw1'
                elif other==2:right=1;event='jaw2'
                elif other==4:rack=1;event='rack'
                else:event='other'
            elif a+b in (5,6)and (a==4 or b==4):hit=1;event='collision'
            if event in ('jaw1','jaw2')and c.efc_address>=0:
                mj.mj_contactForce(self.m,d,n,self.buf)
                self.forces[other-1]+=self.buf[0]
            if event:self.pen[event]=max(self.pen[event],-c.dist)
        self.peak_force=max(self.peak_force,float(self.forces[0]),float(self.forces[1]))
        return (left,right,rack,hit)
    def frame(self,stage,point,angle,pressure):
        d=self.d;m=self.m
        x=d.xpos[self.id];rot=d.xmat[self.id].reshape(3,3)
        p=self.arm.tcp(d)
        v=np.r_[d.time-self.t0,point,angle,pressure,p,self.arm.gap(d),x,d.xquat[self.id],
            degrees(angle_z(rot)),degrees(np.arccos(np.clip(rot[2,2],-1.,1.))),self.contact,
            np.linalg.norm(d.qvel[-6:-3]),np.linalg.norm(d.qvel[-3:])]
        self.tape.append((stage,v))
        self.states.append(np.r_[d.qpos,d.qvel,d.ctrl])
        self.peak.append(dict(self.pen))
    def move(self,name,goal,gap,yaw,secs):
        m,d=self.m,self.d;old=self.site.copy()
        n=round(secs/.02)
        assert abs(.02*n-secs)<1.e-10
        q=round(.02/self.dt)
        assert abs(self.dt*q-.02)<1.e-12
        stats=Counter()
        for k in range(1,n+1):
            t=ease(k/n);phi=self.yaw+t*(yaw-self.yaw);g=self.gap+t*(gap-self.gap)
            u=old+t*(goal-old)
            if name in ('rotate','unrotate'):
                u=BAY+turn(phi-self.yaw)@(old-BAY)
            d.ctrl[self.arm.aids]=self.arm.pose(u,g,phi)
            for j in range(q):
                mj.mj_step(m,d)
                self.contact=self.detect()
                if max(d.solver_niter[:max(1,d.nisland)])>=m.opt.iterations:self.iterations+=1
                a,b,c,h=self.contact
                stats['positive']+=int(self.forces[0]>=.05 and self.forces[1]>=.05)
                stats['clear']+=int(not a and not b and c)
                self.last_contact=self.contact
                if k==n:
                    stats['final_pair']+=a*b*(1-c)
                    stats['final_rest']+=int(not a and not b and c)
                stats['bilateral']+=a*b;stats['rack']+=c;stats['collision']+=h;stats['free']+=a*b*(1-c);stats['n']+=1
            self.frame(name,u,phi,g)
        stats['last_ticks']=q
        self.contacts[name]=dict(stats)
        self.site=goal;self.yaw=yaw;self.gap=gap
        assert abs(d.time-self.t0-.02*len(self.tape))<2e-8
        assert not np.any(d.qfrc_applied)and not np.any(d.xfrc_applied) and np.isfinite(d.qpos).all()
        assert not any(v.number for v in d.warning)
    def state(self,name):
        data=[v for k,v in self.tape if k==name]
        return np.stack(data)
def test(m,dx=0.,dy=0.,bias=0.,yaw=0.,capture=1.30,show=False):
    d,site=start(m)
    tr=Trial(m,d,site)
    for row in targets(aim=DEPOT+np.r_[dx,dy,0]*.001,bias=bias*.001,yaw=radians(yaw),capture=capture*.001):
        tr.move(*row)
        if show:
            v=tr.tape[-1][1]
            print(row[0],np.round(v[10:13]*1000,4),np.round(v[17:19],4),np.round(v[9]*1000,4),tr.contacts[row[0]])
    return tr
if __name__=='__main__':
    selfcheck();t=time.monotonic()
    tr=test(bare(),show=True,yaw=-30.)
    print('maximum_um',{k:round(1e6*v,3)for k,v in tr.pen.items()},'time',time.monotonic()-t)
