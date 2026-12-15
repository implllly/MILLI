"""Articulated L key on a four-axis compliant simulation carriage.
Only the key has motor inputs. The screw is unconstrained and gets no applied
force/torque, position target, weld, pitch coupling or overwritten state.
The carriage is a separate tool fixture, not an AC-One arm or human.
"""
import xml.etree.ElementTree as ET
from math import pi,sin,cos,sqrt
from pathlib import Path
import numpy as np
import mujoco as mj
from .cell import model_xml,Cell,HEAD,LENGTH
from .tapped import Tap
from .arm import _add,Arm
from .surface import surface

def six(af,z):
    r=af/sqrt(3)
    return np.array([[r*cos(i*pi/3),r*sin(i*pi/3),z] for i in range(6)])

def key_xml(segments,dt,tau,walls,clearance,allowance,clock,phase,supply,key_af=.00250,core_sides=0):
    r=ET.fromstring(model_xml(fingers='stl',thread=segments,phase=phase,walls=walls,dt=dt,
         clearance=clearance,tap=Tap(segments,allowance,clock,True,.32,tau,core_sides),supply=supply))
    # Constraint memory for many contacting flank pairs. Grow the arena only, not the contact count.
    _add(r,'size',memory='64M')
    root=r.find('worldbody')
    key=_add(root,'body',name='L_key',pos=(0,0,0),gravcomp=1)
    for i in range(4):
        axis=np.eye(3)[i] if i<3 else np.array([0.,0.,1.])
        _add(key,'joint',name='driver_'+['x','y','z','yaw'][i],type='slide' if i<3 else 'hinge',
              axis=axis,armature=.0004 if i<3 else .0000004,damping=0)
    common=dict(type='mesh',density=7850,solref=(tau,1.),solimp='.995 .999 .00005',
                friction='.28 .00001 .00001',rgba='.17 .19 .22 1',group=3)
    asset=r.find('asset')
    def prism(tag,bottom,top):
        _add(asset,'mesh',name=tag,vertex=np.vstack([bottom,top]).ravel())
        _add(key,'geom',name=tag,mesh=tag,**common)
    prism('key_chamfer',six(key_af-.00036,0),six(key_af,.00024))
    prism('key_short',six(key_af,.00024),six(key_af,.012))
    # Swept 90-degree bend. Cross sections remain hexagonal, no overlapping masses.
    offset=six(key_af,0)
    def ring(t):
        ctr=np.array([.003*(1.-cos(t)),0,.012+.003*sin(t)])
        mat=np.array([[cos(t),0.,sin(t)],[0.,1.,0.],[-sin(t),0.,cos(t)]])
        return ctr+offset@mat.T
    sections=[ring(t) for t in np.linspace(0,np.pi/2,10)]
    for i in range(9):prism(f'bend{i}',sections[i],sections[i+1])
    prism('key_long',sections[-1],sections[-1]+[.034,0.,0.])
    _add(key,'site',name='driver_tip',pos=(0.,0.,0.),size=.00015)
    return ET.tostring(r,encoding='unicode')

class Driver:
    def __init__(self,env,*,af=.0025,key_error=(0.,0.,0.,0.)):
        cell=env.cell
        spec=env.tap
        self.dt=dt=env.dt
        wall_count=len(env.sensor.walls)
        self.source=cell
        assert len(cell.shafts)==23*spec.segments+1
        self.m=m=mj.MjModel.from_xml_string(key_xml(spec.segments,dt,spec.solref,
            wall_count,env.clearance,spec.allowance,spec.clock,env.external_phase,env.start=='pick',af,spec.core_sides))
        m.opt.ccd_iterations=cell.m.opt.ccd_iterations
        m.opt.ccd_tolerance=cell.m.opt.ccd_tolerance
        self.d=d=mj.MjData(m)
        self.arm=Arm(m)
        self.sid=m.body('screw').id
        self.hid=m.body('fixture').id
        self.kid=m.body('L_key').id
        self.cap=m.geom('cap').id
        self.shafts=frozenset([m.geom('shank').id]+[g for g in range(m.ngeom) if m.geom(g).name.startswith('helix')])
        self.keyids=frozenset(g for g in range(m.ngeom) if m.geom_bodyid[g]==self.kid)
        self.sockets=frozenset(m.geom('socket%d'%j).id for j in range(6))
        self.female=frozenset(g for g in range(m.ngeom) if m.geom(g).name.startswith('female'))
        self.bolt=frozenset(g for g in range(m.ngeom) if m.geom_bodyid[g]==self.sid)
        self.collar=frozenset(g for g in range(m.ngeom) if m.geom(g).name.startswith('land'))
        self.q=int(m.joint('free').qposadr[0])
        self.k=int(m.joint('driver_x').qposadr[0])
        self.v=int(m.joint('driver_x').dofadr[0])
        self.sv=int(m.joint('free').dofadr[0])
        assert self.q==cell.q and self.k==cell.m.nq and self.v==cell.m.nv
        # This transfer is performed before any driver command. Robot and screw
        # state are copied without any transformation or re-centering.
        self.target=cell.target.copy()
        m.body_pos[self.hid]=self.target
        assert cell.m.ngeom+len(self.keyids)==m.ngeom
        for gn in ('geom_condim','geom_friction','geom_solref','geom_solimp'):
            getattr(m,gn)[:cell.m.ngeom]=getattr(cell.m,gn)
        for j in range(cell.m.ngeom):
            assert cell.m.geom(j).name==m.geom(j).name
        assert np.allclose(m.geom_pos[:cell.m.ngeom],cell.m.geom_pos,rtol=0,atol=1.e-11)
        assert np.allclose(m.geom_quat[:cell.m.ngeom],cell.m.geom_quat,rtol=0,atol=1.e-11)
        d.time=cell.d.time
        d.qpos[:self.k]=cell.d.qpos
        d.qvel[:self.v]=cell.d.qvel
        d.qacc_warmstart[:self.v]=cell.d.qacc_warmstart
        d.ctrl[:]=cell.d.ctrl
        self.begin=d.time
        # Introduce the new, unladen fixture above the workpiece.
        h,tip,n=cell.pose()
        cap=h+HEAD*n
        self.alpha=np.arctan2(cell.d.xmat[self.sid,3],cell.d.xmat[self.sid,0])
        d.qpos[self.k:]=np.r_[cap+[0.,0.,.0025],self.alpha]+np.asarray(key_error)
        mj.mj_forward(m,d)
        assert np.array_equal(d.qpos[:self.k],cell.d.qpos)
        assert np.array_equal(d.qvel[:self.v],cell.d.qvel)
        assert not any(g in self.keyids or j in self.keyids for g,j in d.contact.geom)
        self.initial_cap=cap.copy()
        self.initial_depth=self.target[2]-tip[2]
        self.initial_key=d.qpos[self.k:].copy()
        self.f=np.zeros(6)
        self.start_screw=self.alpha
        self.turn=0.
        self.trace=[]
        self.tau_clip=0.
        self.commands=0
        self.peak=0.
        self.unexpected=False
        self.warnings=False
        self.contact_ticks=0
        self.flank_ticks=0
        self.peak_by_pair={k:0. for k in ('tool_socket','tool_floor','tooth_female',
            'root_female','shaft_liner','shaft_wall','cap_land','other')}
        self.peak_at={k:None for k in self.peak_by_pair}
        self.root=m.geom('shank').id
        self.liner=frozenset(g for g in range(m.ngeom) if m.geom(g).name.startswith('liner'))
        self.wall=frozenset(g for g in range(m.ngeom) if m.geom(g).name.startswith('wall'))
        self.max_solver_iterations=0
        self.limit_steps=0
    def inspect(self,torque):
        m,d=self.m,self.d
        h=d.xpos[self.sid]
        R=d.xmat[self.sid].reshape(3,3)
        n=R[:,2]
        tip=h-(LENGTH+HEAD)*n
        cap=h+HEAD*n
        alpha=np.arctan2(R[1,0],R[0,0])
        self.turn+=(self.alpha-alpha+np.pi)%(2*np.pi)-np.pi
        self.alpha=alpha
        depth=self.target[2]-tip[2]
        q=np.r_[d.xpos[self.kid],self.pre_yaw]
        gap=np.linalg.norm((q[:3]-cap)[:2])
        entry=(cap[2]-q[2])
        warning=bool(np.any(d.warning.number))
        self.warnings|=warning
        current=-float(d.contact.dist.min(initial=0.))
        self.peak=max(self.peak,current)
        pair=flank=unexpected=0
        keytau=0.;seat=0
        it=int(d.solver_niter.max(initial=0))
        self.max_solver_iterations=max(it,self.max_solver_iterations)
        self.limit_steps+=int(it>=m.opt.iterations)
        seat_z=0.
        gaps=d.contact.dist
        for i,(a,b) in enumerate(d.contact.geom):
            g,external=(a,b) if a in self.bolt else (b,a)
            if external in self.keyids and g in self.sockets:tag='tool_socket'
            elif external in self.keyids and g==self.cap:tag='tool_floor'
            elif external in self.female and g in self.shafts:tag='root_female' if g==self.root else 'tooth_female'
            elif external in self.wall and g in self.shafts:tag='shaft_wall'
            elif external in self.liner and g in self.shafts:tag='shaft_liner'
            elif external in self.collar and g==self.cap:tag='cap_land'
            else:tag='other'
            if -gaps[i]>self.peak_by_pair[tag]:
                self.peak_by_pair[tag]=float(-gaps[i])
                self.peak_at[tag]=[float(d.time-self.begin-self.dt),m.geom(a).name,m.geom(b).name]
            if a in self.keyids or b in self.keyids:
                g,sign=(b,1.) if a in self.keyids else (a,-1.)
                if g in self.sockets or g==self.cap:
                    mj.mj_contactForce(m,d,i,self.f)
                    if self.f[0]>1.e-6:
                        pair+=int(g in self.sockets)
                        con=d.contact[i]
                        f=(con.frame.reshape(3,3).T@self.f[:3])*sign
                        keytau+=(con.pos[0]-h[0])*f[1]-(con.pos[1]-h[1])*f[0]
                else:unexpected+=1
            elif a in self.female or b in self.female:flank+=1
            elif tag=='cap_land':
                mj.mj_contactForce(m,d,i,self.f)
                if self.f[0]>1.e-6:
                    seat+=1
                    f=d.contact[i].frame.reshape(3,3).T@self.f[:3]
                    seat_z+=(1. if b==self.cap else -1.)*f[2]
        self.contact_ticks+=int(pair>0)
        self.flank_ticks+=int(flank>0)
        self.unexpected|=bool(unexpected)
        self.trace.append([d.time-self.begin-self.dt,self.turn/(2*np.pi),depth*1000,1000*entry,gap*1000,
              np.degrees(np.arccos(n[2].clip(-1,1))),(self.initial_key[-1]-q[-1])/(2*np.pi),
              torque*1000,keytau*1000,current*1e6,pair,flank,seat,unexpected,d.ncon,seat_z,it])
        return depth,entry
