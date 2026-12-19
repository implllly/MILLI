"""H229. Free L-key AC-One conditional handover trials. No driver axis, equality constraint, screw actuator, or post-initial state edits.
Reuse H177/H178 stored metrology and released physical start. NOT a continuous visual pipeline.
"""
from free228 import *
import hashlib
from pathlib import Path
def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
from precision.cell import HEAD,LENGTH
from precision.thread import PITCH
from precision.half import Half
from precision.arm import KP,KV
from robot_views import ac_camera_geom
from front_confirm import initialize
from front_layout import fixture,CFG
from collections import defaultdict
from dataclasses import dataclass,asdict
from contextlib import contextmanager
ROOT=Path('experiments/h229')
IPA=Path('experiments/h177/handoff/sequence01')
def read(p):return json.loads(Path(p).read_text())
def dump(p,v):
    with Path(p).open('x')as f:json.dump(v,f,allow_nan=False)
def bound(idx):
    import socket_align as a
    path,h=a.check_source('sequence01')
    assert path==IPA and idx in range(50)
    r=h[idx];assert r['scene']==834700000+idx
    if not r['cleared']:return None
    f=path/r['name'];assert r['file']==sha(f)and r['robust']
    z=a.load(f)
    # No future pose or tool label goes into the estimated target.
    algorithm=a.estimator('profile',r['scene']%5)
    p,g=algorithm(bore=z['bore'].copy(),encoder=z['encoder'].copy(),rgb=z['rgb'].copy(),mount=z['inferred'].copy())
    assert z['projection']<.004 and z['sync']<2e-7
    return z,p,g
def new_cell(z):
    # Validate the same contact geometry as H177 up to the last original geom.
    initialize()
    with fixture('open'):
        clearance=float(z['clearance']);assert abs(clearance-.00007)<1.e-10
        old=Half(start='pick',**dict(CFG,clearance=clearance))
        spec=old.tap;nc=old.cell.m
        tree=ET.fromstring(key_xml(spec.segments,old.dt,spec.solref,len(old.sensor.walls),clearance,
           spec.allowance,spec.clock,old.external_phase,True,.0025,spec.core_sides))
        unmotorize(tree)
        m=mj.MjModel.from_xml_string(ET.tostring(tree,encoding='unicode'))
    m.opt.ccd_iterations=nc.opt.ccd_iterations
    m.opt.ccd_tolerance=nc.opt.ccd_tolerance
    assert m.nq==22 and m.nv==20 and m.ngeom==nc.ngeom+20
    key=equipment(m);m.body('fixture').pos[:]=z['fixture'];m.body('feed').pos[:]=z['feed']
    assert int(m.joint('key_free').qposadr[0])==nc.nq==15
    assert int(m.joint('free').qposadr[0])==8
    for j in range(nc.ngeom):assert m.geom(j).name==nc.geom(j).name
    for name in ('geom_solref','geom_solimp','geom_condim'):
        getattr(m,name)[:nc.ngeom]=getattr(nc,name)
    # Archived H177 starts predate the camera assemblies. Map only the original
    # rows so the newly inserted camera geoms retain their own contact material.
    rows = np.arange(nc.ngeom)
    if z['friction'].shape != nc.geom_friction.shape:
        rows = [i for i in rows if not ac_camera_geom(nc.geom(i).name)]
    if z['friction'].shape != (len(rows), 3):
        raise ValueError("unrecognized H177 friction table")
    m.geom_friction[rows] = z['friction']
    for name in ('geom_pos','geom_quat','geom_solref','geom_solimp','geom_condim','geom_size','geom_type'):
        np.testing.assert_allclose(getattr(m,name)[:nc.ngeom],getattr(nc,name),atol=1.e-11,rtol=0.)
    for name in ('body_mass','body_inertia','body_ipos','body_iquat'):
        np.testing.assert_allclose(getattr(m,name)[:nc.nbody],getattr(nc,name),atol=1.e-11,rtol=0.)
    d=mj.MjData(m)
    d.time=float(z['at'])
    d.qpos[:15]=z['qpos'];d.qvel[:14]=z['qvel'];d.ctrl[:]=z['ctrl']
    d.qacc_warmstart[:14]=z['warm']
    mj.mj_fwdPosition(m,d)
    np.testing.assert_array_equal(d.qpos[:15],z['qpos'])
    np.testing.assert_array_equal(d.qvel[:14],z['qvel'])
    np.testing.assert_array_equal(d.qacc_warmstart[:14],z['warm'])
    assert not any(key in m.geom_bodyid[c.geom]for c in d.contact)
    p=d.body('screw');rot=p.xmat.reshape(3,3)
    np.testing.assert_array_equal(p.xpos+rot[:,2]*HEAD,z['cap'])
    np.testing.assert_array_equal(p.xpos-rot[:,2]*(HEAD+LENGTH),z['tip'])
    assert m.nu==8 and m.neq==0
    return m,d
@dataclass
class Command:
    capture:float=.0013
    length:float=.0175
    angle_deg:float=120.
    initial_engage:float=.00160
    offset_x:float=0.
    offset_y:float=0.
    bias_z:float=0.
    blend:float=0.
    tau:float=1.60
    servo_ms:float=1.
    ff:float=0.
    def grip(self,tip,yaw,side=1):
        return tip+turn(yaw)@np.array([self.length*side,0.,LEG])
def label(m):
    categories=[]
    for i in range(m.ngeom):
        b=m.body(m.geom_bodyid[i]).name;k=m.geom(i).name
        if b=='L_key':tag='tool'
        elif b in ('right_link17','right_link18'):tag='jaw'+str(int(b[-1])-6)
        elif b=='key_holder':tag='holder'
        elif b=='screw':
            tag='socket'if k.startswith('socket')else'floor'if k=='cap'else'root'if k=='shank'else'tooth'
        elif b=='fixture':
            tag='thread'if k.startswith('female')else'wall'if k.startswith(('wall','liner'))else'land'if k.startswith('land')else'other'
        else:tag='other'
        categories.append(tag)
    return categories
def identity(a,b):
    if b=='tool' or a in ('land','thread','wall'):a,b=b,a
    if a=='tool'and b in ('holder','jaw1','jaw2','socket','floor'):return b
    if a in ('root','tooth')and b in ('thread','wall'):return b
    if a=='floor'and b=='land':return 'seat'
    return 'other'
HEADERS=('time','depth_mm','screw_turns','seat_mm','radial_um','key_tilt_deg','key_yaw_deg',
 'screw_tilt_deg','contact_torque_mNm','key_on_screw_N','pad_1_N','pad_2_N','stand_contacts','socket_contacts',
 'floor_contacts','thread_contacts','wall_contacts','land_N','max_niter','other','load_z_N','max_pad_N')
class World:
    def __init__(self,z):
        self.m,self.d=m,d=new_cell(z)
        self.sig=label(m);self.key=equipment(m);self.bolt=m.body('screw').id
        self.arm=Hand(m);self.t0=d.time;self.dt=m.opt.timestep
        self.home=m.body('fixture').pos.copy()
        self.prev=angle_z(d.xmat[self.bolt].reshape(3,3));self.turn=0.
        self.command=z['cmd'].copy();self.yaw=0.;self.gap=float(d.ctrl[-1]+d.ctrl[-2])
        np.testing.assert_allclose(self.arm.pose(self.command,self.gap),d.ctrl,rtol=0.,atol=1.e-11)
        self.peak=defaultdict(float);self.count=Counter();self.n=0
        self.tape=[];self.sensors=[];self.events=[];self.stages=[];self.commands=[]
        self.f=np.zeros(6);self.changed=False
        self.initial=np.r_[d.time,d.qpos,d.qvel,d.ctrl,d.qacc_warmstart]
    def inspect(self):
        m,d=self.m,self.d
        p=d.xpos[self.bolt];q=d.xpos[self.key]
        A=d.xmat[self.bolt].reshape(3,3);B=d.xmat[self.key].reshape(3,3)
        alpha=angle_z(A)
        self.turn+=(self.prev-alpha+pi)%(2*pi)-pi;self.prev=alpha
        tip=p-(HEAD+LENGTH)*A[:,2];cap=p+HEAD*A[:,2]
        depth=self.home[2]-tip[2]
        local=A.T@(cap-q)
        activity=Counter();force=Counter();torque=press=seat=load=0.
        for i,(a,b)in enumerate(d.contact.geom):
            kind=identity(self.sig[a],self.sig[b])
            c=d.contact[i];activity[kind]+=1
            self.peak[kind]=max(self.peak[kind],-float(c.dist)*1e6)
            if kind=='other'and len(self.events)<12:self.events.append((self.n,m.geom(a).name,m.geom(b).name))
            if c.efc_address<0:continue
            mj.mj_contactForce(m,d,i,self.f)
            force[kind]+=float(self.f[0])
            if kind in ('socket','floor','thread','seat'):
                f=(c.frame.reshape(3,3).T@self.f[:3])*(1. if m.geom_bodyid[b]==self.bolt else -1.)
                if kind in ('socket','floor'):
                    torque+=(c.pos[0]-p[0])*f[1]-(c.pos[1]-p[1])*f[0]
                    press-=f[2]
                elif kind=='thread':load+=f[2]
                elif kind=='seat':seat+=f[2]
        it=int(d.solver_niter.max(initial=0))
        self.count['limit']+=int(it>=m.opt.iterations)
        self.count['other']+=int(activity['other']>0)
        self.count['warn']+=int(d.warning.number.any())
        self.n+=1
        self.sensors.append([d.time-self.t0-self.dt,depth*1e3,self.turn/(2*pi),1e3*local[2],1e6*np.linalg.norm(local[:2]),
            degrees(np.arccos(B[2,2].clip(-1,1))),degrees(angle_z(B)),degrees(np.arccos(A[2,2].clip(-1,1))),
            torque*1e3,press,force['jaw1'],force['jaw2'],activity['holder'],activity['socket'],activity['floor'],
            activity['thread'],activity['wall'],seat,it,activity['other'],load,max(force['jaw1'],force['jaw2'])])
    def send(self,target,gap,yaw,interval,ff=0.):
        u=self.arm.pose(target,gap,yaw)
        v=self.arm.pose(self.command,self.gap,self.yaw)
        if ff:u[:6]+=ff*(u[:6]-v[:6])/interval*(np.array(KV[:6])/np.array(KP[:6]))
        assert np.all(u>=self.arm.lo)and np.all(u<=self.arm.hi)
        self.d.ctrl[:]=u
        n=round(interval/self.dt)
        assert abs(self.dt*n-interval)<1e-10
        for _ in range(n):
            mj.mj_step(self.m,self.d);self.inspect()
        assert not np.any(self.d.qfrc_applied)and not np.any(self.d.xfrc_applied)
        self.command=target;self.gap=gap;self.yaw=yaw
        self.commands.append(np.r_[self.n,u])
        if self.n%round(.02/self.dt)==0:
            d=self.d
            self.tape.append(np.r_[self.n,d.time,d.qpos,d.qvel,d.ctrl,d.qacc_warmstart])
    def move(self,stage,seconds,func,interval=.02,ff=0.):
        n=round(seconds/interval);a=self.n
        assert abs(n*interval-seconds)<1e-10
        for i in range(1,n+1):
            x,g,t=func(ease(i/n))
            self.send(x,g,t,interval,ff)
        self.stages.append((stage,a,self.n))
        row=self.sensors[-1]
        print('PHASE',stage,round(self.d.time-self.t0,3),*[round(row[i],5)for i in (1,2,3,4,5,6,7,10,11)],'PEN',
            *[round(self.peak[k],3)for k in ('jaw1','holder','socket','floor','thread','wall')], 'OTHER',self.count['other'],'IT',self.count['limit'],flush=True)
    def straight(self,stage,seconds,goal,gap,phi,dt=.02,ff=0.):
        a=self.command.copy();width=self.gap;theta=self.yaw
        self.move(stage,seconds,lambda t:(a+t*(goal-a),width+t*(gap-width),theta+t*(phi-theta)),dt,ff)
    def save(self,p):
        assert abs(self.d.time-self.t0-self.n*self.dt)<1.e-7
        f=p/'trace.npz'
        with f.open('xb')as stream:
            np.savez_compressed(stream,initial=self.initial,states=np.stack(self.tape),commands=np.stack(self.commands),
                sensors=np.stack(self.sensors),names=HEADERS)
        return dict(trace=sha(f),stages=self.stages,ticks=self.n,peak_um=dict(self.peak),count=dict(self.count),events=self.events)
def pickup(w,c):
    # Only fixed fixture coordinates and the gripper's previous servo reference.
    jaw=c.grip(DEPOT,0.)
    w.straight('rest',.14,w.command,.016,0.)
    w.straight('to_rack',.88,jaw+[0.,0.,.025],.012,0.)
    w.straight('approach',.52,jaw,.012,0.)
    w.straight('wait',.10,jaw,.012,0.)
    w.straight('close',.20,jaw,c.capture,0.)
    w.straight('hold',.12,jaw,c.capture,0.)
    w.straight('lift',.54,jaw+[0.,0.,.030],c.capture,0.)
def place(w,c,pose):
    start=np.r_[pose[:2],.064]
    angle=radians(c.angle_deg);dt=c.servo_ms*.001
    w.straight('transfer',.9,c.grip(start,0.),c.capture,0.)
    w.move('index',1.,lambda t:(c.grip(start,angle*t),c.capture,angle*t),dt,c.ff)
    offset=np.r_[c.offset_x,c.offset_y,c.bias_z]
    lift=pose[:3]+offset
    w.straight('hover',.38,c.grip(lift,angle),c.capture,angle,dt,c.ff)
    w.straight('level',.20,c.grip(lift,angle),c.capture,angle,dt)
    tip=lift-np.r_[0.,0.,.0025+c.initial_engage]
    w.straight('insert',.66,c.grip(tip,angle),c.capture,angle,dt,c.ff)
    w.straight('seat',.18,c.grip(tip,angle),c.capture,angle,dt)
    return tip,angle
def screw(w,c,tip,angle,goal,fraction=.5,side=1):
    dt=c.servo_ms*.001
    def cmd(t):
        phi=angle-2*pi*fraction*t
        drift=(goal-tip[:2])*c.blend*t
        return c.grip(tip+np.r_[drift,-PITCH*fraction*t],phi,side),c.capture,phi
    w.move('turn',c.tau,cmd,dt,c.ff)
    w.straight('settled',.2,*cmd(1.),dt)
    return cmd(1.)
def pilot(tag,idx,c,mode='swing'):
    idx=int(idx)
    assert tag.isalnum()
    z,pose,goal=bound(idx)
    p=ROOT/tag/f'{idx:03}';p.mkdir(parents=True,exist_ok=False)
    source=IPA/f'{idx:03}.npz'
    dump(p/'config.json',dict(task=mode,idx=idx,scene=int(z['scene']),knobs=asdict(c),module=sha(__file__),
        actuator=sha('free228.py'),state=sha(source),pose=pose.tolist(),goal=goal.tolist()))
    t=time.monotonic();w=World(z)
    pickup(w,c)
    tip,angle=place(w,c,pose)
    if mode=='swing':screw(w,c,tip,angle,goal)
    out=w.save(p);out['config']=sha(p/'config.json');out['seconds']=time.monotonic()-t
    dump(p/'done.json',out)
    print('DONE',tag,idx,out['count'],round(out['seconds'],2))
if __name__=='__main__':
    pilot(sys.argv[1],sys.argv[2],Command(**(json.loads(sys.argv[3])if len(sys.argv)>3 else{})))
