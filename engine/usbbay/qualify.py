"""Terminal acceptance based entirely on contacts and coordinates, with a fresh joint replay.
The criteria are simulation screening limits. No USB protocol transactions or hardware tests.
"""
from runtime_paths import native_name
import hashlib,json,sys
from .workcell import Live,plan,label,BOARD,ct,OUT,mj,np,Rot
def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest()
class Witness:
 width=56
 def __init__(self,s):
    self.s=s;m=s.m;c=s.c
    code=self.code=np.array(list(map(label,s.names)),np.int32)
    for k in np.flatnonzero(m.geom_contype==BOARD):
        if m.body(m.geom_bodyid[k].item()).name=='target':code[k]=90
    if c.invert and c.item=='c':
        mask=(code>=1)&(code<=16);code[mask]=17-code[mask]
    self.back=m.joint('compression').qposadr.item()if c.block_k else -1
    self.formed=getattr(c,'shield',None)=='formed4'
    if self.formed:self.width=64
    self.library=OUT.parent/(native_name('formed') if self.formed else native_name('witness'))
    f=self.fn=getattr(ct.CDLL(str(self.library.absolute())),'formed_witness'if self.formed else'witness')
    f.argtypes=[ct.c_void_p]*3+[ct.c_int,ct.c_void_p,ct.c_int,ct.c_int];f.restype=ct.c_int
 def interval(self,v):
    assert v.ndim==2 and v.shape[1]==self.width and v.flags.c_contiguous and v.dtype==np.float64
    r=self.fn(self.s.m._address,self.s.d._address,self.code.ctypes.data,len(v),v.ctypes.data,self.s.j,self.back)
    if r!=0:raise RuntimeError('numerical or external loading fault: %d'%r)
def frame(s,v):
    return (v[:,1:4]*1.e3-s.c.origin)@s.c.R
def axis(s,size):
    m=np.tile(s.c.R,(size,1,1))
    if s.c.invert:m=m@np.diag([1.,-1.,-1.])
    return m
def grade(s,r):
    c=s.c;dt=s.m.opt.timestep;n=round(.2/dt);z=r[-n:]
    xyz=frame(s,r);p=xyz[-n:]
    # Coordinates relative to the retracting rear insert. A wedged plug on the tongue will fail.
    depth=p[:,0]-z[:,8]*1000.
    att=Rot.from_quat(np.roll(z[:,4:8],-1,axis=1)).as_matrix()
    rot=Rot.from_matrix(axis(s,len(z)).transpose(0,2,1)@att).magnitude()*180./np.pi
    def pair(i):
        x=r[r[:,i].argmax()]
        return [s.names[int(a)]for a in x[i+1:i+3]] if x[i]>.0000001 else []
    # Carry from first real bilateral lift to first correct depth AND rear bearing.
    gripping=r[:,9:11].min(1)>.005
    lifted=(xyz[:,2]>4.)&(r[:,21]<.0005)
    known_depth=xyz[:,0]-1000.*r[:,8]
    k=np.flatnonzero((r[:,16]>.02)&(known_depth>=c.depth-.03))
    a=np.flatnonzero(gripping&lifted)
    start=int(a[0])if len(a)else len(r)
    end=int(k[0])if len(k)else len(r)
    misses=int((~gripping[start:end]).sum())
    f=z[:,32:32+s.bitcount].min(0)
    d=(s.tip_pose()-s.pose()[:3])
    h=min(round(.005/dt),len(r))
    total=np.r_[0.,np.cumsum(r[:,16])]
    info=dict(item=c.item,elapsed_s=float(len(r)*dt),ticks=len(r),dt=float(dt),contact_count=int(np.sum(f>.005)),
        desired_contacts=int(s.bitcount),pin_minimum_N=f.tolist(),wrong_pair_N=float(r[:,15].max()),
        unplanned_robot_N=float(r[:,11].max()),forbidden=pair(12),fixture_N=float(r[:,48].max()),fixture_pair=pair(49),
        depth_range_mm=[float(depth.min()),float(depth.max())],depth_target_mm=c.depth,
        max_lateral_mm=float(np.linalg.norm(p[:,1:],axis=1).max()),raw_depth_mm=float(p[-1,0]),
        at_stop_N=float(z[:,16].min()),stop_peak_N=float(r[:,16].max()),
        max_average5_stop_N=float(((total[h:]-total[:-h])/h).max()),detent_min_N=z[:,17:19].min(0).tolist(),
        rotation_deg=float(rot.max()),jaw_separation_from_part_mm=float(np.linalg.norm(d)),pad_residual_N=float(z[:,9:11].max()),
        max_backing_travel_mm=float(np.abs(r[:,8]).max()*1e3),peak_jaw_N=float(r[:,9:11].max()),
        max_all_um=float(r[:,22].max()),worst_pair=pair(22),max_internal_um=float(r[:,25].max()),internal_pair=pair(25),
        max_signal_um=float(r[:,28].max()),max_iterations=int(r[:,30].max()),duration_carried_s=float(len(a)*dt),
        unsupported_ticks=misses,vertical_lift_mm=float(xyz[:,2].max()),settled_um=float(np.ptp(p,axis=0).max()*1000),
        shell_to_tongue_N=float(r[:,54].max()),insert_to_tongue_N=float(r[:,55].max()),
        shield_to_land_N=float(r[:,53].max()))
    pickup=start<end and info['vertical_lift_mm']>9.
    info.update(pick_tick=start if len(a) else None, stop_tick=end if len(k) else None,
                diagnostics=dict(carry=bool(pickup and len(a)*dt>=.25 and not misses)))
    tests=dict(pickup=pickup,
        retained=info['at_stop_N']>.02 and min(info['detent_min_N'])>.01,
        contacts=info['contact_count']==s.bitcount and info['wrong_pair_N']<.0005,
        depth=float(abs(depth-c.depth).max())<.040,alignment=info['max_lateral_mm']<.18 and info['rotation_deg']<1.5,
        released=info['jaw_separation_from_part_mm']>20. and info['pad_residual_N']<.0001,
        stationary=len(r)>=n and info['settled_um']<20.,
        no_strike=max(info['unplanned_robot_N'],info['fixture_N'])<.001,
        force=info['stop_peak_N']<(20. if c.item=='c'else 35.)and info['peak_jaw_N']<60.,
        travel=info['max_backing_travel_mm']<.19,
        resolution=info['max_internal_um']<=40. and info['max_signal_um']<25. and info['max_all_um']<100.,
        solver=info['max_iterations']<s.m.opt.iterations)
    if getattr(c,'shield',None)=='formed4':
        assert z.shape[1]==64
        info.update(shield='formed4',rear_spring_N=z[:,56:60].min(0).tolist(),ramp_max_N=r[:,60:64].max(0).tolist())
        tests.update(isolated=info['shield_to_land_N']<.0001,backed=min(info['rear_spring_N'])>.005)
    info['checks']={k:bool(x)for k,x in tests.items()}
    info['pass']=all(info['checks'].values())
    info['fails']=[k for k,v in tests.items()if not v]
    return info
def play(s,meter,command,dwell):
    m=s.m;d=s.d
    if command.shape!=(len(dwell),8)or not np.array_equal(command[:,6],command[:,7]):raise ValueError('command shape')
    if np.any(~np.isfinite(command))or not np.all((command>=m.actuator_ctrlrange[s.active,0])&(command<=m.actuator_ctrlrange[s.active,1])):
        raise ValueError('actuator command')
    if not np.issubdtype(dwell.dtype,np.integer)or np.any(dwell<1)or dwell.sum()*m.opt.timestep>15.:raise ValueError('time')
    r=np.zeros((dwell.sum(),meter.width));idx=0
    for u,h in zip(command,dwell):
        d.ctrl[s.active]=u
        meter.interval(r[idx:idx+h]);idx+=h
    return r
def verify(tag):
    planfile=OUT/(tag+'-plan.json');inp=OUT/(tag+'-drive.npz')
    orig=json.loads((OUT/(tag+'-meter.json')).read_text())
    assert digest(inp)==orig['drive_sha']
    c=plan(**json.loads(planfile.read_text())['model']);s=Live(c);w=Witness(s)
    z=np.load(inp);assert z['time_step']==s.m.opt.timestep
    r=play(s,w,z['command'],z['dwell'])
    np.testing.assert_array_equal(s.d.qpos,z['terminal']);np.testing.assert_array_equal(s.d.qvel,z['terminal_vel'])
    v=grade(s,r)
    v.update(source=tag,drive_sha=digest(inp),plan_sha=digest(planfile),state_error=0.,
             observer=digest(w.library),mujoco=mj.__version__)
    with (OUT/(tag+'-witness.npz')).open('xb') as f:np.savez_compressed(f,observations=r)
    with (OUT/(tag+'-qualified.json')).open('x')as f:json.dump(v,f,allow_nan=False,indent=2)
    print(tag,v['pass'],v['fails'],v['contact_count'],v['max_internal_um'],v['depth_range_mm'],flush=True)
if __name__=='__main__':
    for t in sys.argv[1:]:verify(t)
