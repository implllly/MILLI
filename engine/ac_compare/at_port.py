"""Observe the same unmodified pickup prefix up to the port. No insertion command and no episode score."""
from ac_compare.front import open_cell,VIEWS,CELLS
from precisionbench.ethernet import nominal
from precisionbench.core import hash_array
from ethernet.export import Frame,matrix
from scipy.spatial.transform import Rotation as R
from dataclasses import asdict
from pathlib import Path
import hashlib,json,sys,numpy as np,mujoco as mj,time
def h(f):return hashlib.sha256(Path(f).read_bytes()).hexdigest()
def read(f):return json.loads(Path(f).read_text())
def save(f,a):
    with f.open('x')as fp:json.dump(a,fp,allow_nan=False,indent=2)
def prefix(f,c,base):
    with np.load(f,allow_pickle=False)as z:u=z['actions'];t=json.loads(str(z['report']))
    assert u.shape==(271,8)and t['action_sha256']==hash_array(u)
    assert t['config']['protocol']['command']=='pose_base' and t['config']['protocol']['hz']==50
    assert t['config']['options']==dict(arm='ac',precision='full',layout='fixture')
    old=nominal('ac','full','fixture',t['seed'])
    assert not old.flip and old.beta==c.beta
    z=c.H@old.H.T
    v=u[:148].copy()
    x=(v[:,:3]+base-old.center()*.001)@z.T+c.center()*.001-base
    q=R.from_matrix(z@R.from_quat(v[:,3:7]).as_matrix()).as_quat()
    np.testing.assert_allclose((x+base-c.center()*.001)@c.H,(v[:,:3]+base-old.center()*.001)@old.H,rtol=0.,atol=1.e-13)
    np.testing.assert_allclose(c.H.T@R.from_quat(q).as_matrix(),old.H.T@R.from_quat(v[:,3:7]).as_matrix(),rtol=0.,atol=1.e-13)
    if c.flip:
        # Choose opposing fingers before pickup. Do not turn the plug, cable, or wrist in transit.
        q=R.from_matrix(R.from_quat(q).as_matrix()@np.diag([-1.,-1.,1.])).as_quat()
        for j in range(1,len(q)):
            if q[j-1]@q[j]<0:q[j]*=-1.
    y=np.c_[x,q,v[:,7]]
    return y,t,z
def capture(layout,path,dest):
    dest=dest/layout;dest.mkdir(exist_ok=False,parents=True)
    seed=305003;t0=time.monotonic();e=open_cell(layout,'proprio','pose_base',271,50)
    try:
        x,_=e.reset(seed=seed)
        a=e.a;v=a.m;d=a.d;r=a.r
        u,origin,rot=prefix(path,a.c,e.base)
        assert [v.actuator(i).name for i in range(v.nu)]==['target/'+v.joint(i).name for i in range(8)]
        assert v.joint(0).name=='left_j1'
        assert {v.cam(j).name for j in range(v.ncam)}==set(VIEWS) and v.nq==80 and v.ngeom==187
        assert origin['seed']==seed and abs(v.opt.timestep-2.5e-5)<1.e-14
        assert not e.ended and e.idx==0 and not a.contacts()
        manifest=dict(layout=layout,version=h(__file__),installation=h('ac-left.json'),source=h(path),
            setup=asdict(a.c),seed=seed,transform=rot.tolist(),profile=e.protocol.observation,
            command=e.protocol.command,hz=e.protocol.hz,period_us=v.opt.timestep*1.e6,frames={})
        print(layout,'initial',a.pose(),r.xyz(d),flush=True)
        for j,g in enumerate(u):
            obs,reward,done,over,info=e.step(g)
            assert not done and not over and not info and reward==0.,(e.fault,j)
        assert not e.ended and e.idx==148
        seq=e.s.seq
        stamp=np.asarray([a[0]for a in seq]);q=np.asarray([a[2]for a in seq]);targets=np.asarray([a[4]for a in seq])
        v0=np.asarray([a[3]for a in seq]);pos=np.asarray([a[8]for a in seq]);meters=e.s.meter.signal()
        np.testing.assert_allclose(stamp,np.arange(593)*.005,atol=1.e-9,rtol=0.)
        assert meters.shape==(118400,32) and len(q)==593
        # Each high-level setpoint is reached by the low-level command. No direct state assignment.
        points=[];check=mj.MjData(v)
        for j in range(4,len(q),4):
            check.qpos[:8]=targets[j];mj.mj_forward(v,check);points.append(r.xyz(check)*.001-e.base)
        err=np.linalg.norm(np.asarray(points)-u[:,:3],axis=1)*1000.
        k=dest/'trace.npz';np.savez_compressed(k,t=stamp,q=q,velocity=v0,ctrl=targets,commands=u,part=pos,measurement=meters)
        manifest.update(trace=h(k),terminal_sim_s=float(stamp[-1]),steps=e.idx,ticks=len(meters),tcp_error_mm=float(err.max()),
            min_margin_deg=float(np.degrees(np.minimum(targets[:,:6]-v.jnt_range[:6,0],v.jnt_range[:6,1]-targets[:,:6]).min())),
            observation_s=float(obs['time_s'][0]),nominal_port_mm=a.c.target().tolist(),plug_relative_mm_deg=pos[-1].tolist(),
            clamp_N=meters[-1,15:17].tolist(),nearest_contacts=sorted(e.s.bad),peak_arm_obstacle=float(meters[:,17:19].max()),
            joint_motion_deg=float(np.degrees(np.abs(np.diff(targets[:,:6],axis=0)).sum())),end='at_port_no_insertion')
        print(layout,'at port',manifest['plug_relative_mm_deg'],manifest['clamp_N'],manifest['nearest_contacts'],manifest['tcp_error_mm'],flush=True)
        save(dest/'record.json',manifest)
    finally:e.close()
def photos(layout,root,w,spp,threads,shots):
    where=root/layout;d=read(where/'record.json')
    assert h(where/'trace.npz')==d['trace']and d['installation']==h('ac-left.json')
    a=open_cell(layout,'proprio','pose_base',271,50)
    try:
        a.reset(seed=d['seed']);e=Frame(a.a,w,spp,threads)
        try:
            data=np.load(where/'trace.npz')
            for t in shots:
                idx=int(t[:-1]);name={'h':'head','w':'left_wrist','r':'right_wrist'}[t[-1]]
                f=where/f'{t}.png';meta=e.capture(data['q'][idx],name,f)
                save(f.with_suffix('.json'),dict(**meta,trace=d['trace'],state=hash_array(data['q'][idx]),
                     stamp=float(data['t'][idx]),layout=layout))
                print(layout,t,name,f,round(meta['seconds'],2),flush=True)
        finally:e.close()
    finally:a.close()
if __name__=='__main__':
    op,layout,root,*args=sys.argv[1:]
    if op=='prefix':capture(layout,Path(args[0]),Path(root))
    else:photos(layout,Path(root),*map(int,args[:3]),args[3:])
