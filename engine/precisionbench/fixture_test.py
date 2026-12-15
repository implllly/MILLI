"""Mechanical regression tests. Recorded joint servos or open-loop neutral commands only."""
from pathlib import Path
import json,sys,time
import numpy as np
from . import ProtocolSpec,make,Invoke,Harness,replay,ICSP,USB_A,USB_C,USB_C2
from .core import fingerprint
from .servo import public
from .adapters import describe,packet

DIR=Path('experiments/shared')
TASK={'i':ICSP,'a':USB_A,'c':USB_C,'f':USB_C2}
def neutral(o,q='joint'):
    if q=='joint':return np.r_[o['target_q'],o['target_gripper']]
    return np.r_[np.zeros(6),o['target_gripper']]
def limits(task,tag):
    ts=time.monotonic()
    for command in ['delta_tool','delta_base','pose_base','joint']:
        p=ProtocolSpec(observation='proprio',cameras=(),command=command,hz=50,horizon=3)
        env=make(TASK[task],p,layout='jitter',precision='screen')
        try:
            a,_=env.reset(seed=105)
            assert 'plug'not in a and 'socket'not in a
            m,d=env.a.m,env.a.d;active=env.a.active
            assert not a['q'].flags.writeable
            u=neutral(a,command)
            if command=='pose_base':u=np.r_[a['tcp'],a['target_gripper']]
            if command.startswith('delta'):u[0]=.0008;u[2]=.0002;u[4]=-.002
            if command=='joint':u[2]+=.0001
            q=d.ctrl.copy()
            try:env.report();raise AssertionError('leaked metrics')
            except RuntimeError:pass
            prev=a['tcp'].copy()
            for bad in (np.zeros(5),np.full_like(u,np.nan),np.full_like(u,23.)):
                try:env.step(bad);raise AssertionError('bad command accepted')
                except ValueError:pass
            assert d.time==0. and np.array_equal(q,d.ctrl)
            for k in range(3):
                b,v,t,tr,w=env.step(u)
                assert not v and not w and not t and tr==(k==2)
                assert abs(b['time_s'][0]-.02*(k+1))<1.e-10
                if k==0 and command.startswith('delta'):
                    from scipy.spatial.transform import Rotation as R
                    ax=R.from_quat(prev[3:]).as_matrix()if command=='delta_tool'else np.eye(3)
                    np.testing.assert_allclose(env.servo.forward(d.ctrl[env.servo.arm])[0],prev[:3]+ax@u[:3],atol=2.e-8)
            assert not env.report()['strict']
            np.testing.assert_array_equal(d.ctrl[8:16] if active.start==0 else d.ctrl[:8],q[8:16]if active.start==0 else q[:8])
            c,_=env.reset(seed=105);assert fingerprint(c)==fingerprint(a)
            print(task,command,'ok',round(time.monotonic()-ts,2),flush=True)
        finally:env.close()
def source(k):
    parts={'cellE':('i','screen','nominal'),'see01':('i','screen','nominal'),
        'Arlog01':('a','full','nominal'),'Arlog02':('a','convergence','nominal'),
        'Cllog01':('c','screen','nominal'),'Cllog02':('c','full','nominal'),
        'Clinv01':('c','screen','inverted'),'Clinv02':('c','full','inverted'),
        'Aguard01':('a','full','inverted'),'Aguard02':('a','convergence','inverted')}
    for i in range(1,13):
        parts[f'F{i:02}']=('f','screen'if i in [1,4]else 'convergence'if i in [3,6,11,12]else 'full',
                             'inverted'if i in [4,5,6,10,12]else 'nominal')
    task,level,variant=parts[k]
    if task=='i':
        folder=Path('experiments/tht/dynamic')/k
        meta=json.loads((folder/'info.json').read_text())
        z=np.load(folder/'trace.npz');u=z['commands'];q=z['qpos'][-1]
        config=meta['model'];rate=1000
    else:
        path=Path('experiments/usbbay/rollout');config=json.loads((path/(k+'-plan.json')).read_text())['model']
        z=np.load(path/(k+'-drive.npz'));rate=800;n=z['dwell']
        steps=np.rint(n*z['time_step']*rate).astype(int)
        assert np.allclose(n*z['time_step']*rate,steps)
        u=np.repeat(z['command'],steps,axis=0);q=z['terminal']
    return task,level,variant,config,rate,np.array(list(map(public,u))),q

class Tape:
    def __init__(self,u):self.u=u
    def reset(self):self.n=0
    def act(self,o):
        i=self.n;self.n+=24
        return self.u[i:i+24]
def recorded(name,tag):
    from dataclasses import asdict
    task,level,variant,config,hz,u,q=source(name)
    p=ProtocolSpec(observation='proprio',cameras=(),command='joint',hz=hz,horizon=len(u),maximum_chunk=24)
    e=make(TASK[task],p,precision=level,variant=variant)
    assert asdict(e.c)==config,(asdict(e.c),config)
    dst=DIR/(tag+'-'+name+'.npz')
    with Harness(e,Tape(u))as h:
        info=h.run(142,save=dst)
        np.testing.assert_array_equal(e.a.d.qpos,q)
        print(name,'fresh joint run',info['metrics']['strict'],info['metrics']['detail']['fails'],info['steps'],info['sim_wall_s'],flush=True)
    print(name,'replay',replay(dst),flush=True)
def start(task,tag):
    p=ProtocolSpec(observation='state',cameras=(),command='joint',hz=50,horizon=2,start='handoff')
    env=make(TASK[task],p,layout='jitter',precision='screen')
    starts=[]
    try:
        for seed in (5201,5202,5203):
            a,_=env.reset(seed=seed)
            assert env.presteps>0 and abs(a['time_s'][0])<1.e-12
            for t in range(2):
                a,re,term,trunc,info=env.step(neutral(a))
                assert not term and not info and not re
            v=env.report();assert not v['strict']
            starts.append(v['start_part_mm_deg'])
            print(task,seed,v['prefix_steps'],np.round(starts[-1],4),flush=True)
        assert np.min(np.linalg.norm(np.diff(starts,axis=0)[:,:3],axis=1))>.05
        (DIR/(tag+'-'+task+'-handoff.json')).write_text(json.dumps(starts))
    finally:env.close()
def rgb(task,tag):
    side='right_wrist'if task=='a'else 'left_wrist'
    p=ProtocolSpec(observation='rgb_proprio',cameras=('head',side),width=192,command='joint',stride=2,hz=50,horizon=2,samples=3,render_threads=3)
    env=make(TASK[task],p,layout='fixture',precision='screen')
    key=describe(env,side);assert key.wrist==side and key.task==TASK[task]
    dst=DIR/(tag+'-'+task+'-views.npz')
    with Harness(env,neutral)as h:
        a=h.reset(901);d=env.a.d
        assert set(a['images'])==set(p.cameras)
        assert packet(a,side)['observation/state'].shape==(8,)
        from PIL import Image
        for k,x in a['images'].items():
            assert x.std()>8 and x.shape==(144,192,3)
            Image.fromarray(x).save(DIR/(tag+'-'+task+'-'+k+'.png'))
        b,*_=h.tick()
        assert b['exposure_s'][0]==0. and not np.shares_memory(a['images']['head'],b['images']['head'])
        c,*_=h.tick()
        assert c['exposure_s'][0]>.03 and h.done
        r=env.report()
        print('views',task,key.calibration_sha256,flush=True)
        # Image rendering cannot touch the live integration state.
        from dataclasses import replace
        e=make(TASK[task],replace(p,observation='proprio',cameras=()),precision='screen')
        with Harness(e,neutral)as j:assert j.run(901)['metrics']==r
        rec=h.run(901,save=dst);assert r==rec['metrics']
    for flag in (False,True):print(task,flag,replay(dst,render=flag),flush=True)
if __name__=='__main__':
    DIR.mkdir(exist_ok=True);globals()[sys.argv[1]](sys.argv[2],sys.argv[3])
