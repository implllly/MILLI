"""Reusable black-box tests for coordinated manipulation. No learned weights are needed."""
import json,sys,hashlib
from dataclasses import asdict,replace
from pathlib import Path
import numpy as np
from . import ProtocolSpec,make,Harness,Invoke,replay
from .core import hash_array
from .bimanual import Bimanual,dual_packet,dual_contract,CAMERAS,ALLOWED
from .pair import decode
from .ffc_test import neutral
from .fixture_test import DIR,Tape

def read(p):return json.loads(p.read_text())
def digest(p):
    s=hashlib.sha256()
    with p.open('rb')as f:
        while block:=f.read(1024*1024):s.update(block)
    return s.hexdigest()
def reject(fn,kind=ValueError):
    try:fn()
    except kind:return
    raise AssertionError('unacceptable input was accepted')
def checked(task,options,seed,source,dest):
    meta=read(source/'config.json');r=read(source/'grade.json')
    for k in ('config','trace','witness'):
        assert digest(source/(k+('.json'if k=='config'else'.npz')))==r[k]
    with np.load(source/'trace.npz',allow_pickle=False)as z:
        u=np.stack([decode(v)for v in z['commands']])
        path=z['qpos'];dq=z['last']
    p=ProtocolSpec(observation='proprio',cameras=(),command='joint',hz=1000,maximum_chunk=24,horizon=len(u))
    e=make(task,p,**options)
    expected=meta['design']
    assert json.loads(json.dumps(asdict(e.design(seed))))==expected
    step=e.step
    def recording(action):
        b=step(action)
        assert not set(b[0])-ALLOWED
        if not np.array_equal(e.a.d.qpos,path[e.idx-1]):
            np.testing.assert_array_equal(e.a.d.qpos,path[e.idx-1],err_msg=f'boundary {e.idx}')
        return b
    e.step=recording
    dst=DIR/(dest+'.npz')
    assert not dst.exists()
    with Harness(e,Tape(u))as h:
        info=h.run(seed,save=dst)
        assert json.loads(json.dumps(asdict(e.c)))==expected
        o=info['metrics']
        assert len(u)==info['steps']==r['steps'] and o['ticks']==r['ticks']
        np.testing.assert_array_equal(e.a.d.qvel,dq)
        assert o['strict']==r['strict'] and o['fault']==r['fault'] and o['detail']['checks']==r['checks']
        with np.load(source/'witness.npz',allow_pickle=False)as z:
            assert hash_array(z['raw'])==o['integrator_trace']
        print('exact',dest,info['steps'],o['ticks'],o['strict'],o['fault'],round(info['sim_wall_s'],3),flush=True)
    print('independent',dest,replay(dst),flush=True)
def prefixes(task,options,part,tag,seeds,validate):
    p=ProtocolSpec(observation='state',command='joint',cameras=(),start='handoff',hz=100,horizon=2)
    e=make(task,p,**options)
    runs=[]
    try:
        for seed in seeds:
            obs,_=e.reset(seed=seed)
            assert part in obs and obs['time_s'][0]==0. and e.presteps>0 and e.fault=='',(e.fault,e.start_pose)
            validate(e,obs)
            q=e.a.d.ctrl.copy()
            for i in range(2):
                obs,_,t,tr,_=e.step(neutral(obs))
                assert (t,tr)==(False,i==1)
                np.testing.assert_array_equal(e.a.d.ctrl,q)
            r=e.report()
            assert not r['strict']and not r['fault'] and r['prefix_steps']>0
            runs.append(dict(seed=seed,at=r['start_part_mm'],prefix=r['prefix_s'],monitor=r['integrator_trace']))
            print('handoff',seed,r['prefix_steps'],np.round(r['start_part_mm'],5),flush=True)
        assert np.min(np.ptp([v['at']for v in runs],axis=0)[:2])>.25
        with (DIR/(tag+'-starts.json')).open('x')as f:json.dump(runs,f,indent=2)
    finally:e.close()
def limits(task,options):
    def new(**kw):
        v=dict(command='joint',cameras=(),observation='proprio',hz=50,horizon=3);v.update(kw)
        return make(task,ProtocolSpec(**v),**options)
    reject(lambda:new(observation='rgb',cameras=('free_view',)))
    reject(lambda:new(reward='privileged_dense'))
    for cmd in ('joint','delta_base','delta_tool','pose_base'):
        e=new(command=cmd)
        try:
            o,_=e.reset(seed=2914);q=e.a.d.qpos.copy();c=e.a.d.ctrl.copy()
            assert not set(o)-ALLOWED and not o['q'].flags.writeable and e.observation_space.contains(o)
            assert len(e.sensor_contract().joints)==16
            reject(e.report,RuntimeError)
            action=neutral(o,cmd)
            invalid=action.copy();invalid[-1]=-.008
            for bad in (action[:-1],np.full_like(action,np.nan),invalid):reject(lambda:e.step(bad))
            if cmd=='pose_base':
                invalid=action.copy();invalid[11:15]=0.;reject(lambda:e.step(invalid))
            assert e.idx==e.cursor==0 and e.a.d.time==0.
            np.testing.assert_array_equal(q,e.a.d.qpos);np.testing.assert_array_equal(c,e.a.d.ctrl)
            for j in range(3):
                action=neutral(o,cmd)
                if cmd.startswith('delta'):action[1]=.00036;action[8]=-.00038
                if cmd=='joint':action[2]-=.0003;action[10]+=.0002
                o,reward,t,tr,_=e.step(action)
                assert (t,tr,reward)==(False,j==2,0.)and abs(o['time_s'][0]-(j+1)*.02)<1.e-10
            reject(lambda:e.step(action),RuntimeError)
            assert not e.report()['strict']
            e.reset(seed=2914);np.testing.assert_array_equal(q,e.a.d.qpos)
            print('isolated',task,cmd,e.sensor_contract().calibration_sha256[:16],flush=True)
        finally:e.close()
def pixels(task,options,tag):
    p=ProtocolSpec(cameras=CAMERAS,hz=50,command='joint',width=224,samples=3,render_threads=3,horizon=2,stride=2)
    e=make(task,p,**options);a=dual_contract(e)
    reject(lambda:Bimanual(a,replace(a,joints=a.joints[::-1]),None,None))
    reject(lambda:Bimanual(a,replace(a,calibration_sha256='0'*64),None,None))
    def plan(o):return Invoke('stay','hold position',1)
    def wait(o):
        assert not set(o)-ALLOWED and o['subtask']=='hold position'
        t=dual_packet(o)
        assert t['state'].shape==(14,) and t['prompt']==o['subtask']
        assert set(t['images'])==set(CAMERAS)
        assert all(x.std()>6. and not x.flags.writeable and x.shape==(224,224,3)for x in t['images'].values())
        reject(lambda:dual_packet(dict(o,part=0.)))
        reject(lambda:dual_packet(dict(o,exposure_s=np.ones(1))))
        return neutral(o)
    path=DIR/(tag+'-eyes.npz')
    with Harness(e,plan,{'stay':wait})as h:
        z=h.run(190,save=path)
        assert len(h.events)==2 and h.current['exposure_s'][0]==h.current['time_s'][0]
    with Harness(make(task,replace(p,observation='proprio',cameras=()),**options),neutral)as h:
        assert z['metrics']==h.run(190)['metrics']
    print('paired views',task,replay(path),flush=True)
    with make_context(task,replace(p,observation='rgb',cameras=('head',)),options)as e:
        o,_=e.reset(seed=190)
        assert set(o)=={'instruction','time_s','images','exposure_s'} and o['images']['head'].std()>6.
        print('image-only',task,sorted(o),flush=True)
from contextlib import contextmanager
@contextmanager
def make_context(task,p,options):
    e=make(task,p,**options)
    try:yield e
    finally:e.close()
