"""No inference. Replay script recordings, validate action isolation and the complete observation circuit."""
from . import ProtocolSpec,make,Harness,FFC,Invoke,replay
from .core import hash_array
from .bimanual import Bimanual,dual_packet,dual_contract,CAMERAS
from .ffc import decode
from .fixture_test import Tape,DIR
from dataclasses import asdict,replace
import json,sys,numpy as np,time
def read(f):return json.loads(f.read_text())
def recorded(name,tag):
    from flexlock.bench import OUT,sha
    src=OUT/name
    meta=read(src/'config.json');h=read(src/'metrics.json');f=src/'trace.npz'
    assert sha(f)==h['trace'] and sha(src/'config.json')==h['config']and sha(src/'witness.npz')==h['witness']
    with np.load(f)as z:
        u=np.stack([decode(a)for a in z['commands']])
        q=z['qpos'][-1];dq=z['last']
    proto=ProtocolSpec(command='joint',observation='proprio',hz=1000,cameras=(),maximum_chunk=24,horizon=len(u))
    e=make(FFC,proto,layout=meta['layout'],precision=meta['precision'],variant=meta['variant'])
    dst=DIR/f'{tag}-{name}.npz'
    print('selected',name,len(u),dst,flush=True)
    with Harness(e,Tape(u))as runner:
        info=runner.run(meta['seed'],save=dst)
        assert asdict(e.c)==meta['design']
        np.testing.assert_array_equal(e.a.d.qpos,q)
        np.testing.assert_array_equal(e.a.d.qvel,dq)
        assert info['metrics']['strict']==h['passed']
        assert info['metrics']['detail']['checks']==h['checks']
        with np.load(src/'witness.npz')as z:
            assert info['metrics']['integrator_trace']==hash_array(z['raw'])
        print(name,'exact all-tick witness',info['metrics']['strict'],info['steps'],info['sim_wall_s'],flush=True)
    print(name,'replay',replay(dst),flush=True)
def neutral(o,k='joint'):
    q=o['target_q'];w=o['target_gripper']
    if k=='joint':return np.r_[q[:6],w[0],q[6:],w[1]]
    if k=='pose_base':return np.r_[o['tcp'][:7],w[0],o['tcp'][7:],w[1]]
    return np.r_[np.zeros(6),w[0],np.zeros(6),w[1]]
def limits(name,tag):
    for k in ('joint','delta_base','delta_tool','pose_base'):
        t=time.perf_counter()
        p=ProtocolSpec(command=k,cameras=(),observation='proprio',hz=50,horizon=3)
        e=make(FFC,p,layout='jitter',precision='screen')
        try:
            o,_=e.reset(seed=1736);q=e.a.d.qpos.copy();c=e.a.d.ctrl.copy()
            assert e.observation_space.contains(o)and not o['q'].flags.writeable and 'cable' not in o
            desc=e.sensor_contract()
            assert desc.task==FFC and len(desc.joints)==16
            try:e.report();raise AssertionError('embargo')
            except RuntimeError:pass
            u=neutral(o,k)
            bad=u.copy();bad[-1]=-1.
            for invalid in [u[:-1],np.full_like(u,np.nan),bad]:
                try:e.step(invalid);raise AssertionError('invalid action')
                except ValueError:pass
            if k=='pose_base':
                bad=u.copy();bad[11:15]=0.
                try:e.step(bad);raise AssertionError('right norm')
                except ValueError:pass
            assert e.cursor==0 and e.idx==0 and e.a.d.time==0. and np.array_equal(q,e.a.d.qpos) and np.array_equal(c,e.a.d.ctrl)
            for j in range(3):
                act=neutral(o,k)
                if k.startswith('delta'):act[0]=.0007;act[8]=-.0009
                if k=='joint':act[2]-=.0003;act[10]+=.0002
                b,v,term,trunc,_=e.step(act);assert term is False and trunc==(j==2)and v==0.
                assert abs(b['time_s'][0]-(j+1)*.02)<1.e-10
                o=b
            assert not e.report()['strict']
            x,_=e.reset(seed=1736);assert np.array_equal(q,e.a.d.qpos)
            print(k,'ok',desc.calibration_sha256[:12],round(time.perf_counter()-t,2),flush=True)
        finally:e.close()
def prefix(name,tag):
    p=ProtocolSpec(observation='state',command='joint',hz=100,horizon=2,start='handoff',cameras=())
    e=make(FFC,p,layout='jitter',precision='screen')
    try:
        arr=[]
        for seed in (5401,5402,5403):
            o,_=e.reset(seed=seed)
            assert o['time_s'][0]==0 and e.presteps>0 and o['lid'][0]>1.27 and np.all(e.raw[e.presteps-1,22:24]>.005)
            for j in range(2):o,*_=e.step(neutral(o))
            r=e.report();arr.append(r['start_part_mm']);print(seed,r['prefix_steps'],arr[-1],flush=True)
        assert np.ptp(arr,axis=0).max()>.10
        (DIR/f'{tag}-ffc-prefix.json').write_text(json.dumps(arr))
    finally:e.close()
def rgb(name,tag):
    p=ProtocolSpec(observation='rgb_proprio',command='joint',cameras=('head','left_wrist','right_wrist'),
                   width=208,samples=3,render_threads=2,horizon=2,stride=2,hz=50)
    e=make(FFC,p,precision='screen')
    train=dual_contract(e)
    def rejects(fn):
        try:fn()
        except ValueError:return
        raise AssertionError('interface accepted an incompatible packet')
    for k in [replace(train,wrist='left_wrist'),replace(train,calibration_sha256='0'*64),
              replace(train,task='unrelated.task'),replace(train,joints=train.joints[::-1])]:
        rejects(lambda:Bimanual(train,k,None,None))
    for alt in [replace(p,cameras=CAMERAS[::-1]),replace(p,width=224),replace(p,command='pose_base')]:
        alt_env=make(FFC,alt,precision='screen')
        try:
            if alt.cameras!=CAMERAS:rejects(lambda:dual_contract(alt_env))
            else:assert dual_contract(alt_env)!=train
        finally:alt_env.close()
    print('live contract',train,flush=True)
    def planner(o):return Invoke('zero','hold both arms',1)
    def keep(o):
        assert 'cable'not in o and 'spring_deflection'not in o and o['subtask']=='hold both arms'
        assert o['q'].shape==(12,)and set(o['images'])==set(p.cameras)
        packet=dual_packet(o)
        assert packet['state'].shape==(14,) and packet['prompt']==o['subtask']
        np.testing.assert_array_equal(packet['state'][[6,13]],o['gripper'].astype('f'))
        assert all(v.shape==(224,224,3) and not v.flags.writeable for v in packet['images'].values())
        rejects(lambda:dual_packet(dict(o,lid=np.zeros(1))))
        rejects(lambda:dual_packet(dict(o,images={k:v for k,v in o['images'].items()if k!='left_wrist'})))
        rejects(lambda:dual_packet(dict(o,exposure_s=np.array([1.e3]))))
        pair=Bimanual(train,train,lambda x:dict(actions=np.tile(neutral(o),(2,1))),lambda a,x:a,take=1)
        np.testing.assert_array_equal(pair.act(o)[0],neutral(o))
        failed=Bimanual(train,train,lambda x:dict(actions=np.zeros((1,7))),lambda a,x:a)
        rejects(lambda:failed.act(o))
        assert not o['q'].flags.writeable and all(not x.flags.writeable and x.std()>8. for x in o['images'].values())
        return neutral(o)
    dst=DIR/f'{tag}-ffc-allviews.npz'
    with Harness(e,planner,{'zero':keep})as runner:
        h=runner.run(3,save=dst)
        assert len(runner.events)==2 and runner.current['exposure_s'][0]==runner.current['time_s'][0]
    with Harness(make(FFC,replace(p,observation='proprio',cameras=()),precision='screen'),neutral)as pure:
        assert pure.run(3)['metrics']==h['metrics']
    print('3 cameras | clean physics',replay(dst),flush=True)
if __name__=='__main__':dict(recorded=recorded,limits=limits,prefix=prefix,rgb=rgb)[sys.argv[1]](*sys.argv[2:])
