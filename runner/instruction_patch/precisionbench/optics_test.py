"""Physical handoffs, exact independent replay and sparse onboard RGB rollouts using the campaign records."""
from .paircheck import *
from .optics import GLASS,COLLAR
from opticalseat import station as st
TASK={'seat':GLASS,'assemble':COLLAR}
VARIANTS={'E06':'four_stroke','E07':'four_stroke','E08':'four_soft','F04':'inverse','F13':'missing_male',
          'F14':'missing_female','F15':'clocked','F17':'slippery','F18':'wide','F21':'close','F22':'soft','F23':'hard',
          'F28':'offcentre','F29':'thin','F30':'thick'}
def spec(k):
    src=st.STORE/k;cfg=read(src/'config.json');base=read(src/'summary.json')
    assert cfg['source']==st.source_flex()
    for j in ('config','witness','trace'):assert base[j]==digest(src/(j+('.json'if j=='config'else'.npz')))
    c=cfg['design'];row=cfg['meta'];mode=row['mode']if k[0]in'FH'else cfg['program']['mode']
    grade=read(src/(mode+'.json'))
    assert grade['summary']==digest(src/'summary.json')and grade['grade']==digest(Path('opticalseat/grade.py'))
    precision=next(name for name,t in st.ACCURACY.items()if t==(c['step'],c['slices'],c['bodysegs']))
    seed=12070;options=dict(variant=VARIANTS.get(k,'nominal'),precision=precision,layout='fixture')
    if k[0]=='H':
        assert row in read(st.OUT/'gridH.json')['runs']and read(st.OUT/'gridH.json')['source']==st.pin()
        options['layout']=row['layout'];seed=row['seed']
    if k[0]=='F':assert row in read(st.OUT/'gridF.json')['tests']
    return src,cfg,base,grade,seed,options
def exact(k,handoff=False,rgb=False):
    src,cfg,base,grade,seed,options=spec(k)
    assert not handoff or k.startswith('H')
    mode=grade['mode']
    with np.load(src/'trace.npz')as z:
        commands=z['commands'];path=z['qpos'];vel=z['qvel'];last=z['last'];cut=st.split(z['phases'])if handoff else 0
    u=np.stack([decode(t)for t in commands[cut:]])
    p=ProtocolSpec(observation='rgb_proprio'if rgb else'proprio',cameras=CAMERAS if rgb else(),
        command='joint',hz=1000,maximum_chunk=24,horizon=len(u),start='handoff'if handoff else'feed',
        stride=min(1171,len(u))if rgb else 1,render_threads=2,samples=4,width=256)
    e=make(TASK[mode],p,**options)
    assert json.loads(json.dumps(asdict(e.design(seed))))==cfg['design'],k
    step=e.step;reset=e.reset
    def prime(*args,**kw):
        o=reset(*args,**kw)
        assert not e.fault,(e.fault,k)
        assert not set(o[0])-ALLOWED
        if handoff:
            assert e.presteps==cut*cfg['dwell']
            np.testing.assert_array_equal(e.a.d.qpos,path[cut-1])
            np.testing.assert_array_equal(e.a.d.qvel,vel[cut-1])
            print('handoff',k,cut,e.start_pose,flush=True)
        return o
    def wrap(a):
        o=step(a);d=e.a.d;i=cut+e.idx-1
        assert not set(o[0])-ALLOWED
        assert np.array_equal(d.ctrl,commands[i])and np.array_equal(d.qpos,path[i])and np.array_equal(d.qvel,vel[i]),i
        if rgb and e.idx%p.stride==0:
            assert abs(o[0]['exposure_s'][0]-e.idx*.001)<1.e-7
            print('rgb',k,e.idx,*(hash_array(o[0]['images'][t])[:14]for t in CAMERAS),flush=True)
        return o
    e.reset=prime;e.step=wrap
    dest=DIR/('OP1-'+k+('-post'if handoff else'-full')+('-rgb'if rgb else'')+'.npz')
    assert not dest.exists()
    with Harness(e,Tape(u))as h:
        info=h.run(seed,save=dest);g=info['metrics']
        assert len(u)==info['steps']==base['steps']-cut and g['ticks']==base['ticks']
        state=np.empty_like(last)
        st.mj.mj_getState(e.a.m,e.a.d,state,st.mj.mjtState.mjSTATE_INTEGRATION)
        np.testing.assert_array_equal(last,state)
        assert g['strict']==grade['strict'] and g['detail']==grade['detail'] and g['fault']==base['fault']
        assert hashlib.sha256(e.raw[:e.cursor].data).hexdigest()==base['raw']
        print('exact',dest.stem,len(u),g['ticks'],g['strict'],g['fault'],round(info['sim_wall_s'],3),flush=True)
    e.step=step;e.reset=reset
    del e,h
    print('independent',dest.stem,replay(dest),flush=True)
if __name__=='__main__':
    for k in sys.argv[1:]:
        key,*kinds=k.split(':')
        exact(key,'post'in kinds,'rgb'in kinds)
