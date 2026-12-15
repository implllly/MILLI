"""Public variations and physically reached handoff poses in a two-arm lens mount. Distances in mm."""
from .runflex import *
from .route import moves
from .grade import judge,planar
MODES=('seat','assemble')
ACCURACY={'screen':(50.,96,72),'full':(25.,144,112),'fine':(12.5,144,112),
    'time_only':(25.,96,72),'mesh_only':(50.,144,112)}
OPTIONS={
    'nominal':{},'four_stroke':dict(start_angle=-347.),'four_soft':dict(start_angle=-347.,stiffness=512.),
    'inverse':dict(inverse=True,land=.025),'missing_male':dict(no_ridge=True),'missing_female':dict(no_thread=True),
    'clocked':dict(start_angle=-345.),'slippery':dict(muR=.078),'wide':dict(housing=12.827),
    'close':dict(housing=12.695),'soft':dict(stiffness=512.),'hard':dict(stiffness=977.),
    'offcentre':dict(radial_error=(.13,.04)),'thin':dict(edge=1.952),'thick':dict(edge=2.039)}
def design(seed,layout,precision,variant):
    if precision not in ACCURACY or variant not in OPTIONS or layout not in ('fixture','jitter'):
        raise ValueError('unknown optical design')
    dt,n,s=ACCURACY[precision]
    c=Spring(step=dt,slices=n,bodysegs=s,end=3.63,high=3.945,start_angle=-328.,stiffness=741.,pad_mu=.073)
    c=replace(c,**OPTIONS[variant])
    if layout=='jitter':
        rng=np.random.default_rng([seed,7204])
        off=rng.uniform(-1.,1.,size=8)*[4.7,4.7,.8,1.3,1.8,1.05,1.8,1.05]
        c=replace(c,X=c.X+off[0],Y=c.Y+off[1],Z=c.Z+off[2],yaw=c.yaw+off[3],
            stage=tuple(np.array(c.stage)+[*off[4:6],0.]),parked=tuple(np.array(c.parked)+[*off[6:8],0.]))
    c.check()
    return c
def ask(mode,start,lang):
    if mode not in MODES or lang not in ('zh','en')or start not in ('feed','handoff'):raise ValueError('optical task')
    a='用左手夹取透镜边缘，'if start=='feed'else'保持夹持镜片边缘，'
    b='取出右侧压圈，'if start=='feed'else'保持右手撑住压圈，'
    lens='将平面朝下的透镜落到三点支座。'
    lock='旋入镜筒，使六个弹性触点压稳镜片，'
    if lang=='zh':
        if mode=='seat':return a+ lens+'不要安装压圈。避开光学通光区，释放并撤开双手。'
        return ((a+lens+'右手')if start=='feed'else'透镜已落座，')+b+lock+'避开光学通光区，释放并撤开双手。'
    lens='Place the lens flat face down on all three seats. '
    pick='Hold the lens by the edge with the left hand. '
    end='Avoid all contact with the clear aperture. Release and clear both tools.'
    if mode=='seat':return pick+lens+'Leave the retainer in its tray. '+end
    return ((pick+lens+'Pick up the retainer at right. ')if start=='feed'else'The lens is seated. Hold the retainer with the right hand. ')+'Screw in the retainer until all six pads hold the lens. '+end
def nominal(mode):
    return routine(mode=mode,twist=97.,ramp=.645,press=.048,takeup=.018,grip=.31,strokes=5)
def deviation(mode,seed):
    r=np.random.default_rng([seed,3947 if mode=='seat'else 4411])
    beta=r.uniform(-math.pi,math.pi)
    mag=r.uniform(.65,4.15)
    return np.array([mag*math.cos(beta),mag*math.sin(beta),r.uniform(11.7,18.2)])
def detour(c,p,seed):
    stage='move'if p.mode=='seat'else'carry'
    seq=list(moves(c,p))
    names=[u[0]for u in seq];beg=names.index(stage);end=len(seq)-names[::-1].index(stage)
    following=names[end];finish=len(seq)-names[::-1].index(following)
    a,b=seq[beg-1][1],seq[finish-1][1]
    goal=seq[end-1][1].copy();j=0 if p.mode=='seat'else 4
    goal[j:j+3]=deviation(p.mode,seed)
    yield from seq[:beg]
    for y in p.interpolate(a,goal,.001*(end-beg)):yield stage,y
    for _ in range(94):yield 'handoff',goal
    for y in p.interpolate(goal,b,.001*(finish-end)):yield following,y
    yield from seq[finish:]
def reference(x,mode,seed,only_prefix=False):
    p=nominal(mode);qs=[];ys=[];names=[];q=None
    for name,y in detour(x.c,p,seed):
        if only_prefix and names and names[-1]=='handoff' and name!='handoff':break
        z=x.desired(y,q)
        if q is not None:assert max(abs(z-q))<.064
        qs.append(z);ys.append(y);names.append(name);q=z
    u=inertial(x,np.stack(qs),p)
    lo,hi=x.m.actuator_ctrlrange.T
    assert ((lo<=u)&(u<=hi)).all()
    assert (u[:,6]==u[:,7]).all()and (u[:,14]==u[:,15]).all()
    return u,np.stack(ys),np.array(names)
def split(labels):return list(labels).index('handoff')+54
def before(x,mode,seed):
    u,_,labels=reference(x,mode,seed,True)
    return u[:split(labels)]
def current(x,mode):
    a,j=('lens',4)if mode=='seat'else('collar',10)
    return x.c.local(x.d.body(a).xpos).tolist()
def inspect(x,r,mode):
    n=round(.04/x.c.dt)
    if len(r)<n:return 'short'
    w=r[-n:];is_lens=mode=='seat';j=4 if is_lens else 10
    p=w[:,j:j+3]*1.e3
    rad=planar(p)
    if not (.43<rad.min()and rad.max()<4.45 and 11.<p[:,2].min()and p[:,2].max()<19.):return 'position'
    if (np.ptp(p,axis=0)>.07).any():return 'drifting'
    if w[:,[40,42]if is_lens else[56,58]].min()<.003:return 'grip'
    if np.max(r[:,73])>.02 or np.max(w[:,[44,50,63]])>1.e-6:return 'contact'
    if r[:,74:79].min()*1.e3<x.c.clear:return 'aperture'
    if is_lens:
        if w[:,61].min()<.0005 or r[:,49].max()>1.e-6:return 'wrong_subtask'
    else:
        e=planar(w[:,4:7]*1000.)
        if w[:,46:49].min()<.001 or w[:,61].max()>.00001 or e.max()>.05:return 'support'
        if w[:,9].min()<.99999 or w[:,[40,42]].max()>1.e-6:return 'lens'
    return ''
def pin():
    return {**source_flex(),'opticalseat/station.py':sha(__file__),'opticalseat/grade.py':sha('opticalseat/grade.py')}
def plan():
    # Physically range the grasped approach and finish on the same tape, separately for each query.
    out=OUT/'gridH.json'
    grid=[]
    for seed in range(12071,12077):
        for mode in MODES:
            layout='fixture'if seed<12074 else 'jitter'
            grid.append(dict(key='H%02d'%(len(grid)+1),seed=seed,mode=mode,layout=layout,
                requested=deviation(mode,seed).tolist(),variant='nominal',precision='screen'))
    with out.open('x')as f:json.dump(dict(source=pin(),runs=grid),f,indent=2)
    print(sha(out),len(grid),flush=True)
def simulate(row):
    from contextlib import redirect_stdout
    k=row['key'];seed=row['seed'];mode=row['mode']
    assert json.loads((OUT/'gridH.json').read_text())['source']==pin()
    with Path('logs/os_trial_'+k).open('x')as f,redirect_stdout(f):
        c=design(seed,row['layout'],row['precision'],row['variant']);a=Sprung(c);U=reference(a,mode,seed)
        stop=split(U[2]);np.testing.assert_array_equal(U[0][:stop],before(a,mode,seed))
        r=save_run(k,a,nominal(mode),U,row)
    print(k,mode,row['layout'],stop,r['steps'],r['fault']or'-',round(r['actuation']['speed_ratio'],4),round(r['report']['end_preload_N'],5),flush=True)
if __name__=='__main__':
    from concurrent.futures import ProcessPoolExecutor
    if sys.argv[1]=='plan':plan()
    else:
        grid=json.loads((OUT/'gridH.json').read_text())['runs']
        with ProcessPoolExecutor(int(sys.argv[1]))as pool:list(pool.map(simulate,grid))
