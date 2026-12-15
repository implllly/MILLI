"""A mechanical test, with serial identity, interchangeable dry calibration slides, and a spring mechanism.
Only handoff resets use a recipe. Full resets start with the tools above the middle, independent of the request.
"""
from .fixed import Fixture,Recipe,replace,tape,route,np
from .designs import cycle
from .grade import MODES,pane
ACCURACY={'screen':100.,'full':50.,'fine':25.,'refined':12.5}
OPTIONS={'nominal':{},'rear':dict(target_slot=0),'front':dict(target_slot=2),
         'rotated':dict(flip=1),'shift_id':dict(serials=(5,6,4)),
         'broken':dict(missing=True),'blocked':dict(jam=True),'no_spring':dict(spring=0.),
         'no_preload':dict(offset=0.),'stack':dict(twin=1,upper=1.42),'other_stack':dict(twin=0,upper=1.42),
         'deep':dict(overlap=12.4),'flat':dict(cradle=False),'smooth':dict(shoe_mu=.18),
         'slim':dict(thick=.88),'thick':dict(thick=1.12),'wide':dict(width=26.20),
         'long':dict(length=77.),'short':dict(length=75.),'hard':dict(spring=.105),
         'soft':dict(spring=.0095),'standard_finger':dict(cradle=False,ratio=3.),
         'stiff_contact':dict(ratio=24.),'soft_contact':dict(ratio=3.)}
def design(seed,layout,precision,variant):
    if precision not in ACCURACY or variant not in OPTIONS or layout not in ('fixture','serial','jitter','variable'):
        raise ValueError('micrometer preset')
    opts=OPTIONS[variant]
    c=Fixture(**{'cradle':True,'ratio':12.,'step':ACCURACY[precision],**opts})
    if layout!='fixture':
        if 'serials'in opts or 'target_slot'in opts:raise ValueError('explicit slot/ID is for the fixed deck')
        serials=tuple(map(int,np.random.default_rng([seed,9341]).permutation([4,5,6])))
        requested=int(np.random.default_rng([seed,8011]).integers(4,7))
        i=serials.index(requested)
        c=replace(c,serials=serials,target_slot=i,flip=i if c.flip>=0 else -1,
                  twin=i if c.twin==1 else (i+1)%3 if c.twin==0 else -1)
    if layout in ('jitter','variable'):
        v=np.random.default_rng([seed,1634]).uniform(-1.,1.,11)
        c=replace(c,X=c.X+v[0]*9.,Y=c.Y+v[1]*9.,Z=c.Z+v[2]*2.,yaw=c.yaw+v[3]*3.,
            tray=(c.tray[0]+(1.+v[4])*2.,c.tray[1]+v[5]*3.55,c.tray[2]),pitch=c.pitch+v[6]*2.21)
        if layout=='variable':
            # Same tool landmark as nominal. Attenuate yaw to guarantee an initial gap even on wide plates.
            c=replace(c,initial=(v[7]*.135,v[8]*.073,v[9]*.132),spring=c.spring*(1.+v[10]*.16))
    c.check()
    return c
def ask(mode,start,lang,serial):
    if mode not in MODES or start not in ('feed','handoff')or lang not in ('zh','en')or serial not in (4,5,6):
        raise ValueError('dry slide task')
    sn=f'MC-{serial:02d}'
    if lang=='zh':
        take=f'只夹磨砂端边缘，从料匣平抽 {sn} 并抬起。'
        if mode=='extract':return take+'在原槽上方保持夹稳。不要触碰相邻玻片。'
        if start=='handoff':take=f'接手已提起的 {sn}。'
        seat='将玻片靠齐载台基准，松手撤离。'
        if mode in ('guided','cycle'):seat='保持弹簧夹打开，从侧面引入，靠齐载台基准。松手、合夹并撤离。'
        back='待夹稳后再次开夹，取回同一片，水平送回原槽并撤手。' if mode=='cycle'else''
        return take+seat+back+'避开刻度面和其它玻片。'
    take='Grip only the frosted edges. Draw '+sn+' from its slot horizontally and lift it. '
    if mode=='extract':return take+'Hold it steady above that slot. Leave the other slides untouched.'
    if start=='handoff':take='Continue with the raised '+sn+'. '
    seat='Seat it against the stage datum. Release and withdraw. '
    if mode in ('guided','cycle'):seat='Keep the spring open. Guide the slide in sideways to the datum. Release, close and withdraw. '
    back='After it settles, reopen. Remove, slide it back into its original slot and withdraw. 'if mode=='cycle'else''
    return take+seat+back+'Avoid the scale and other slides.'
def reference(seed,mode):
    """Test fixture only. Knows the addresses. This is excluded from policy observations."""
    if mode not in MODES:raise ValueError('task')
    if mode=='extract':return route(mode='extract')
    r=np.random.default_rng([seed,7354])
    e=tuple(r.uniform([-6.2,-4.7,-15.2],[6.2,4.7,-5.8]))
    if mode=='cycle':return cycle(err=e,tail=.16)
    return route(err=e)
def split(phases,mode):
    extraction=mode=='extract'
    q=np.where(phases==('select'if extraction else'above'))[0]
    assert len(q)==(478 if extraction else 80)
    return int(q[-1]+1)
def before(a,seed,mode):
    u,_,ph=tape(a,reference(seed,mode))
    return u[:split(ph,mode)]
def current(a):
    q=17+7*a.c.target_slot
    return a.c.local(a.d.qpos[q:q+3]).tolist()
def validate(a,r,mode):
    c=a.c;z=r[-1];j=c.target_slot;g=pane(z,j);path=pane(r,j)
    if r[:,12:16].max()>.001 or r[:,31].max()>.0001:return 'tool'
    if path[:,19:22].max()>.001 or path[:,22].max()>.012 or path[:,23].max()>.001:return 'face'
    if any(pane(r,i)[:,11:13].max()>.0001 for i in range(3+int(c.twin>=0))if i!=j):return 'neighbour'
    if mode=='extract':
        if path[:,11:13].max()>.0001 or g[13]<.02 or z[5]<.028:return 'slot'
    else:
        p=1000.*g[:3]-c.target
        if not(max(abs(p[:2]))<9.2 and 21.<p[2]<34. and g[11:13].min()>.018 and g[13:15].max()<1.e-6):return 'unheld'
        if z[1]<.173 or z[11]<.009:return 'latch'
    return ''
