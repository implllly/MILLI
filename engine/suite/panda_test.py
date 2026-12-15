"""One alternative on-wrist assembly. Replay the same recorded 271 S04 commands on both.
Measuring coverage of projected reference points is only a framing bound. Retain the actual paired RGB.
"""
from .regression import *
from .rj_view import points,lin
from .proof import report
from precisionbench.fixture_test import Tape
from precisionbench.ethernet import TASK,CAM,nominal
from precisionbench.adapters import TwoView
from ethernet.panda_sensor import MOUNT,NAME,local,K,verify,SENSOR_BLOB,MODEL_BLOB
from ethernet.export import Frame
from ethernet.roll import Cell
from PIL import Image
import mujoco as mj
from dataclasses import asdict,replace
SOURCE=ROOT/'rj'/'S04'
def get():
    f=SOURCE/'public.npz'
    assert sha(f)==read(SOURCE/'summary.json')['sha']
    original=report(f)
    assert original['steps']==271 and original['config']['options']['arm']=='panda'
    return original
def make2(p):
    return make(TASK,p,arm='panda',optics=MOUNT)
def contract():
    p=ProtocolSpec(observation='rgb_proprio',command='pose_base',cameras=('head',NAME),start='feed',hz=50,width=128,horizon=2)
    denied(lambda:make(TASK,p,arm='panda'))
    denied(lambda:make(TASK,p,arm='ac',optics=MOUNT))
    denied(lambda:make2(replace(p,cameras=('head',NAME,'robotwin_wrist'))))
    denied(lambda:make2(replace(p,cameras=('head','robotwin_wrist'))))
    new=make2(p);old=make(TASK,replace(p,cameras=CAM['panda']),arm='panda')
    try:
        for e in (new,old):
            assert e.a.m.ncam==2 and e.a.m.cam_bodyid.min()>0
        live=describe(new,NAME);other=describe(old,'robotwin_wrist')
        denied(lambda:TwoView(live,other,lambda a:a,lambda a,b:a))
        assert live.calibration_sha256!=other.calibration_sha256
        m=new.a.m;v=old.a.m;verify(m)
        assert (m.nv,m.nq,m.ngeom,m.nu)==(v.nv,v.nq,v.ngeom,v.nu)
        for key in ('body_mass','body_inertia','geom_pos','geom_quat','geom_contype','geom_size','geom_friction','geom_solref','actuator_gainprm','jnt_range'):
            np.testing.assert_array_equal(getattr(m,key),getattr(v,key))
        for key in ('cam_pos','cam_quat','cam_fovy','cam_bodyid','cam_resolution'):
            np.testing.assert_array_equal(getattr(m,key)[m.cam('head').id],getattr(v,key)[v.cam('head').id])
        return dict(old=asdict(other),new=asdict(live),camera_count=2,model=MODEL_BLOB,sensor=SENSOR_BLOB)
    finally:new.close();old.close()
def trial(tag,obs):
    base=get();profile=dict(base['config']['protocol']);profile.update(cameras=('head',NAME),observation=obs,
               width=128,samples=4,stride=26,render_threads=1)
    p=ProtocolSpec(**profile)
    out=ROOT/tag/obs;out.mkdir(exist_ok=False,parents=True)
    checked=contract()
    with np.load(SOURCE/'public.npz')as z:actions=z['actions']
    with np.load(SOURCE/'witness.npz')as z:t=z['t'];q=z['q'];dq=z['dq'];u=z['ctrl']
    path=out/'episode.npz';images=[]
    class Fixed(Tape):
        def act(self,o):
            rights(o,p)
            if obs=='rgb_proprio':
                example=packet(o,NAME)
                assert example['observation/state'].shape==(8,)
            return super().act(o)
    with Harness(make2(p),Fixed(actions))as h:
        e=h.env
        old=e._observe
        def see():
            o=old()
            if not e.idx%p.stride:
                k=e.idx;z=dict(step=k,exposure=float(o['exposure_s'][0]),hashes={})
                for name,frame in o['images'].items():
                    assert frame.shape==(128 if name==NAME else 96,128,3)
                    Image.fromarray(frame).save(out/f'{k:03d}-{name}.png')
                    z['hashes'][name]=hash_array(frame)
                assert e.observation_space.contains(o)
                images.append(z)
            return o
        e._observe=see
        g=h.run(base['seed'],save=path)
        assert g['metrics']==base['metrics']and g['action_sha256']==base['action_sha256']
        for j,v in ((0,t),(2,q),(3,dq),(4,u)):np.testing.assert_array_equal([r[j]for r in e.s.seq],v)
        print('all poses match',obs,len(q),len(images),g['metrics']['strict'],flush=True)
    assert len(images)==11
    result=replay(path)
    assert result==dict(physics=True,observations=True,steps=271)
    save(out/'check.json',dict(contract=checked,verified=result,frames=images,base=sha(SOURCE/'public.npz'),sha=sha(path),
         steps=len(actions),states=len(q),strict=g['metrics']['strict'],retained=g['metrics']['inserted_and_retained'],source=sha(__file__)))
    print('verified',obs,result,flush=True)
def projected(a,name,p):
    if name==NAME:
        eye=a.d.camera(name)
        rays=(p-eye.xpos)@eye.xmat.reshape(3,3);z=-rays[:,2]
        uv=rays[:,:2]*np.array([.5,-.5])/np.maximum(1.e-9,z[:,None])+.5
        z0=.01
    else:
        uv,z=lin(a,name,p);z0=.001
    margin=np.minimum(uv,1.-uv).min(1)
    yes=(margin>=0.)&(z>z0)
    return [int(yes[u].sum())for u in (slice(0,36),slice(36,72),slice(72,None))]
def frames(tag,w,spp,threads):
    v=get();cfg=nominal('panda','full','fixture',v['seed']);p=ROOT/tag/'large';p.mkdir(parents=True,exist_ok=False)
    ref=Cell(cfg);alt=Cell(cfg,optics=MOUNT)
    with np.load(SOURCE/'witness.npz')as z:q=z['q'];t=z['t']
    check=contract()
    pose,rot=local();ratios=[];overlap=[]
    for i,x in enumerate(q):
        for cell in (ref,alt):
            cell.d.qpos[:]=x;mj.mj_fwdPosition(cell.m,cell.d)
        cloud=points(alt)
        np.testing.assert_array_equal(cloud,points(ref))
        eye=alt.d.camera(NAME);hand=alt.d.body('hand');r=hand.xmat.reshape(3,3)
        np.testing.assert_allclose(eye.xpos,hand.xpos+r@pose,rtol=0,atol=1.e-9)
        np.testing.assert_allclose(eye.xmat.reshape(3,3),r@rot,rtol=0,atol=1.e-9)
        old=projected(ref,'robotwin_wrist',cloud);new=projected(alt,NAME,cloud)
        ratios.append([old,new])
    save(p/'bounds.json',dict(t=t.tolist(),counts=ratios,contract=check,trace=sha(SOURCE/'witness.npz')))
    print('framing at reset, pickup, handoff',*[ratios[j]for j in (0,224,592)],flush=True)
    renderer=Frame(alt,w,spp,threads)
    try:
        for name,idx in (('init',0),('handoff',592),('hold',832),('raised',392)):
            f=p/(name+'.png')
            data=renderer.capture(q[idx],NAME,f)
            assert data['parent']=='hand'and data['K']==list(K)and data['reference']==[128,128]
            with Image.open(f)as im:assert im.size==(w,w)
            save(p/(name+'.json'),dict(**data,stage=name,idx=idx,seconds_sim=float(t[idx]),mechanical=sha(SOURCE/'public.npz'),
                                      coverage=ratios[idx],source=sha(__file__)))
            print(name,idx,round(float(t[idx]),3),data['projection'],data['seconds'],flush=True)
    finally:renderer.close()
if __name__=='__main__':
    k,op,*args=sys.argv[1:]
    if op=='frames':frames(k,*map(int,args))
    else:trial(k,op)
