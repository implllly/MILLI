"""Reconstruct camera frames from real joint and flexible-body states. All poses in the AC-One rig."""
from .acone import *
from .audit import sha
from usbbay.bimanual import Rack,cams,matrix,Image
MAP=dict(l='left_wrist',r='right_wrist',h='head')
class View:
    def __init__(self,s,width,spp,threads,opts=None):
        self.s=s;c=s.c
        from .solids import solids
        extra=dict(solids=solids(s),task='ffc',C=c.at.tolist(),P=c.world(c.source).tolist(),A=rad(c.angle),part=asdict(c))
        if opts:extra.update(opts)
        self.e=Rack(width,spp,threads,s.m,cams,extra)
        self.e.names+=['lever','ribbon','spatula','tweezer0','tweezer1']
        self.e.names+=['pet%02d'%i for i in range(c.beams)]+['spring%02d'%i for i in range(12)if i!=c.missing]
        self.e.plug=np.eye(4).tolist()
    def close(self):self.e.close()
    def get(self,name):
        s=self.s
        if name not in cams or s.m.body(s.m.cam(name).bodyid.item()).name!=cams[name]['parent']:raise ValueError(name)
        return self.e.capture(s.d,name)
def pixels(s,cam):
    d=s.d;c=d.camera(cam);K=cams[cam]['K']
    k=np.asarray(K)
    out=[]
    for p in (s.c.at+[0.,0.,1.1],d.body('ribbon').xpos*1.e3,d.body('lever').xpos*1.e3):
        v=c.xmat.reshape(3,3).T@(p-c.xpos*1.e3)*[1,-1,-1]
        if k.shape==(3,3):xy=(k@v)[:2]/v[2]
        else:xy=v[:2]/v[2]*k[:2]+k[2:4]
        out.append([*xy.round(2),round(v[2],1)])
    return out
def frames(id,tag,width,spp,threads,keys):
    p=OUT/id;cfg=json.loads((p/'config.json').read_text());r=json.loads((p/'metrics.json').read_text())
    assert sha(p/'trace.npz')==r['trace'] and sha(p/'config.json')==r['config']
    s=Cell(Design(**cfg['design']));a=np.load(p/'trace.npz');u=a['commands'];q=a['qpos'];dt=cfg['dt']*a['dwell'].item()
    t=s.d
    kind=tag!='project';dst=OUT.parent/'exposures'/tag
    if kind:
        dst.mkdir(parents=True,exist_ok=False)
        view=View(s,width,spp,threads)
    try:
        for key in keys:
            k,phase=key.split('_');cam=MAP[k]
            j=np.flatnonzero(a['phases']==phase)[-1]
            t.qpos[:]=q[j];t.time=float((j+1)*dt);t.ctrl[:]=u[j];mj.mj_forward(s.m,t)
            uv=pixels(s,cam)
            print(key,uv,flush=True)
            if not kind:continue
            rgb=view.get(cam)
            f=Path('reports')/f'FFC-{tag}-{key}.png'
            Image.fromarray(rgb).save(f,compress_level=3)
            desc=dict(**view.e.last,phase=phase,id=id,row=int(j),time=t.time,trace=r['trace'],img=sha(f),K=cams[cam],sensor=cam,
                      mount=matrix(t.camera(cam).xpos,t.camera(cam).xmat),projection_640=uv)
            (dst/(key+'.json')).write_text(json.dumps(desc,indent=2))
            print(f,desc['projection'],desc['seconds'],flush=True)
    finally:
        if kind:view.close()
if __name__=='__main__':frames(sys.argv[1],sys.argv[2],*map(int,sys.argv[3:6]),sys.argv[6:])
