"""Replay measured mechanical states in the installed RGB sensors. Units mm, no additional camera."""
from .drive import *
from .surface import geometry
from contactgeo import compiled
from usbbay.bimanual import Rack,cams,matrix,Image
MAP={'l':'left_wrist','r':'right_wrist','h':'head'}
def points(x):
    c=x.c;d=x.d
    return dict(axis=c.world([0.,0.,c.upper]),channel=c.at,ring=d.body('crown').xpos*1.e3,bearing=d.body('bearing').xpos*1.e3,
             lug0=d.site('eyep').xpos*1.e3,lug1=d.site('eyem').xpos*1.e3,
             peg0=d.site('tipp').xpos*1.e3,peg1=d.site('tipm').xpos*1.e3,feed=c.world(c.pickup),shelf=c.world(c.ring_source))
def uv(x,cam):
    o=x.d.camera(cam);K=np.array(cams[cam]['K']);out={}
    for k,p in points(x).items():
        v=o.xmat.reshape(3,3).T@(p-o.xpos*1.e3)*[1.,-1.,-1.]
        xy=v[:2]/v[2]*K[:2]+K[2:4]
        out[k]=[*(xy.round(3)),round(v[2],2)]
    return out
class View:
    def __init__(self,x,width,spp,threads,opts=None):
        self.x=x;c=x.c
        def choose(body,k):return body not in ('world','base_link')and not body.startswith(('left_link','right_link'))
        entries=list(compiled(x.m,choose))
        spec=dict(task='spindle',film='half-guides-v1',left_finish='A252b',C=c.at.tolist(),
             P=c.world(c.pickup).tolist(),A=np.deg2rad(c.yaw),solids=entries,part=asdict(c),skin=geometry(c))
        if opts:spec.update(opts)
        self.e=Rack(width,spp,threads,x.m,cams,spec)
        self.e.names=sorted(set(self.e.names)|{v['part']for v in entries}|{'spindle','ring_tray','pickup','crown','bearing','bush','pinp','pinm','expander','adapter0','adapter1'})
        self.e.plug=np.eye(4).tolist()
    def get(self,k):
        t=self.x
        if k not in cams or t.m.body(t.m.camera(k).bodyid.item()).name!=cams[k]['parent']:raise ValueError(k)
        return self.e.capture(t.d,k)
    def close(self):self.e.close()
def frames(name,job,w,spp,threads,names):
    p=STORE/name;r=json.loads((p/'summary.json').read_text());cfg=json.loads((p/'config.json').read_text())
    assert r['trace']==sha(p/'trace.npz')and r['config']==sha(p/'config.json')
    c=Cell(**{k:tuple(v)if isinstance(v,list)else v for k,v in cfg['design'].items()});s=Module(c);m=s.m;d=s.d
    assert textsha(s.xml)==cfg['model']
    with np.load(p/'trace.npz')as data:
        q=data['qpos'];u=data['commands'];dt=m.opt.timestep*data['dwell'].item();nm=data['phases']
    kind=job!='dry'
    if kind:
        dst=STORE.parent/'exposures'/job;dst.mkdir(exist_ok=False,parents=True)
        view=View(s,w,spp,threads)
    try:
        for key in names:
            k,phase=key.split('_',1)
            j=int(phase)if phase.isnumeric()else np.flatnonzero(nm==phase)[-1]
            assert 0<=j<len(q)
            d.qpos[:]=q[j];d.ctrl[:]=u[j];d.time=float((j+1)*dt);mj.mj_forward(m,d)
            cam=MAP[k];pixels=uv(s,cam)
            print(key,int(j),round(d.time,4),np.round([v[:2]for v in pixels.values()][:6],1).tolist(),flush=True)
            if not kind:continue
            rgb=view.get(cam);file=Path('reports')/('SP-'+job+'-'+key+'.png')
            Image.fromarray(rgb).save(file,compress_level=3)
            entry=dict(**view.e.last,time=d.time,phase=str(nm[j]),index=int(j),id=name,trace=r['trace'],config=r['config'],
                img=sha(file),sensor=cam,materials=view.e.spec['left_finish'],film=view.e.spec['film'],
                implementation={f:sha(f)for f in ('spindlering/capture.py','spindlering/appearance.py','spindlering/surface.py','railmount/appearance.py','usbbay/steady.py','usbbay/electronics.py','usbbay/render.py','workbench/precisioncell/ray_site.py')},
                K=cams[cam],mount=matrix(d.camera(cam).xpos,d.camera(cam).xmat),projection_640=pixels,
                transforms_sha=hashlib.sha256(json.dumps({n:matrix(d.body(n).xpos,d.body(n).xmat)for n in view.e.names},sort_keys=True).encode()).hexdigest())
            (dst/(key+'.json')).write_text(json.dumps(entry,indent=2))
            print(file,entry['projection'],entry['seconds'],entry['objects'],flush=True)
    finally:
        if kind:view.close()
if __name__=='__main__':frames(sys.argv[1],sys.argv[2],*map(int,sys.argv[3:6]),sys.argv[6:])
