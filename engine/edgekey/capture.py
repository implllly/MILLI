"""Use the calibrated head and wrists. Transform from the actual logged state including all springs."""
from .drive import *
from contactgeo import compiled
from usbbay.bimanual import Rack,cams,matrix,Image
MAP={'l':'left_wrist','r':'right_wrist','h':'head'}
def points(x):
    c=x.c;b=x.d.body('card');Q=b.xmat.reshape(3,3);pos=b.xpos*1000.
    return {'port':c.world([-1.,0.,3.1]),'pivot':c.world(c.pivot+[0.,0.,4.9]),'lead':pos,
            'centre':pos-40.*Q[:,0],'tail':pos-80.*Q[:,0],'post':x.d.geom('post').xpos*1000.,
            'first':pos+Q@np.r_[-1.,-9.25,.4],'last':pos+Q@np.r_[-1.,9.25,.4]}
def uv(x,cam):
    o=x.d.camera(cam);K=np.array(cams[cam]['K'])
    out={}
    for k,p in points(x).items():
        v=o.xmat.reshape(3,3).T@(p-o.xpos*1.e3)*[1.,-1.,-1.]
        xy=(K@v)[:2]/v[2]if K.shape==(3,3)else v[:2]/v[2]*K[:2]+K[2:4]
        out[k]=[*(xy.round(3)),round(v[2],2)]
    return out
class View:
    def __init__(self,x,width,spp,threads,opts=None):
        self.x=x;c=x.c
        def choose(body,name):return body in ('fixture','retainer','shoe','card','stylus','holder0','holder1')or body.startswith('blade')
        entries=list(compiled(x.m,choose))
        spec=dict(task='m2',left_finish='A252b',C=c.at.tolist(),P=c.world(c.source).tolist(),A=np.deg2rad(c.yaw),solids=entries,part=asdict(c))
        if opts:spec.update(opts)
        self.e=Rack(width,spp,threads,x.m,cams,spec)
        self.e.names=sorted(set(self.e.names)|{v['part']for v in entries})
        self.e.plug=np.eye(4).tolist()
    def get(self,k):
        t=self.x
        if k not in cams or t.m.body(t.m.camera(k).bodyid.item()).name!=cams[k]['parent']:raise ValueError(k)
        return self.e.capture(t.d,k)
    def close(self):self.e.close()
def frames(id,job,w,spp,threads,names):
    p=OUT/id;r=json.loads((p/'metrics.json').read_text());cfg=json.loads((p/'config.json').read_text())
    assert r['trace']==sha(p/'trace.npz')and r['config']==sha(p/'config.json')
    c=Rig(**cfg['design']);s=Pair(c);m=s.m;d=s.d
    assert hashlib.sha256(s.xml.encode()).hexdigest()==cfg['xml']
    data=np.load(p/'trace.npz')
    q=data['qpos'];u=data['commands'];dt=cfg['dt']*data['dwell'].item();nm=data['phases']
    kind=job!='dry'
    if kind:
        dst=OUT.parent/'exposures'/job;dst.mkdir(exist_ok=False,parents=True)
        view=View(s,w,spp,threads)
    try:
        for key in names:
            k,phase=key.split('_',1)
            j=int(phase)if phase.isnumeric()else np.flatnonzero(nm==phase)[-1]
            d.qpos[:]=q[j];d.ctrl[:]=u[j];d.time=float((j+1)*dt);mj.mj_forward(m,d)
            cam=MAP[k];pixels=uv(s,cam)
            print(key,int(j),round(d.time,4),np.round([v[:2]for v in pixels.values()][:5],1).tolist(),flush=True)
            if not kind:continue
            rgb=view.get(cam);file=Path('reports')/('M2-'+job+'-'+key+'.png')
            Image.fromarray(rgb).save(file,compress_level=3)
            entry=dict(**view.e.last,time=d.time,phase=str(nm[j]),index=int(j),id=id,trace=r['trace'],config=r['config'],
                img=sha(file),sensor=cam,materials=view.e.spec['left_finish'],
                implementation={f:sha(f)for f in ('edgekey/capture.py','edgekey/appearance.py','usbbay/electronics.py','usbbay/render.py','workbench/precisioncell/ray_site.py')},K=cams[cam],mount=matrix(d.camera(cam).xpos,d.camera(cam).xmat),projection_640=pixels,
                transforms_sha=hashlib.sha256(json.dumps({n:matrix(d.body(n).xpos,d.body(n).xmat)for n in view.e.names},sort_keys=True).encode()).hexdigest())
            (dst/(key+'.json')).write_text(json.dumps(entry,indent=2))
            print(file,entry['projection'],entry['seconds'],entry['objects'],flush=True)
    finally:
        if kind:view.close()
if __name__=='__main__':frames(sys.argv[1],sys.argv[2],*map(int,sys.argv[3:6]),sys.argv[6:])
