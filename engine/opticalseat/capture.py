"""AC-One measured trajectory frames. No crop, extra camera or object pose substitution."""
from .runflex import *
from fixtureview import cameras as view
from contactgeo import compiled
MAP={'l':'left_wrist','r':'right_wrist','h':'head'}
class Image:
    def __init__(self,a,w,spp,threads,diagnostic=False):
        self.a=a;c=a.c
        tool=list(compiled(a.m,lambda part,k:part.startswith(('edge','chuck'))))
        spec=dict(task='optics',part=asdict(c),C=c.at.tolist(),P=c.world(c.stage).tolist(),A=math.radians(c.yaw),solid=tool,backwall='cleanroom')
        self.e=view.Sensors(w,spp,threads,a.m,spec,diagnostic)
    def get(self,k):return self.e.capture(self.a.d,k)
    def close(self):self.e.close()
def recorded(key):
    p=STORE/key;meta=json.loads((p/'summary.json').read_text());cfg=json.loads((p/'config.json').read_text())
    assert meta['config']==sha(p/'config.json') and meta['trace']==sha(p/'trace.npz')
    c=cfg['design'];x=Sprung(Spring(**c))if 'pad_axis'in c else Machine(Cell(**c))
    assert digest(x.xml.encode())==cfg['model']
    with np.load(p/'trace.npz')as z:q=z['qpos'];v=z['qvel'];u=z['commands'];phases=list(z['phases'])
    def setidx(name):
        i=int(name)if name.isnumeric()else len(phases)-1-phases[::-1].index(name)
        assert 0<=i<len(q)
        d=x.d;d.qpos[:]=q[i];d.qvel[:]=v[i];d.ctrl[:]=u[i];d.time=(i+1)*.001
        mj.mj_forward(x.m,d)
        return i
    return x,phases,meta,setidx
def provenance():
    return {**view.sources(),**{f:sha(f)for f in ['opticalseat/capture.py','opticalseat/appearance.py','contactgeo.py']}}
def capture(k,tag,w,spp,n,seq):
    a,ph,ref,locate=recorded(k)
    out=OUT/'exposures'/tag;out.mkdir(exist_ok=False,parents=True)
    print('model',k,a.m.ngeom,a.m.nmeshface,flush=True)
    src=provenance()
    r=Image(a,w,spp,n);e=r.e
    try:
        for name in seq:
            key,p=name.split('_',1);t=locate(p);sensor=MAP[key];d=a.d
            print('request',k,sensor,t,flush=True)
            rgb=r.get(sensor)
            path=Path('reports')/('OP-'+tag+'-'+name+'.png');assert not path.exists() and src==provenance()
            view.Image.fromarray(rgb).save(path,compress_level=3)
            b=d.camera(sensor)
            record=dict(**e.last,id=k,phase=str(ph[t]),time=d.time,index=t,
              sensor=sensor,trace=ref['trace'],config=ref['config'],img=sha(path),mount=view.matrix(b.xpos,b.xmat),K=view.cams[sensor],
              film=e.spec['film'],left_finish=e.spec['left_finish'],bodies=e.names,implementation=src,
              transforms_sha=digest(json.dumps({n:view.matrix(d.body(n).xpos,d.body(n).xmat)for n in e.names},sort_keys=True).encode()))
            (out/(name+'.json')).write_text(json.dumps(record,indent=2))
            print('frame',path,rgb.shape,e.last['seconds'],e.last['objects'],e.last['projection'],flush=True)
    finally:r.close()
if __name__=='__main__':capture(sys.argv[1],sys.argv[2],*map(int,sys.argv[3:6]),sys.argv[6:])
