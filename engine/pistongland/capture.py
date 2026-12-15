"""Capture recorded states as seen by the three OEM sensors. No access to a replay future."""
from .cycle import *
from stationview import cameras as view
from contactgeo import compiled
MAP={'l':'left_wrist','r':'right_wrist','h':'head'}
class Image:
    def __init__(self,a,w,spp,threads,diagnostic=False):
        self.a=a;c=a.c
        tool=list(compiled(a.m,lambda part,k:k.startswith(('nose','web','mount_stub','support'))and
                     part.startswith(('leaf','shoe','sleeve'))))
        spec=dict(task='gland',part=asdict(c),C=c.at.tolist(),P=c.world(c.pickup).tolist(),A=math.radians(c.yaw),solid=tool)
        self.e=view.Sensors(w,spp,threads,a.m,spec,diagnostic)
    def get(self,k):return self.e.capture(self.a.d,k)
    def close(self):self.e.close()
def replay(key):
    p=STORE/key
    summary=json.loads((p/'summary.json').read_text());config=json.loads((p/'config.json').read_text())
    assert summary['trace']==sha(p/'trace.npz')and summary['config']==sha(p/'config.json')
    c=Cell(**{k:tuple(v)if isinstance(v,list)else v for k,v in config['design'].items()});x=Machine(c)
    assert digest(x.xml.encode())==config['model']
    with np.load(p/'trace.npz')as y:
        q=y['qpos'];u=y['commands'];phases=list(y['phases'])
    def setidx(i):
        d=x.d;assert 0<=i<len(q)
        d.qpos[:]=q[i];d.time=(i+1)*.001;d.ctrl[:]=u[i];x.meter.prepare(d)
    return x,q,u,phases,summary,setidx
def frames(key,tag,w,spp,threads,seq):
    if key=='init':
        x=Machine(Cell());meta=dict(trace=None,config=digest(x.xml.encode()))
    else:x,q,u,labels,meta,setidx=replay(key)
    folder=OUT/'exposures'/tag;folder.mkdir(exist_ok=False,parents=True)
    renderer=Image(x,w,spp,threads);e=renderer.e;d=x.d
    try:
        for name in seq:
            k,which=name.split('_',1)
            j=-1
            if key!='init':
                j=int(which)if which.isnumeric()else len(labels)-1-labels[::-1].index(which)
                setidx(j)
            sensor=MAP[k]
            print('request',key,name,j,sensor,flush=True)
            rgb=renderer.get(sensor)
            dest=Path('reports')/('OR-'+tag+'-'+name+'.png')
            view.Image.fromarray(rgb).save(dest,compress_level=3)
            v=d.camera(sensor);mat=view.matrix(v.xpos,v.xmat)
            record=dict(**e.last,id=key,phase=str(labels[j])if key!='init'else'home',time=d.time,index=j,
              sensor=sensor,trace=meta['trace'],config=meta['config'],img=sha(dest),mount=mat,K=view.cams[sensor],
              film=e.spec['film'],left_finish=e.spec['left_finish'],bodies=e.names,implementation={**view.sources(),
              **{s:sha(s) for s in ('pistongland/capture.py','pistongland/appearance.py')}},
              transforms_sha=digest(json.dumps({n:view.matrix(d.body(n).xpos,d.body(n).xmat)for n in e.names},sort_keys=True).encode()))
            (folder/(name+'.json')).write_text(json.dumps(record,indent=2))
            print(dest,e.last['seconds'],e.last['objects'],flush=True)
    finally:renderer.close()
if __name__=='__main__':frames(sys.argv[1],sys.argv[2],*map(int,sys.argv[3:6]),sys.argv[6:])
