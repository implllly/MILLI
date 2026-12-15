"""The same cable, socket, arm and cameras in the live benchmark and recorded runs."""
from .workcell import *
from .bimanual import Rack,matrix,Image,cams
def eye(x,w,spp,threads,opts=None):
    c=x.c
    spec=dict(task={'c':'typec','a':'typea'}[c.item],C=c.origin.tolist(),A=np.deg2rad(c.angle),P=c.world(c.source()).tolist(),points=c.cord+1)
    if opts:spec.update(opts)
    if getattr(c,'shield',None)=='formed4':
        from contactgeo import c_inner
        spec['inner']=c_inner(x.m)
    e=Rack(w,spp,threads,x.m,cams,spec)
    if 'inner'in spec:e.names=sorted(set(e.names)|{t['part']for t in spec['inner']})
    return e
def render(x,e,cam):
    if cam not in ('left_wrist','right_wrist','head'):raise ValueError(cam)
    if x.m.body(x.m.cam(cam).bodyid.item()).name!=cams[cam]['parent']:raise RuntimeError('camera link')
    d=x.d
    e.plug=matrix(d.body('plug').xpos,d.body('plug').xmat);e.tether=x.cable().tolist()
    return e.capture(d,cam)
def proof(trace,job,w,spp,threads,names):
    path=OUT/trace
    info=json.loads(path.with_suffix('.json').read_text());c=plan(**info['model'])
    x=Live(c);d=x.d
    fp=path.with_suffix('.npz')
    sha=hashlib.sha256(fp.read_bytes()).hexdigest()
    f=OUT.parent/'eyes'/job;f.mkdir(parents=True,exist_ok=False)
    z=np.load(fp);names0=z['phase'];active='left_wrist'if c.hand=='L'else'right_wrist'
    e=eye(x,w,spp,threads)
    try:
        for key in names:
            view,which=key.split('_')
            cam=dict(h='head',w=active,o='right_wrist'if c.hand=='L'else'left_wrist')[view]
            i=int(which)if which.isnumeric()else int(np.flatnonzero(names0==which)[-1])
            d.qpos[:]=z['qpos'][i];mj.mj_forward(x.m,d)
            assert np.max(abs(x.pose()-z['actual'][i]))<1.e-7
            image=render(x,e,cam)
            name='USB-'+job+'-'+key+'.png'
            fn=Path('reports')/name;Image.fromarray(image).save(fn,compress_level=2)
            entry=dict(**e.last,id=trace,trace=sha,index=i,phase=str(names0[i]),time=float(z['time'][i]),
                       pose=hashlib.sha256(d.qpos.tobytes()).hexdigest(),img=hashlib.sha256(fn.read_bytes()).hexdigest(),cam=cam,width=w,
                       matrix=matrix(d.camera(cam).xpos,d.camera(cam).xmat),calibration=cams[cam])
            (f/(key+'.json')).write_text(json.dumps(entry,indent=2))
            print(name,cam,i,names0[i],entry['seconds'],entry['objects'],entry['projection'],flush=True)
    finally:e.close()
if __name__=='__main__':proof(*sys.argv[1:3],*map(int,sys.argv[3:6]),sys.argv[6:])
