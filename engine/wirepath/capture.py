"""Only recorded on-board views. Check swept-jacket vertices and facet centers against the physical capsule union."""
from .preview import *
from .verify import *
from .surface import sweep
def provenance_rgb():
    return {**view.sources(),**{k:sha(k)for k in ['wirepath/appearance.py','wirepath/surface.py','wirepath/preview.py',
        'wirepath/capture.py','contactgeo.py','/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf','usbbay/bimanual.py']}}
def restored(k):
    cfg,ref=record(k)
    a=Rig(Plate(**cfg['trial']['design']))
    assert digest(a.xml.encode())==cfg['model']
    with np.load(STORE/k/'trace.npz')as f:
        q=f['qpos'];v=f['qvel'];u=f['commands'];names=list(f['phases'])
    def locate(stage):
        i=int(stage)if stage.isdigit()else len(names)-1-names[::-1].index(stage)
        assert 0<=i<len(q)
        d=a.d;d.qpos[:]=q[i];d.qvel[:]=v[i];d.ctrl[:]=u[i];d.time=.001*(i+1)
        mj.mj_forward(a.m,d)
        return i
    return a,names,ref,locate
def error(a):
    d=a.d;m=a.m;c=a.c;b=m.body('span0').id
    fr=np.empty((c.n,3,4));fr[:,:3,:3]=d.xmat[b:b+c.n].reshape(-1,3,3);fr[:,:3,3]=d.xpos[b:b+c.n]*1.e3
    vertices=sweep(fr,c.h,c.r)
    def off(f):
        p=f.reshape(-1,3)
        errors=[]
        for group in np.array_split(p,8):
            v=group[:,None,:]-fr[None,:,:3,3]
            u=np.sum(v*fr[None,:,:3,0],axis=-1).clip(0.,c.h)
            s=np.linalg.norm(v-fr[None,:,:3,0]*u[:,:,None],axis=-1).min(1)-c.r
            errors.extend(s)
        return float(np.max(np.abs(errors))*1000.)
    mid=(vertices[1:]+vertices[:-1]+np.roll(vertices[1:],1,1)+np.roll(vertices[:-1],1,1))*.25
    return dict(vertices_um=off(vertices),quad_center_um=off(mid),vertices=vertices.size//3,quads=mid.size//3)
def capture(k,tag,w,spp,n,names):
    a,ph,m,locate=restored(k);c=a.c;d=a.d
    out=OUT/'exposures'/tag;out.mkdir(exist_ok=False,parents=True)
    src=provenance_rgb();im=Image(a,w,spp,n);e=im.e
    try:
        for name in names:
            sensor,phase=name.split('_',1);key=MAP[sensor];i=locate(phase);q=error(a)
            print('capture',k,key,i,q,flush=True)
            rgb=im.get(key)
            dest=Path('reports')/('WP-'+tag+'-'+name+'.png');assert not dest.exists() and src==provenance_rgb()
            view.Image.fromarray(rgb).save(dest,compress_level=3)
            cam=d.camera(key);tf={n:view.matrix(d.body(n).xpos,d.body(n).xmat)for n in e.names}
            data=dict(**e.last,id=k,phase=str(ph[i]),time=d.time,index=i,sensor=key,trace=m['trace'],config=m['config'],img=sha(dest),
                      mount=view.matrix(cam.xpos,cam.xmat),K=view.cams[key],film=e.spec['film'],left_finish=e.spec['left_finish'],
                      implementation=src,transforms_sha=digest(json.dumps(tf,sort_keys=True).encode()),hull=q)
            save(out/(name+'.json'),data)
            print('recorded',dest,rgb.shape,e.last['seconds'],e.last['projection'],flush=True)
    finally:im.close()
if __name__=='__main__':capture(sys.argv[1],sys.argv[2],*map(int,sys.argv[3:6]),sys.argv[6:])
