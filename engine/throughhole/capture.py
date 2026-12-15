"""Only the calibrated head and wrist optical centres. No camera pose override."""
from usbbay.bimanual import Rack,cams,matrix,Image
from .model import *
import sys
def eye(s,w,spp,threads,opts=None):
    c=s.c
    extras=dict(task='icsp',C=c.at.tolist(),A=np.deg2rad(c.angle),P=c.world(c.src).tolist(),part=asdict(c))
    if opts:extras.update(opts)
    e=Rack(w,spp,threads,s.m,cams,extras)
    e.names+=['header','blade0','blade1'];e.plug=np.eye(4).tolist()
    return e
def render(s,e,cam):
    if cam not in ('head','left_wrist','right_wrist'):raise ValueError(cam)
    if s.m.body(s.m.cam(cam).bodyid.item()).name!=cams[cam]['parent']:raise RuntimeError('camera link')
    return e.capture(s.d,cam)
def frames(trace,folder,width,spp,threads,names):
    pack=OUT/trace;fp=pack/'trace.npz';z=np.load(fp)
    meta=json.loads((pack/'info.json').read_text())
    assert hashlib.sha256(fp.read_bytes()).hexdigest()==meta['trace']
    c=Config(**meta['model']);s=Station(c)
    assert hashlib.sha256(s.xml.encode()).hexdigest()==meta['model_sha']
    d=s.d;cam0='left_wrist' if not s.a else 'right_wrist'
    dest=ROOT/'images'/folder;dest.mkdir(exist_ok=False,parents=True)
    e=eye(s,width,spp,threads)
    try:
        for label in names:
            view,which=label.split('_',1);cam=dict(h='head',w=cam0,o='right_wrist'if cam0=='left_wrist'else'left_wrist')[view]
            idx=int(which) if which.isnumeric()else np.flatnonzero(z['phase']==which)[-1]
            q=z['qpos'][idx];d.qpos[:]=q;mj.mj_forward(s.m,d)
            img=render(s,e,cam)
            name='ICSP-'+folder+'-'+label+'.png';path=Path('reports')/name
            Image.fromarray(img).save(path,compress_level=2)
            a=d.camera(cam)
            entry=dict(**e.last,source=trace,pose_sha=hashlib.sha256(q.tobytes()).hexdigest(),trace=meta['trace'],image=hashlib.sha256(path.read_bytes()).hexdigest(),
                camera=cam,index=int(idx),phase=str(z['phase'][idx]),time=float(z['time'][idx]),mount=matrix(a.xpos,a.xmat),calibration=cams[cam],width=width)
            (dest/(label+'.json')).write_text(json.dumps(entry,indent=2))
            print(name,cam,entry['phase'],entry['seconds'],entry['objects'],entry['projection'],flush=True)
    finally:e.close()
if __name__=='__main__':frames(*sys.argv[1:3],*map(int,sys.argv[3:6]),sys.argv[6:])
