"""Render exclusively through AC-One's fixed cameras, preserving the compiled dimensions and moving frames."""
from .evidence import *
from .finish import skin
from benchview import cameras as view
from contactgeo import compiled
MAP={'h':'head','l':'left_wrist','r':'right_wrist'}
def scene(a):
    c=a.c
    keep=('shoe0','shoe1','point0','point1','stylus','inspection','nest','feeder')
    solids=list(compiled(a.m,lambda part,k:part in keep))
    assert sum(g['n'].startswith('locator')for g in solids)==(1 if c.profile=='missing'else 2)
    for j in range(2):
        target=heads(c,j)
        if target is None:continue
        g=next(v for v in solids if v['n']=='locator'+str(j))
        p=np.array(g['coord']);pts=np.array(g['v'])@p[:3,:3].T+p[:3,3]-[*c.dowels[j],0.]
        from scipy.spatial import cKDTree
        err=cKDTree(pts).query(target)[0].max()
        assert err<.000025,err
    return dict(task='datumplate',part=asdict(c),C=c.at.tolist(),P=c.world(c.target).tolist(),A=math.radians(c.yaw),
          solid=solids,outer=skin(c),rings=c.centers.tolist(),backwall='toolroom')
class Image:
    def __init__(self,a,w,spp,threads,diagnostic=False):
        self.a=a;self.e=view.Sensors(w,spp,threads,a.m,scene(a),diagnostic)
    def get(self,k):return self.e.capture(self.a.d,k)
    def close(self):self.e.close()
def restored(k):
    cfg,m=record(k);a=Rig(Nest(**cfg['trial']['design']))
    assert digest(a.xml.encode())==cfg['model']
    with np.load(STORE/k/'trace.npz')as f:
        q=f['qpos'];v=f['qvel'];u=f['commands'];names=list(f['phases'])
    def locate(stage):
        i=int(stage)if stage.isdigit()else len(names)-1-names[::-1].index(stage)
        assert 0<=i<len(q)
        d=a.d;d.qpos[:]=q[i];d.qvel[:]=v[i];d.ctrl[:]=u[i];d.time=.001*(i+1)
        mj.mj_forward(a.m,d)
        return i
    return a,names,m,locate
def draft(k,tag,w,spp,n,batch):
    a,ph,m,locate=restored(k)
    im=Image(a,w,spp,n)
    try:
        for name in batch:
            key,at=name.split('_',1);cam=MAP[key]
            i=locate(at);rgb=im.get(cam);dest=Path('reports')/('DP-debug-'+tag+'-'+name+'.png')
            assert not dest.exists()
            view.Image.fromarray(rgb).save(dest)
            print('preview',dest,i,im.e.last['seconds'],im.e.last['projection'],flush=True)
    finally:im.close()
if __name__=='__main__':draft(sys.argv[1],sys.argv[2],*map(int,sys.argv[3:6]),sys.argv[6:])
