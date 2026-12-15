"""Only AC-One's three factory cameras can expose images. Development previews use saved joint states."""
from .meter import *
from benchview import cameras as view
from contactgeo import compiled
MAP={'l':'left_wrist','r':'right_wrist','h':'head'}
class Image:
    def __init__(self,a,w,spp,threads,diagnostic=False):
        self.a=a;c=a.c
        solids=list(compiled(a.m,lambda part,k:part.startswith(('edge','probe','stage','finger','cassette'))))
        spec=dict(task='microstage',part=asdict(c),C=c.at.tolist(),P=c.world(c.target).tolist(),A=math.radians(c.yaw),
            solid=solids,backwall='optical')
        self.e=view.Sensors(w,spp,threads,a.m,spec,diagnostic)
    def get(self,k):return self.e.capture(self.a.d,k)
    def close(self):self.e.close()
def draft(key,w,spp,n,tag,batch):
    with np.load(OUT/f'pilots/{key}.npz')as f:
        a=Rig(Deck(**json.loads(f['design'].item())));m=a.m;d=a.d
        q=f['q'];u=f['commands'];phase=list(f['phases'])
    im=Image(a,w,spp,n)
    try:
        for name in batch:
            k,at=name.split('_',1);cam=MAP[k]
            i=int(at)if at.isdigit()else len(phase)-1-phase[::-1].index(at)
            d.qpos[:]=q[i];d.ctrl[:]=u[i];d.time=.001*(1+i);mj.mj_forward(m,d)
            rgb=im.get(cam);dest=Path('reports')/('MS-debug-'+tag+'-'+name+'.png')
            view.Image.fromarray(rgb).save(dest)
            print('preview',dest,i,im.e.last['seconds'],im.e.last['projection'],flush=True)
    finally:im.close()
if __name__=='__main__':draft(sys.argv[1],*map(int,sys.argv[2:5]),sys.argv[5],sys.argv[6:])
