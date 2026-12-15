"""Fast development previews, excluded from scored sequences."""
from .path import *
from benchview import cameras as view
from contactgeo import compiled
MAP={'l':'left_wrist','r':'right_wrist','h':'head'}
class Image:
    def __init__(self,a,w,spp,threads,diagnostic=False):
        self.a=a;c=a.c
        tool=list(compiled(a.m,lambda part,k:part.startswith(('pinch','cage','keeper','ear'))))
        spec=dict(task='wirepath',part=asdict(c),C=c.at.tolist(),P=c.world(c.boot).tolist(),A=math.radians(c.yaw),solid=tool,backwall='common')
        self.e=view.Sensors(w,spp,threads,a.m,spec,diagnostic)
    def get(self,k):return self.e.capture(self.a.d,k)
    def close(self):self.e.close()
def draft(key,w,spp,n,batch):
    with np.load(OUT/f'pilots/{key}.npz')as f:
        a=Rig(Plate(**json.loads(f['cfg'].item())));m=a.m;d=a.d
        q=f['q'];u=f['command'];phase=list(f['phase'])
    im=Image(a,w,spp,n)
    try:
        for name in batch:
            k,at=name.split('_',1);cam=MAP[k]
            i=int(at)if at.isdigit()else len(phase)-1-phase[::-1].index(at)
            d.qpos[:]=q[i];d.ctrl[:]=u[i];d.time=.001*(1+i);mj.mj_forward(m,d)
            rgb=im.get(cam);dest=Path('reports')/('WP-debug-'+key+'-'+name+'.png')
            view.Image.fromarray(rgb).save(dest)
            print('preview',dest,i,im.e.last,flush=True)
    finally:im.close()
if __name__=='__main__':draft(sys.argv[1],*map(int,sys.argv[2:5]),sys.argv[5:])
