"""Scene-independent wrist attachments and per-trajectory FoV checks for RJ45.
Visibility scores here are upper bounds from projected feature samples, before occlusion by the fingers.
"""
from itertools import product
from .rj_reference import *
from precisionbench.ethernet import CAM
from ethernet.roll import Cell,Run
import mujoco as mj
BODIES=dict(S01='ac',S02='l5',S03='piper',S04='panda')
def intrinsic(a,cam):
    return np.array(a.onboard.cameras[cam].K640),np.array([640.,480.])
def points(a):
    obj=a.d.body('plug')
    def samples(lo,hi,x,y,z):
        return obj.xpos+.001*np.array(list(product(np.linspace(lo,hi,x),y,z)))@obj.xmat.reshape(3,3).T
    plug=samples(-9.,-.5,4,[-3.,0.,3.],[-4.,0.,4.])
    boot=samples(-31.,-23.,4,[-4.,0.,4.],[-5.,0.,5.])
    port=.001*(a.c.target()+np.array(list(product([0.],[-4.,0.,4.],[-5.,0.,5.])))@a.c.H.T)
    return np.concatenate((plug,boot,port))
def lin(a,cam,pts):
    eye=a.d.camera(cam);k,wh=intrinsic(a,cam)
    q=(pts-eye.xpos)@eye.xmat.reshape(3,3)
    z=-q[:,2]
    pix=q[:,:2]*np.array([k[0],-k[1]])/np.maximum(1.e-9,z[:,None])+k[2:]
    uv=(pix+.5)/wh
    return uv,z
def coverage(a,name,p):
    uv,z=lin(a,name,p)
    margin=np.minimum(uv,1.-uv).min(1);margin[z<=.006]=-1.
    inframe=margin>=0.
    out=[]
    for s in (slice(0,36),slice(36,72),slice(72,None)):
        out+=list(map(float,[inframe[s].mean(),*np.mean(uv[s],0),np.min(margin[s])]))
    return out
def cameras(a):
    assert a.onboard.keys==CAM[a.c.k]
    for name,lens in a.onboard.cameras.items():
        cam=a.m.camera(name)
        assert a.m.body(cam.bodyid.item()).name==lens.parent
def trajectory(tag):
    a=Cell(nominal(BODIES[tag],'full','fixture',0));cameras(a)
    path=ROOT/'rj'/tag;g=read(path/'plan.json')
    assert g['config']['options']['arm']==a.c.k
    with np.load(path/'witness.npz')as z:q=z['q'];t=z['t']
    data=[]
    for i,x in enumerate(q):
        a.d.qpos[:]=x;mj.mj_fwdPosition(a.m,a.d)
        p=points(a)
        data.append([coverage(a,cam,p)for cam in CAM[a.c.k]])
    y=np.array(data);assert np.isfinite(y).all()
    phases={k:4*b for k,i,b in g['events']};phases['init']=0
    return dict(summary=sha(path/'summary.json'),witness=sha(path/'witness.npz'),case=tag,robot=a.c.k,
      phases=phases,cameras=CAM[a.c.k],stats={k:y[i].tolist()for k,i in phases.items()},
      time=t.tolist(),projection=y.tolist(),model=sha(__file__))
def run(folder):
    path=ROOT/folder;path.mkdir(exist_ok=False)
    for k in BODIES:
        d=trajectory(k);save(path/(k+'.json'),d)
        print(k,np.round(np.array([v[1][::4]for v in (d['stats'][j]for j in ('init','load','raised','handoff','hold','rest'))]),2).tolist(),flush=True)
if __name__=='__main__':run(sys.argv[1])
