"""Collision screen of tool mounts. No runtime control or selection on task outcomes."""
from .robots import *
from usbbay.station import cams
import itertools
def projection(s,name='head'):
    cam=s.d.camera(name);K=np.array(cams[name]['K'])
    p=[]
    for u in np.array([s.c.source,[0.,0.,3.],[-80.,0.,3.],np.array(s.c.source)+[-80.,0.,0.],[-40.,0.,4.]]):
        v=cam.xmat.reshape(3,3).T@(s.c.world(u)-cam.xpos*1000)*[1,-1,-1]
        xy=(K@v)[:2]/v[2]if K.shape==(3,3)else v[:2]/v[2]*K[:2]+K[2:4]
        p.append([*xy,v[2]])
    return np.array(p)
def samples(c,high=False):
    cast=Motion(dt=.001,pace=.55 if high else .095,tight=22.02)
    pts=list(path(c,cast))
    for key,start,end in [('pre',c.home(),c.start()),('pickup',c.start(),pts[0][1])]:
        for u in np.linspace(start,end,15 if high else 6):yield key,u
    yield from pts[::(5 if high else 12)]
    for u in np.linspace(pts[-1][1],c.home(),20 if high else 6):yield 'clear',u
def screen(c,high=False):
    t=Pair(c);m=t.m;d=t.d;g=np.ones(16)*9.
    hi=[];err=0.;seen={};homes=None;peak=(0.,'')
    views={}
    for k,u in samples(c,high):
        try:t.place(u)
        except Exception as e:raise ArithmeticError(k,type(e).__name__,str(e)[:18])
        if k not in views:
            views[k]=np.round(projection(t),1).tolist()
        err=max(err,float(np.max(np.abs(t.tools()-u))))
        gap=np.minimum(d.ctrl-m.actuator_ctrlrange[:,0],m.actuator_ctrlrange[:,1]-d.ctrl)
        g=np.minimum(g,gap)
        for h,n in t.collisions().items():
            if n<.1 or ('spine'in h and 'edge'in h):continue
            if n>peak[0]:peak=(n,k+'/'+h)
            seen[h]=max(n,seen.get(h,0.))
    return err,round(float(g.reshape(2,8)[:,:6].min()),4),len(seen),peak,views
def sweep(tag):
    nums=0;bad={};root=OUT.parent/'layout';root.mkdir(exist_ok=True)
    out=(root/(tag+'.jsonl')).open('x')
    tests=itertools.product([35.,53.,67.,20.],[12.,23.,32.],[(9.,11.),(27.,13.),(10.,36.)],[(-103.,64.,-12.),(-123.,66.,-31.),(-111.,44.,-43.)])
    for yaw,neutral,(dx,dy),(bearing,back,oy)in tests:
        c=Setup(yaw=yaw,neutral=neutral,dx=dx,dy=dy,bearing=bearing,back=back,offset_y=oy)
        try:h=screen(c);nums+=1
        except Exception as e:
            j=str(e)[:35];bad[j]=bad.get(j,0)+1;continue
        print(json.dumps([asdict(c),h]),file=out,flush=True)
        if h[2]==0 or nums<=2:print(nums,yaw,neutral,dx,dy,bearing,back,oy,'gates',round(h[0],6),h[1:4],flush=True)
    print('summary',nums,bad,flush=True)
if __name__=='__main__':sweep(sys.argv[1])
