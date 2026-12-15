"""One-axis compliance testing machine. Both connector ends are real finite-thickness contact mechanisms.
Only the actuator setpoint moves. A pull test is performed by reversing the same drive.
"""
from .components import *
from . import typec
import json
def build(c,neutral=False,y=0,z=0,flip=False,roll=0.,pitch=0.,yaw=0.,drive=62000.):
 a=Model(c)
 if c.part=='c':geometry=typec
 else:from . import typea as geometry
 a.root.find('option').set('gravity','0 0 0')
 s=body(a.w,'receptacle')
 geometry.receptacle(a,s)
 p=body(a.w,'plug',(0,y,z),np.deg2rad([roll+180.*flip,pitch,yaw]))
 from scipy.spatial.transform import Rotation
 axis=Rotation.from_euler('XYZ',[roll+180.*flip,pitch,yaw],degrees=True).as_matrix()[0]
 node(p,'joint',name='slide',type='slide',axis=axis,armature=.011,damping=0.)
 geometry.plug(a,p)
 node(a.act,'position',name='test_drive',joint='slide',kp=drive,kv=34.,forcerange=(-43.,43.),forcelimited='true')
 m=mj.MjModel.from_xml_string(xml.tostring(a.root,encoding='unicode'));d=mj.MjData(m)
 j=m.joint('slide').qposadr.item()
 d.qpos[j]=d.ctrl[0]=-.00085;mj.mj_forward(m,d)
 return a,m,d,j
def smoke(c,vel=12.5,**kw):
 a,m,d,j=build(c,**kw)
 nm=[m.geom(i).name for i in range(m.ngeom)];f=np.zeros(6)
 print('dimensions',c.part,'bodies',m.nbody,'geoms',m.ngeom,'facets',m.nmeshface,'degrees',m.nv,'initial collisions',d.ncon,flush=True)
 start=time.time();x=-.85;end=c.spec.nominal+.20
 dx=vel*.00025;step=round(.00025/m.opt.timestep)
 for target in [end,-.85]:
    n=int(np.ceil(abs(target-x)/dx))
    trace=[];peak=-1.;last=-1
    for i,v in enumerate(np.linspace(x,target,n+1)[1:]):
        d.ctrl[0]=v*.001
        mj.mj_step(m,d,nstep=step)
        if d.warning.number.any():raise ValueError(d.warning.number)
        labels=[]
        if d.ncon:
            q=int(np.argmin(d.contact.dist))
            labels=[nm[g]for g in d.contact.geom[q]]
            if -1.e6*d.contact.dist[q]>peak:
                peak=-1.e6*d.contact.dist[q];info=(labels,v,d.qpos[j]*1e3)
        if i%n==0 or i==n-1 or int(v*2)!=last:
            print('%.3f -> %.4f F=%.3f contacts=%d'%(v,1000*d.qpos[j],d.actuator_force[0],d.ncon),labels,flush=True)
        last=int(v*2)
        trace.append([v,d.qpos[j]*1000,d.actuator_force[0],d.ncon])
    if peak<0:info=None
    tt=np.array(trace)
    print('cycle',target,'force',tt[:,2].min(),tt[:,2].max(),'peak',peak,info,'elapsed',round(time.time()-start,2),flush=True)
    x=target
if __name__=='__main__':smoke(Build(**json.loads(sys.argv[1])),**json.loads(sys.argv[2]))
