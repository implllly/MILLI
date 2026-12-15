"""Capture an engineering layout at explicitly solved AC-One arm poses; no external views."""
import sys,os,json,subprocess,hashlib,tempfile,time
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path('.').resolve()))
from runtime_paths import RGB_PYTHON
from sight235 import m,d,ik,mj
from precisioncell.rays import RayEyes,matrix,CAMERAS
from PIL import Image
from types import SimpleNamespace

A=np.deg2rad(-55.);yaw=A+np.pi
C=np.array([392.,-8.,48.]);U=np.r_[np.cos(A),np.sin(A),0.]
V=np.r_[-U[1],U[0],0.];Z=np.r_[0.,0.,1.];H=np.stack([U,V,Z],1)
def offset(x=0,y=0,z=0):return C+H@np.r_[x,y,z]
P=offset(-104,16,0)
def t(x,y,z,g):return (*offset(x,y,z),yaw,g)
poses={'Head':('head',(327,-145,114,0.,22.)),
 'Tray':('right_wrist',t(-118,16,12,28)),
 'Grasp':('right_wrist',t(-118,16,0,12.04)),
 'Wrist':('right_wrist',t(-26,0,0,12.04)),
 'Inspect':('right_wrist',t(-40,0,9,30)),
 'Approach':('head',t(-26,0,0,12.04)),
 'Near':('right_wrist',t(-18,0,0,12.04))}
poses.update(Board=('right_wrist',t(43,7,21,80)),Overview=('right_wrist',t(31,8,35,78)),
            Tool=('right_wrist',t(-102,20,11,40)))
def pitchpose(beta,x,y,z,gap):
 from ethernet.arms import make_root,Robot,rot
 _,spec,home=make_root("ac",.000025)
 arm=Robot("ac",m,spec,home);arm.att=H@rot(-beta)@arm.fixed
 e,q,w=arm.seedq(offset(x,y,z),4)
 assert e<3.e-6,(beta,e,w)
 return arm.joints(q,gap)
def plug(k):
 p=offset(-9) if k in ('Guide','Clamped') else offset(-4) if k=='Near'else offset(-12) if k in ('Wrist','Approach') else P
 return matrix(p*.001,H)
class Rack(RayEyes):
 def capture(self,d,name):
  if name not in self.s.cameras:raise ValueError('Cannot use an off-robot view')
  c=d.camera(name)
  req=dict(camera=name,K=self.s.cameras[name]['K'],mount=matrix(c.xpos,c.xmat),
    transforms={n:matrix(d.body(n).xpos,d.body(n).xmat)for n in self.names},seq=self.order)
  req["transforms"]["cable"]=self.plug
  if hasattr(self,"tether"):req["tether"]=self.tether
  self.proc.stdin.write(json.dumps(req)+'\n');self.proc.stdin.flush()
  self.last=self.read('FRAME')
  assert self.last['seq']==self.order and self.last['projection']<.004
  self.order+=1
  with Image.open(self.dd/'output.png')as im:
   assert im.size==(self.width,self.width*3//4)
   assert im.mode=='RGBA'and im.getchannel('A').getextrema()==(255,255),'No compositing'
   return np.asarray(im.convert('RGB')).copy()
 def __init__(self,w,spp,threads,m=m,cams=CAMERAS,extra=None):
  self.width=w;self.temp=tempfile.TemporaryDirectory(prefix="ethernet-");self.dd=Path(self.temp.name)
  self.site=False;self.s=SimpleNamespace(cameras=cams)
  bodies=[dict(type='robot',body=m.body(m.geom_bodyid[i]).name,link=m.mesh(m.geom_dataid[i]).name) for i in range(m.ngeom)if m.geom_group[i]==2 and m.geom_type[i]==mj.mjtGeom.mjGEOM_MESH]
  self.names=sorted({q['body']for q in bodies});self.order=0
  self.spec=dict(scene='usb',shapes=bodies,items={},variation=0,dim=False,width=w,spp=spp,threads=threads,
    light=.92,warm=.018,A=A,C=C.tolist(),P=P.tolist())
  if extra:self.spec.update(extra)
  (self.dd/'scene.json').write_text(json.dumps(self.spec))
  self.proc=subprocess.Popen([str(RGB_PYTHON),'-u','usbbay/render.py',str(self.dd)],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,bufsize=1,text=True,env={**os.environ,'CUDA_VISIBLE_DEVICES':'','PYTHONNOUSERSITE':'1'})
  self.read('READY')
def apply(t):
 if len(t)==8:
  q=np.array(t)
  assert np.all((q>=m.jnt_range[:,0])&(q<=m.jnt_range[:,1]))
  d.qpos[:]=q;mj.mj_forward(m,d);return q
 q=ik(*np.r_[np.array(t[:3])*.001,t[3],t[4]*.001])
 assert np.all((q>=m.jnt_range[:,0])&(q<=m.jnt_range[:,1])),q
 d.qpos[:8]=q;mj.mj_forward(m,d)
 assert np.linalg.norm(d.site("right_tcp").xpos-np.array(t[:3])*.001)<.00005
 return q
def capture(name,w,spp,threads,names):
 r=Path('reports');dst=Path('experiments/usbbay')/name;dst.mkdir(exist_ok=False,parents=True)
 for k in names:
  if k in ('Guide','Clamped','Edge'):
   data=(35,-8,7,13.5,61.) if k=='Edge'else (10,-23.,0,-1.10,12.04)
   poses[k]=('head' if k=='Clamped' else 'right_wrist',pitchpose(*data))
  print(k,apply(poses[k][1]),flush=True)
 engine=Rack(w,spp,threads)
 try:
  for k in names:
   cam,t=poses[k];q=apply(t);engine.plug=plug(k);img=engine.capture(d,cam);p=r/('TC-'+name+'-'+k+'.png')
   Image.fromarray(img).save(p,compress_level=3)
   row=dict(**engine.last,exposure=k,sensor=cam,plug=engine.plug,q=q.tolist(),tcp_mm=(d.site("right_tcp").xpos*1000).tolist(),
       mount=matrix(d.camera(cam).xpos,d.camera(cam).xmat),K_640=CAMERAS[cam]['K'],resolution=[w,w*3//4],
       sha256=hashlib.sha256(p.read_bytes()).hexdigest(),state='static layout, unvalidated')
   (dst/(k+'.json')).write_text(json.dumps(row,indent=2))
   print(p,row['objects'],row['projection'],row['seconds'],flush=True)
 finally:engine.close()
if __name__=='__main__':capture(sys.argv[1],*map(int,sys.argv[2:5]),sys.argv[5:])
