"""AC-One held still for feasibility checks only. No policy, no external camera."""
from model_paths import model_path
import sys,json,mujoco as mj,numpy as np
from pathlib import Path
sys.path.insert(0,str(Path("workbench").resolve()))
from precisioncell.control import ik,LOW,HIGH
from precisioncell.vision import ft,project,DATA
m=mj.MjModel.from_xml_path(model_path(DATA/'robot.xml'))
d=mj.MjData(m)
F=Path('experiments/h235')
def move(t):
 u=np.r_[t[:3],t[3]*1e3,t[4]]*.001
 if not(np.all(u>=LOW)and np.all(u<=HIGH)):return False
 try:q=ik(*u)
 except ValueError:return False
 if np.any((q<m.jnt_range[:,0])|(q>m.jnt_range[:,1])):return False
 d.qpos[:8]=q;mj.mj_forward(m,d)
 return np.linalg.norm(d.site('right_tcp').xpos-u[:3])<.00005
def assess(cam,o,w,h):
 p,Q=ft(d,cam)
 dots=(np.array(o)+np.array([[0,x*w,y*h]for x in np.linspace(-.5,.5,15)for y in np.linspace(-.5,.5,9)]))*.001
 uv=project(d,cam,dots,640)
 visible=0
 for uv0,a in zip(uv,dots):
  v=a-p;r=np.linalg.norm(v)
  if v@Q[:,2]<=0 or p[0]*1e3>o[0] or min(uv0)<0 or uv0[0]>=640 or uv0[1]>=480:continue
  dist=mj.mj_ray(m,d,p,v/r,np.array([0,0,1,0,0,0],np.uint8),True,-1,np.empty(1,np.int32))
  if dist<0 or dist>r:visible+=1
 return [np.round(uv.mean(0),1).tolist(),np.round(np.ptp(uv,axis=0),2).tolist(),visible]
def check(name,o,w,h,offset,g):
 a=[]
 for u in [125,82,48,24,12,5,0]:
  t=[o[0]-offset-u,o[1],o[2],0.,g];valid=move(t)
  a.append(dict(test=name,back_mm=u,tcp=t,valid=bool(valid),**({cam:assess(cam,o,w,h)for cam in ['head','right_wrist']}if valid else {})))
 return a
if __name__=='__main__':
 out=[]
 for task,v,w,h,b,g in [('RJ45',[398.,-5.,68.],11.8,10.,29.,12.),('USB-C',[392.,-8.,48.],8.34,2.56,14.,11.)]:
  out+=check(task,v,w,h,b,g)
 for r in out:print(r)
 (F/'reach.json').write_text(json.dumps(out,ensure_ascii=False,indent=2))
