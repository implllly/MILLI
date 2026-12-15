"""Review board poses with physical arm limits and onboard cameras only.
Robot kinematics and finite aperture projections, no new virtual observation.
Each view is an upper bound before adding cable, plug, case and fixtures.
"""
from reach235 import *
from math import radians,pi,sin,cos
samples={'RJ45':([398.,-5.,68.],11.8,10.,29.,12.),'USB-C':([392.,-8.,48.],8.34,2.56,14.,11.)}
def pose(o,back,theta,b,g):
 u=np.array([cos(theta),sin(theta),0])
 t=np.r_[(o-(back+b)*u)*1e-3,theta+np.pi,g*1e-3]
 try:q=ik(*t)
 except ValueError:return None
 if np.any((q<m.jnt_range[:,0])|(q>m.jnt_range[:,1])):return None
 d.qpos[:8]=q;mj.mj_forward(m,d)
 assert np.linalg.norm(d.site('right_tcp').xpos-t[:3])<.00005
 return float(np.rad2deg(np.min(np.minimum(q[:6]-m.jnt_range[:6,0],m.jnt_range[:6,1]-q[:6]))))
def sight(cam,o,w,h,theta):
 p,Q=ft(d,cam)
 face=np.array([cos(theta),sin(theta),0])
 side=np.array([-face[1],face[0],0])
 dots=(np.array(o)+np.array([side*x*w+np.array([0,0,y*h])for x in np.linspace(-.5,.5,9)for y in np.linspace(-.5,.5,5)]))*.001
 front=bool((np.array(o)*.001-p)@face>0)
 uv=project(d,cam,dots,640)
 visible=0;block={}
 for uv0,a in zip(uv,dots):
  v=a-p;r=np.linalg.norm(v)
  if v@Q[:,2]<=0 or not front or min(uv0)<0 or uv0[0]>=640 or uv0[1]>=480:continue
  # Begin at camera near plane to avoid counting the lens's own CAD window (two walls at 0.28 mm and 4 mm were checked).
  near=.006/(Q[:,2]@(v/r))
  idx=np.full(1,-1,np.int32)
  dist=mj.mj_ray(m,d,p+near*v/r,v/r,np.array([0,0,1,0,0,0],np.uint8),True,-1,idx)
  if dist<0 or dist>r-near:visible+=1
  else:
   n=m.geom(int(idx[0])).name;block[n]=block.get(n,0)+1
 return dict(uv=np.round(uv.mean(0),1).tolist(),wh=np.round(np.ptp(uv,axis=0),2).tolist(),area=round(abs(np.linalg.det(np.vstack([uv[4]-uv[0],uv[-1]-uv[4]]))),2),front=front,seen=visible,occluded=block)
def sweep():
 data=[]
 for task,(o,w,h,b,g)in samples.items():
  for deg in [0,-22,-28,-32,-36,-38,-40,-42,-44,-46,-50,-55,-60]:
   for u in [110,70,40,25,15,8,4,0]:
    theta=radians(deg)
    margin=pose(o,u,theta,b,g)
    if margin is None:continue
    data.append(dict(task=task,yaw=deg,standoff=u,margin=round(margin,3),xyz_mm=(d.site('right_tcp').xpos*1000).round(3).tolist(),**{cam:sight(cam,o,w,h,theta)for cam in ['head','right_wrist']}))
 (F/'sight6mm.json').write_text(json.dumps(data,indent=2))
 for tag in samples:
  for i in sorted(set(a['yaw']for a in data if a['task']==tag)):
   a=[z for z in data if z['yaw']==i and z['task']==tag]
   print(tag,i,'n',len(a),'margin',min(z['margin']for z in a),'head',','.join(str(z['head']['seen'])for z in a),'wrist',','.join(str(z['right_wrist']['seen'])for z in a))
if __name__=='__main__':sweep()
