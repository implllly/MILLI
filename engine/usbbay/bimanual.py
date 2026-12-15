"""Alternating AC-One hands, same USB-C cell, fixed two on-wrist calibrations and original head."""
from model_paths import model_path
from .inspect_cell import *
from sight235 import DATA,project
from scipy.spatial.transform import Rotation
dual=mj.MjModel.from_xml_path(model_path(DATA/'dual.xml'));state=mj.MjData(dual)
cams=json.loads((DATA/'dual.json').read_text())
assert dual.nq==16 and [dual.joint(i).name for i in (0,8)]==['left_j1','right_j1']
def solve(p,side,theta,gap):
 return ik(*((np.array(p)-[0,500*(side=='L'),0])*.001),theta,gap*.001)
def pose(side,u,angle=0):
 x,y,z,gap=u
 xyz=offset(x-14,y,z-1.5)
 # Two ways to grip the flat overmould, with opposite camera incidence.
 q=solve(xyz,side,A+angle*np.pi,gap)
 return q
def parked(side):return solve([269,206 if side=='L'else-206,114],side,0.,28.)
def apply_pair(qL,qR):
 q=np.r_[qL,qR]
 assert np.all((q>=dual.jnt_range[:,0])&(q<=dual.jnt_range[:,1])),q
 state.qpos[:]=q;mj.mj_forward(dual,state)
 return q
steps={'Rest':[-104,16,23,28.],'Take':[-104,16,0,12.04],'Lift':[-104,16,16,12.04],
       'Carry':[-64,8,16,12.04],'Align':[-12,0,0,12.04],'Close':[-4,0,0,12.04]}
def get(k):
 side=k[0];name=k[1:].replace('Head','')
 if name=='Board':u=[-22,-6,30,80.]
 else:u=steps[name]
 active=pose(side,u,int(side=='R'))
 q=apply_pair(active,parked('R')) if side=='L' else apply_pair(parked('L'),active)
 p=offset(*u[:3]) if name not in ('Rest','Board')else P
 sensor='head' if 'Head'in k else ('left_wrist' if side=='L' else 'right_wrist')
 return sensor,q,matrix(p*.001,H)
def capture_both(name,w,spp,threads,names):
 dst=Path('experiments/usbbay')/name;dst.mkdir(exist_ok=False,parents=True)
 for k in names:print(k,get(k)[1].round(4),flush=True)
 engine=Rack(w,spp,threads,dual,cams)
 try:
  for k in names:
   cam,q,engine.plug=get(k);img=engine.capture(state,cam)
   p=Path('reports')/('TC-'+name+'-'+k+'.png')
   Image.fromarray(img).save(p,compress_level=3)
   measure=dict(**engine.last,exposure=k,sensor=cam,plug=engine.plug,q=q.tolist(),tcp_mm={a:(state.site(a+'_tcp').xpos*1000).tolist()for a in ('left','right')},
       mount=matrix(state.camera(cam).xpos,state.camera(cam).xmat),K_640=cams[cam]['K'],resolution=[w,w*3//4],
       sha256=hashlib.sha256(p.read_bytes()).hexdigest(),state='static kinematic layout only')
   (dst/(k+'.json')).write_text(json.dumps(measure,indent=2))
   print(p,measure['objects'],measure['projection'],measure['seconds'],flush=True)
 finally:engine.close()
if __name__=='__main__':capture_both(sys.argv[1],*map(int,sys.argv[2:5]),sys.argv[5:])
