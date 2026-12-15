"""AC-One onboard images synchronized to recorded H241, H243 or H245 states.
No scene solve is required to draw the stored physics. Never renders from an orbit camera.
"""
import sys
from pathlib import Path
import json
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation as Rot
from usbbay.bimanual import Rack,cams,matrix,Image,dual,parked
from free229 import new_cell,IPA,sha
OUT=Path('experiments/m3_camera')
def geom_mesh(m,idx):
    j=m.geom_dataid[idx].item();assert j>=0
    a=m.mesh_vertadr[j].item();b=m.mesh_faceadr[j].item()
    v=m.mesh_vert[a:a+m.mesh_vertnum[j]].astype(float)
    R=Rot.from_quat(np.roll(m.geom_quat[idx],-1)).as_matrix()
    v=1.e3*(v@R.T+m.geom_pos[idx])
    return v,m.mesh_face[b:b+m.mesh_facenum[j]]
def join(m,prefix):
    v=[];F=[];n=0
    for i in range(m.ngeom):
        if m.geom(i).name.startswith(prefix):
            w,f=geom_mesh(m,i);v.append(w);F.append(f+n);n+=len(w)
    return [np.vstack(v).round(7).tolist(),np.vstack(F).tolist()]
def objects(m):
    from free228 import bare_xml,ET
    from precision.thread import ROOT
    d=mj.MjData(m);mj.mj_forward(m,d)
    key=ET.fromstring(bare_xml())
    steel={g.get('mesh'):np.fromstring(key.find("asset/mesh[@name='%s']"%g.get('mesh')).get('vertex'),sep=' ').reshape(-1,3).__mul__(1000.).tolist()for g in key.findall("worldbody/body[@name='L_key']/geom")}
    boxes=[dict(name=m.geom(i).name,size=(m.geom_size[i]*1.e3).tolist(),transform=matrix(d.geom_xpos[i],d.geom_xmat[i]))for i in np.where(m.geom_bodyid==m.body('key_holder').id)[0]]
    rack=dict(steel=steel,boxes=boxes)
    return dict(key=rack,internal=join(m,'female'),external=join(m,'helix'),core=ROOT*1000.,
                 screw_bottom=-14.2,clearance=.07)
class View:
 def __init__(self,m,width,spp,threads,opts=None):
    self.d=mj.MjData(dual);self.d.qpos[:8]=parked('L')
    self.s=None
    spec=dict(task='m3',C=(m.body('fixture').pos*1.e3).tolist(),P=(m.body('feed').pos*1.e3).tolist(),A=0.,kit=objects(m))
    if opts:spec.update(opts)
    self.e=Rack(width,spp,threads,dual,cams,spec)
    self.e.names+=['screw','L_key'];self.e.plug=np.eye(4).tolist()
 def close(self):self.e.close()
 def camera(self,n):return self.d.camera(n)
 def body(self,n):return self.s.body(n)if n in ('screw','L_key')else self.d.body(n)
 def expose(self,d,cam):
    assert cam in ('head','right_wrist','left_wrist')and dual.body(dual.cam(cam).bodyid.item()).name==cams[cam]['parent']
    self.s=d;self.d.qpos[8:]=d.qpos[:8];mj.mj_forward(dual,self.d)
    err=0.
    for name in ('right_link16','right_link17','right_link18'):
        a=d.body(name);b=self.d.body(name)
        err=max(err,np.max(abs(a.xpos-b.xpos)),np.max(abs(a.xmat-b.xmat)))
    if err>1.e-8:raise RuntimeError(('calibration mismatch',err))
    return self.e.capture(self,cam),float(err)
def restore(family,trial,idx):
    z=IPA/f'{idx:03}.npz'
    directory=Path('experiments')/family/trial/f'{idx:03}'
    h=json.loads((directory/'done.json').read_text())
    meta=json.loads((directory/'config.json').read_text())
    fp=directory/'trace.npz'
    assert sha(fp)==h['trace']and sha(directory/'config.json')==h['config']
    if family=='h241':assert meta['handoff']==sha(z)
    with np.load(z) as disk:x={k:disk[k]for k in disk.files}
    m,d=new_cell(x)
    m.opt.timestep=meta.get('dt',.000125)
    with np.load(fp)as f:states=f['states']
    print(family,trial,idx,m.ngeom,states.shape,'first',h['stages'][:1],'last',h['stages'][-1:],flush=True)
    return m,d,h,states
def acquire(family,trial,idx,tag,width,samples,threads,wants):
    m,d,h,q=restore(family,trial,idx)
    if not wants:return
    dst=OUT/tag;dst.mkdir(exist_ok=False,parents=True)
    v=View(m,width,samples,threads)
    try:
        for name in wants:
            kind,stage=name.split('_',1)
            cam={'w':'right_wrist','h':'head'}[kind]
            lo,hi=next((a,b)for k,a,b in h['stages']if k==stage)
            j=np.flatnonzero((q[:,0]>lo)&(q[:,0]<=hi))[-1];row=q[j];d.time=row[1];d.qpos[:]=row[2:24]
            d.qvel[:]=row[24:44];d.ctrl[:]=row[44:52];d.qacc_warmstart[:]=row[52:]
            mj.mj_forward(m,d)
            rgb,err=v.expose(d,cam)
            fn=Path('reports')/('M3-'+tag+'-'+name+'.png')
            Image.fromarray(rgb).save(fn,compress_level=2)
            info=dict(**v.e.last,phase=stage,trace=h['trace'],row=int(j),tick=int(row[0]),time=float(row[1]),
                      img=sha(fn),arm_agreement=err,K=cams[cam],cam=cam,pose=matrix(v.camera(cam).xpos,v.camera(cam).xmat),
                      screw=matrix(d.body('screw').xpos,d.body('screw').xmat),tool=matrix(d.body('L_key').xpos,d.body('L_key').xmat))
            (dst/(name+'.json')).write_text(json.dumps(info,indent=2))
            print(fn,row[:2],v.e.last['projection'],v.e.last['seconds'],err,flush=True)
    finally:v.close()
if __name__=='__main__':
    acquire(*sys.argv[1:3],int(sys.argv[3]),sys.argv[4],*map(int,sys.argv[5:8]),sys.argv[8:])
