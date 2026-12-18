"""CPU Cycles replay from actual MuJoCo q positions. Only calibrated robot-associated cameras.
No future action, critic or reward buffer is passed to the image renderer.
"""
from runtime_paths import RGB_PYTHON
from .roll import *
from .cord import segments
import sys,os,subprocess,tempfile,shutil,hashlib
from PIL import Image
CAMERAS=json.loads(Path("workbench/precisioncell/data/cameras.json").read_text())
def matrix(x,r):
    M=np.eye(4);M[:3,:3]=r.reshape(3,3);M[:3,3]=np.asarray(x)*1e3
    return M.tolist()
def extract(a,folder):
    m=a.m;c=a.c;items=[];data={}
    bodies=[]
    for i in range(m.ngeom):
        g=m.geom(i);j=m.geom_bodyid[i];b=m.body(j).name
        if m.geom_group[i]==2 and c.k=='ac' and m.geom_type[i]==7:
            items.append(dict(type='robot',body=b,link=m.mesh(m.geom_dataid[i]).name));continue
        if m.geom_group[i]==2:typ='open'
        elif b in ('plug','release_tab'):typ='connector'
        elif b=='socket':typ='inside'
        else:continue
        x=m.geom_pos[i]
        rot=R.from_quat(np.roll(m.geom_quat[i],-1)).as_matrix()
        idx=int(m.geom_dataid[i]);mat=int(m.geom_matid[i])
        q=dict(type=typ,name=g.name,body=b,T=matrix(x,rot),kind=int(m.geom_type[i]),sz=(m.geom_size[i]*1000.).tolist(),
            mat=m.mat(mat).name if mat>=0 else '',rgba=(m.mat_rgba[mat]if mat>=0 else m.geom_rgba[i]).tolist())
        if q['kind']==7:
            q['mesh']=idx
            if 'v%d'%idx not in data:
                z=m.mesh_vertadr[idx];h=m.mesh_faceadr[idx]
                data['v%d'%idx]=m.mesh_vert[z:z+m.mesh_vertnum[idx]]*1000.
                data['f%d'%idx]=m.mesh_face[h:h+m.mesh_facenum[idx]]
        items.append(q)
    np.savez(folder/'shape.npz',**data)
    return items
class Frame:
 def read(self,kind):
    last=[]
    for line in self.proc.stdout:
        if line.startswith('PRECISIONCELL '+kind+' '):return json.loads(line.partition(' '+kind+' ')[2])
        last=(last+[line])[-25:]
    raise RuntimeError('Cycles worker stopped.\n'+''.join(last))
 def __init__(self,a,w=800,spp=8,threads=5):
    self.a=a;self.width=w;self.order=0
    self.temp=tempfile.TemporaryDirectory(prefix='pc-8p8c-',dir='experiments/rj45');self.dd=Path(self.temp.name).resolve()
    self.c=a.c;self.m=a.m;self.d=mj.MjData(a.m)  # rendering cannot change the solver or warm start
    m=self.m;c=self.c
    assert m.ncam>=2 and (m.cam_bodyid>0).all()
    self.ids=[m.cam(i).name for i in range(m.ncam)]
    self.K={}
    for i,n in enumerate(self.ids):
        if hasattr(a, 'onboard'):
            self.K[n]=list(a.onboard.cameras[n].K640)
        elif c.k=='ac' and n=='left_wrist':
            from ac_compare.front import optics
            self.K[n]=optics()[n]['K']
        elif c.k=='ac':self.K[n]=CAMERAS[n]['K']
        elif n=='hand_camera':
            from .panda_sensor import K,verify
            verify(m)
            self.K[n]=list(K)
        elif c.k=='l5' and n=='wrist_cam':
            assert tuple(m.cam_resolution[i])==(1280,720)
            fx,fy=m.cam_intrinsic[i,:2]/m.cam_sensorsize[i]*m.cam_resolution[i]
            self.K[n]=[float(fx),float(fy),639.5,359.5]
        else:
            f=240./np.tan(np.deg2rad(m.cam_fovy[i]*.5))
            self.K[n]=[f,f,319.5,239.5]
    sh=extract(a,self.dd)
    self.bodies=sorted(set(u['body']for u in sh)|{'leaf%d'%j for j in range(8)})
    self.spec=dict(scene='ethernet',shapes=sh,items={},variation=0,dim=False,width=w,spp=spp,threads=threads,
       light=.92,warm=.018,A=c.A,C=c.center().tolist(),P=c.origin().tolist(),slot=c.slot,cord=c.cord,arm=c.k,
       leads=c.neighbors,base=m.body_pos[1].tolist(),model='rc1')
    if c.cord:
        self.end=np.linalg.norm(np.diff(segments(c.z0,c.cord,c.reach),axis=0)[-1])
        self.bodies.append('utp%d'%(c.cord-1))
        self.spec['endLength']=self.end
    (self.dd/'scene.json').write_text(json.dumps(self.spec))
    self.proc=subprocess.Popen([str(RGB_PYTHON),'-u','ethernet/renderer.py',str(self.dd)],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,bufsize=1,env={**os.environ,'CUDA_VISIBLE_DEVICES':'','PYTHONNOUSERSITE':'1','OMP_NUM_THREADS':'1'})
    self.read('READY')
 def capture(self,qpos,name,path):
    a,c,m,d=self.a,self.c,self.m,self.d
    assert name in self.ids
    d.qpos[:]=qpos;mj.mj_forward(m,d)
    cid=m.cam(name).id;bid=m.cam_bodyid[cid]
    assert bid>0
    cam=d.camera(name)
    assert np.linalg.norm(cam.xpos-(d.xpos[bid]+d.xmat[bid].reshape(3,3)@m.cam_pos[cid]))<1.e-8
    reference=[1280,720]if c.k=='l5'and name=='wrist_cam'else[640,480]
    if name=='hand_camera':reference=[128,128]
    req=dict(camera=name,K=self.K[name],reference=reference,mount=matrix(cam.xpos,cam.xmat),transforms={n:matrix(d.body(n).xpos,d.body(n).xmat)for n in self.bodies},seq=self.order)
    if c.cord:
        coords=[d.body('utp%d'%i).xpos.copy()*1000. for i in range(c.cord)]
        coords.append(coords[-1]-d.body('utp%d'%(c.cord-1)).xmat.reshape(3,3)[:,0]*self.end)
        req['cord']=np.array(coords).tolist()
    self.proc.stdin.write(json.dumps(req)+'\n');self.proc.stdin.flush()
    meta=self.read('FRAME')
    assert meta['seq']==self.order and meta['projection']<.004
    self.order+=1
    src=self.dd/'output.png'
    with Image.open(src)as im:
        assert im.size==(self.width,round(self.width*reference[1]/reference[0])) and im.getchannel('A').getextrema()==(255,255)
    path.parent.mkdir(parents=True,exist_ok=True)
    shutil.copyfile(src,path)
    return dict(**meta,camera=name,K=self.K[name],reference=reference,mount=req['mount'],parent=m.body(bid).name,sha256=hashlib.sha256(path.read_bytes()).hexdigest())
 def close(self):
    self.proc.stdin.write('quit\n');self.proc.stdin.flush();self.proc.wait(timeout=120)
    self.temp.cleanup()
def sample(file,tag,w,spp,threads,poses):
    root=Path('experiments/rj45')
    with np.load(root/(file+'.npz'),allow_pickle=False)as z:
        c=Setup(**json.loads(str(z['setup'])))
        a=Cell(c)
        f=Frame(a,w,spp,threads)
        print(c,f.ids,len(f.bodies),flush=True)
        for p in poses:
            mode,p=p.split('/')
            cam='head' if mode=='h'else next(x for x in f.ids if x!='head')
            idx=int(p)if p.lstrip('-').isdigit()else np.where(z['phase']==p)[0][-1]
            out=Path('reports')/('RT-'+tag+'-'+c.k+'-'+mode+p+'.png')
            meta=f.capture(z['qpos'][idx],cam,out)
            print(out,round(meta['seconds'],3),meta['parent'],flush=True)
        f.close()
if __name__=='__main__':sample(sys.argv[1],sys.argv[2],*map(int,sys.argv[3:6]),sys.argv[6:])
