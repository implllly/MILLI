"""CPU path tracing with the real camera mount. The bridge passes rigid poses to
a separate Python environment containing Blender. No camera can be overridden.
"""
from pathlib import Path
import time,os,sys,json,subprocess,tempfile,shutil
import numpy as np
from PIL import Image
from .scene import DATA,CAMERAS,RGB

def matrix(x,r):
    a=np.eye(4)
    a[:3,:3]=r.reshape(3,3);a[:3,3]=np.asarray(x)*1e3
    return a.tolist()
def geometry(s):
    def floats(e,k,v):return np.fromstring(e.get(k,v),sep=' ')
    out=[]
    colors={c.strip('#').lower():k for k,c in RGB.items()}
    for b in s.w.iter('body'):
        name=b.get('name','')
        for g in b.findall('geom'):
            if g.get('group')=='3':continue
            if g.get('type')=='mesh':
                key=g.get('mesh')
                out.append(dict(body=name,type='robot',link=key))
                continue
            a=floats(g,'rgba','0.4 0.4 0.4 1')
            if a[-1]==0:continue
            col=''.join('%02x'%int(round(x*255))for x in a[:3])
            out.append(dict(body=name,type=g.get('type','box'),xyz=(1000*floats(g,'pos','0 0 0')).tolist(),
                euler=floats(g,'euler','0 0 0').tolist(),quat=floats(g,'quat','').tolist(),size=(1000*floats(g,'size','0 0 0')).tolist(),
                name=g.get('name',''),rgb=col,code=colors.get(col,'#'+col),vis=g.get('group')=='2'))
    return dict(shapes=out,items={k:dict(kind=i.kind,height=i.height,width=i.width,radius=i.radius) for k,i in s.items.items()},
        scene=s.task.scene,light=float(s.lamp),warm=float(s.warm),variation=int(s.variation),dim=bool(s.look))
class RayEyes:
    def __init__(self,s,width=640,spp=12,threads=1,site=False):
        self.s=s;self.width=width
        self.temp=tempfile.TemporaryDirectory(prefix="precisioncell-")
        self.dd=Path(self.temp.name)
        self.spec=geometry(s)
        self.site=site
        if site:self.spec['site']=True
        self.names=sorted({g['body']for g in self.spec['shapes']})
        self.order=0;self.last={}
        self.spec.update(width=width,spp=int(spp),threads=int(threads))
        (self.dd/'scene.json').write_text(json.dumps(self.spec))
        here=Path(__file__).resolve().parent
        preferred=here.parents[1]/'optics/cpu'/('Scripts/python.exe' if os.name=='nt' else 'bin/python')
        exe=os.getenv('PRECISIONCELL_CYCLES_PYTHON',str(preferred)if preferred.is_file()else sys.executable)
        env={**os.environ,'CUDA_VISIBLE_DEVICES':'','OMP_NUM_THREADS':'1','MKL_NUM_THREADS':'1','OPENBLAS_NUM_THREADS':'1','PYTHONNOUSERSITE':'1'}
        env.pop('PYTHONPATH',None)
        self.proc=subprocess.Popen([exe,'-u',str(here/'ray_worker.py'),str(self.dd)],stdin=subprocess.PIPE,
                           stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,bufsize=1,env=env)
        self.read('READY')
    def read(self,kind):
        buf=[]
        for line in self.proc.stdout:
            if line.startswith('PRECISIONCELL '+kind+' '):return json.loads(line.partition(' '+kind+' ')[2])
            buf=(buf+[line])[-25:]
        raise RuntimeError('CPU Cycles worker failed. Set PRECISIONCELL_CYCLES_PYTHON to the bpy interpreter.\n'+''.join(buf))
    def capture(self,d,name):
        if name not in self.s.cameras:raise ValueError(name)
        c=d.camera(name)
        q=dict(camera=name,K=self.s.cameras[name]['K'],mount=matrix(c.xpos,c.xmat),
            transforms={n:matrix(d.body(n).xpos,d.body(n).xmat)for n in self.names},seq=self.order)
        self.proc.stdin.write(json.dumps(q)+'\n');self.proc.stdin.flush()
        self.last=self.read('FRAME')
        if self.last['seq']!=self.order or self.last['projection']>.004:raise RuntimeError(self.last)
        self.order+=1
        with Image.open(self.dd/'output.png')as fg:
            assert fg.size==(self.width,self.width*3//4)
            if name=='head':base=Image.open(DATA/'head.png').convert('RGBA').resize(fg.size,Image.Resampling.LANCZOS)
            else:base=Image.new('RGBA',fg.size,(135,136,133,255))
            image=Image.alpha_composite(base,fg.convert('RGBA')).convert('RGB')
        if self.site:
            # Approximate a finite point spread and repeatable read noise.
            from PIL import ImageFilter
            v=np.array(image.filter(ImageFilter.GaussianBlur(.68*self.width/640)),dtype='f')
            y,x=np.ogrid[-1.:1.:complex(len(v)),-1.:1.:complex(self.width)]
            gain=1.018-.056*(x*x+y*y)
            ids={'head':1,'left_wrist':2,'right_wrist':3}
            gen=np.random.default_rng([38271,ids[name],q['seq']])
            e=gen.normal(0.,1.,(*v.shape[:2],1))*(1.25+.057*np.sqrt(v))
            v=v*gain[...,None]+e+gen.normal(0.,.45,v.shape)
            return np.rint(v).clip(0.,255.).astype('u1')
        return np.asarray(image).copy()
    def close(self):
        if self.proc.poll() is None:
            try:self.proc.communicate('quit\n',timeout=15)
            except subprocess.TimeoutExpired:self.proc.kill();self.proc.wait()
        self.temp.cleanup()
