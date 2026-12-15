"""Sealed, onboard-only view. The simulation never sees a diagnostic rendering pass."""
from runtime_paths import RGB_PYTHON
from usbbay.bimanual import cams,Rack,matrix,Image
from types import SimpleNamespace
from pathlib import Path
import json,tempfile,hashlib,subprocess,os
class Sensors(Rack):
    def __init__(self,w,spp,threads,m,spec,diagnostic=False):
        self.width=w;self.temp=tempfile.TemporaryDirectory(prefix='precision-optics-');self.dd=Path(self.temp.name)
        self.site=False;self.s=SimpleNamespace(cameras=cams)
        assert set(cams)=={'head','left_wrist','right_wrist'}
        assert all(m.body(m.camera(k).bodyid.item()).name==v['parent']for k,v in cams.items())
        bodies=[dict(type='robot',body=m.body(m.geom_bodyid[i]).name,link=m.mesh(m.geom_dataid[i]).name)for i in range(m.ngeom)
               if m.geom_group[i]==2 and m.geom_dataid[i]>=0 and m.geom_type[i]==7]
        self.names=sorted({m.body(i).name for i in range(1,m.nbody)})
        self.order=0;self.plug=[[1.,0.,0.,0.],[0.,1.,0.,0.],[0.,0.,1.,0.],[0.,0.,0.,1.]]
        self.spec=dict(scene='usb',shapes=bodies,items={},variation=0,dim=False,width=w,spp=spp,threads=threads,
             light=.89,warm=.024,film='half-guides-v1',left_finish='A252b')
        self.spec.update(spec)
        (self.dd/'scene.json').write_text(json.dumps(self.spec))
        self.diagnostic=diagnostic
        command=[str(RGB_PYTHON),'-u','fixtureview/worker.py',str(self.dd)]
        if diagnostic:command.append('sight')
        self.proc=subprocess.Popen(command,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,bufsize=1,text=True,
            env={**os.environ,'CUDA_VISIBLE_DEVICES':'','PYTHONNOUSERSITE':'1'})
        try:self.read('READY')
        except BaseException:
            self.close();raise
    def capture(self,d,name):
        if self.diagnostic:raise RuntimeError('diagnostic view cannot provide RGB')
        return super().capture(d,name)
    def rays(self,d,k,points):
        if k not in cams or not self.diagnostic:raise ValueError(k)
        s=d.camera(k)
        x=dict(camera=k,K=cams[k]['K'],mount=matrix(s.xpos,s.xmat),
               transforms={n:matrix(d.body(n).xpos,d.body(n).xmat)for n in self.names},seq=self.order,landmarks=points)
        self.proc.stdin.write(json.dumps(x)+'\n');self.proc.stdin.flush()
        res=self.read('FRAME');assert res['seq']==self.order and res['projection']<.004
        self.order+=1
        return res['audit']
def sources():
    keys=['usbbay/render.py','usbbay/inspect_cell.py','usbbay/electronics.py','usbbay/steady.py','workbench/precisioncell/ray_site.py',
        'workbench/precisioncell/ray_material.py','spindlering/appearance.py','railmount/appearance.py',
        'fixtureview/cameras.py','fixtureview/worker.py','fixtureview/electronics.py']
    return {k:hashlib.sha256(Path(k).read_bytes()).hexdigest()for k in keys}
