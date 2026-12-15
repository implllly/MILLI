"""Onboard-only views with uniform stripe paint or plain printed serials."""
from runtime_paths import RGB_PYTHON
from benchview.cameras import Sensors,SimpleNamespace,cams,matrix,Image,Path,json,tempfile,subprocess,os
from .preview import Image as Printing,compiled,asdict,math
class LabelSensors(Sensors):
    def __init__(self,w,spp,threads,m,spec):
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
        self.diagnostic=False
        command=[str(RGB_PYTHON),'-u','microstage/label_worker.py',str(self.dd)]
        self.proc=subprocess.Popen(command,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,bufsize=1,text=True,
            env={**os.environ,'CUDA_VISIBLE_DEVICES':'','PYTHONNOUSERSITE':'1'})
        try:self.read('READY')
        except BaseException:
            self.close();raise
class LabelView(Printing):
    def __init__(self,a,w,spp,threads,marking):
        if marking not in ('gray','plain'):raise ValueError('unknown marking')
        self.a=a;c=a.c
        solids=list(compiled(a.m,lambda part,k:part.startswith(('edge','probe','stage','finger','cassette'))))
        spec=dict(task='microstage',part=asdict(c),C=c.at.tolist(),P=c.world(c.target).tolist(),A=math.radians(c.yaw),
            solid=solids,backwall='optical',marking=marking)
        self.e=LabelSensors(w,spp,threads,a.m,spec)
