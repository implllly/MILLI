"""Fixed exposure CPU Cycles film. OIDN consumes the beauty, albedo and normals of one exposure only.
No target semantics or past frames. The linear RGB layers are rendered at EXR half precision.
"""
from pathlib import Path
import sys,ctypes as ct,hashlib
import numpy as np
sys.path.insert(0,str(Path('optics/exr').resolve()))
P=ct.c_void_p;I=ct.c_int;Z=ct.c_size_t;S=ct.c_char_p
class Denoiser:
    def __init__(self,b):
        if b is None:
            lib=Path(__file__).resolve().parents[1] / 'optics/arm/lib/libOpenImageDenoise.so.2.4.1'
        else:
            lib=Path(b.__file__).resolve()
            name={'darwin':'lib/libOpenImageDenoise.dylib',
                  'win32':'OpenImageDenoise.dll'}.get(sys.platform,'lib/libOpenImageDenoise.so.2')
            lib=next(v/name for v in lib.parents if (v/name).is_file())
        self.oidn=ct.CDLL(str(lib))
        for name,ret,args in [
            ('NewDevice',P,[I]),('SetDeviceInt',None,[P,S,I]),('CommitDevice',None,[P]),
            ('GetDeviceError',I,[P,ct.POINTER(S)]),('ReleaseDevice',None,[P]),
            ('NewFilter',P,[P,S]),('SetFilterBool',None,[P,S,ct.c_bool]),
            ('SetFilterFloat',None,[P,S,ct.c_float]),('SetSharedFilterImage',None,[P,S,P,I,Z,Z,Z,Z,Z]),
            ('CommitFilter',None,[P]),('ExecuteFilter',None,[P]),('ReleaseFilter',None,[P])]:
            fn=getattr(self.oidn,'oidn'+name);fn.restype=ret;fn.argtypes=args
            setattr(self,name,fn)
        self.d=self.NewDevice(1)
        if not self.d:raise RuntimeError('OIDN CPU device unavailable')
        self.SetDeviceInt(self.d,b'numThreads',1);self.CommitDevice(self.d)
        self.check()
    def check(self):
        msg=S();err=self.GetDeviceError(self.d,ct.byref(msg))
        if err:raise RuntimeError(err,msg.value)
    def close(self):
        if self.d:self.ReleaseDevice(self.d);self.d=None
    def __call__(self,colour,albedo,normal):
        y,x,n=colour.shape
        assert n==3
        result=np.empty_like(colour)
        f=self.NewFilter(self.d,b'RT')
        if not f:raise RuntimeError('OIDN RT filter unavailable')
        try:
            for k,v in ((b'color',colour),(b'albedo',albedo),(b'normal',normal),(b'output',result)):
                assert v.shape==colour.shape and v.dtype==np.float32 and v.flags.c_contiguous
                self.SetSharedFilterImage(f,k,v.ctypes.data,3,x,y,0,12,x*12)
            self.SetFilterBool(f,b'hdr',True)
            self.SetFilterFloat(f,b'inputScale',1.)
            self.CommitFilter(f);self.check()
            self.ExecuteFilter(f);self.check()
            if not np.isfinite(result).all():raise ValueError('non-finite exposure')
            return result
        finally:self.ReleaseFilter(f)
def load_linear(path):
    import OpenEXR
    data=OpenEXR.File(str(path),separate_channels=True).channels()
    def rgb(name,order='RGB'):
        a=np.stack([data['ViewLayer.'+name+'.'+k].pixels for k in order],axis=2)
        if not np.isfinite(a).all():raise ValueError(name)
        return np.ascontiguousarray(a,dtype=np.float32)
    assert (data['ViewLayer.Combined.A'].pixels==1.).all(),'transparent pixels'
    # Multilayer EXR writes normals as float32 even in half mode. Match the precision of the other two planes.
    return rgb('Combined'),rgb('Denoising Albedo'),rgb('Denoising Normal','XYZ').astype(np.float16).astype(np.float32)
dev=None
def close():
    global dev
    if dev is not None:dev.close();dev=None
def record(b,s,folder,x):
    global dev
    external=getattr(sys, '_milli_external_oidn', False)
    if not external and dev is None:dev=Denoiser(b)
    path=folder/'linear.exr'
    s.render.image_settings.file_format='OPEN_EXR_MULTILAYER'
    s.render.image_settings.color_depth='16'
    s.render.filepath=str(path)
    b.ops.render.render(write_still=True)
    if external:
        # On Linux ARM Blender and the packaged CPU denoiser use different
        # allocators. Only files cross this process boundary.
        import subprocess,json
        python=Path(__file__).resolve().parents[2]/'.venv/bin/python'
        subprocess.run([str(python),'-IB',str(Path(__file__).resolve()),str(path)],check=True)
        image=np.load(folder/'filtered.npy',allow_pickle=False)
        meta=json.loads((folder/'filtered.json').read_bytes())
        if meta['filtered']!=hashlib.sha256(image.data).hexdigest():
            raise ValueError('Invalid filtered image')
    else:
        layers=load_linear(path)
        image=dev(*layers)
        meta=receipt(layers,image)
    h,w=image.shape[:2]
    output=np.ones((h,w,4),np.float32);output[:,:,:3]=image[::-1]
    s.render.image_settings.file_format='PNG'
    s.render.image_settings.color_depth='8'
    s.render.filepath=str(folder/'output.png')
    film=b.data.images.new('CPU linear film',width=w,height=h,alpha=True,float_buffer=True)
    try:
        film.pixels.foreach_set(output.ravel())
        film.update()
        film.save_render(filepath=s.render.filepath,scene=s)
    finally:b.data.images.remove(film)
    return meta


def receipt(layers,image):
    return dict(process='linear-1',layers=[hashlib.sha256(a.data).hexdigest()for a in layers],filtered=hashlib.sha256(image.data).hexdigest())


if __name__=='__main__':
    import json
    if len(sys.argv)!=2:
        raise SystemExit('Expected --check or a multilayer EXR.')
    d=Denoiser(None)
    try:
        if sys.argv[1]=='--check':
            frame=np.full((48,64,3),0.5,np.float32)
            d(frame,frame,frame)
        else:
            path=Path(sys.argv[1])
            layers=load_linear(path)
            image=d(*layers)
            np.save(path.with_name('filtered.npy'),image,allow_pickle=False)
            path.with_name('filtered.json').write_text(json.dumps(receipt(layers,image)))
    finally:
        d.close()
