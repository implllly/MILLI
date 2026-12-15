"""CPU onboard sensor renderer.
Render a disposable visual copy of the exact articulated state. Only RGB leaves
this module. Private ID/depth buffers are used for registered surface color.
"""
from functools import lru_cache
import numpy as np
from PIL import Image,ImageFilter
import mujoco as mj
from .scene import CAMERAS,DATA
@lru_cache(maxsize=1)
def atlas():
    with np.load(DATA/'surfaces.npz',allow_pickle=False) as f:return {k:f[k] for k in f.files}
@lru_cache(maxsize=8)
def backdrop(w):
    return np.array(Image.open(DATA/'head.png').resize((w,w*3//4),Image.Resampling.LANCZOS))
def K(name,w):
    if name=='left_wrist':
        import json
        k=np.array(json.loads((DATA/'dual.json').read_text())[name]['K'],float)
    else:k=np.array(CAMERAS[name]['K'],float)
    k[2:]+=.5
    k*=w/640
    k[2:]-=.5
    return k
def ft(d,name):
    c=d.camera(name)
    return c.xpos.copy(),c.xmat.reshape(3,3)@np.diag([1.,-1.,-1.])
def project(d,name,xyz,width):
    origin,Q=ft(d,name)
    fx,fy,cx,cy=K(name,width)
    q=(np.asarray(xyz)-origin)@Q
    return q[...,:2]/q[...,2:]*[fx,fy]+[cx,cy]
class Eyes:
    def __init__(self,s,w=320):
        self.w=w;self.h=h=w*3//4
        self.m=m=s.model(True)
        self.d=mj.MjData(m)
        self.s=s;self.atlas=atlas()
        self.tab=m.geom('table').id
        self.board=m.geom('mat').id
        self.src=mj.Renderer(m,h,w,max_geom=2000)
        self.bg=backdrop(w)
        self.parts={m.geom('vis_'+n).id:n for n in ('right_link16','right_link17','right_link18')}
        self.gain=s.lamp*np.array([1+s.warm,1.,1-s.warm],dtype='f')
        self.raw=np.empty((h,w),dtype='f')
        self.hv=np.mgrid[:h,:w].astype('f')
        self.noise=np.random.default_rng(181).normal(0,.72,(h,w,1)).astype('f')
    def sync(self,d):
        self.d.qpos[:]=d.qpos
        mj.mj_fwdPosition(self.m,self.d)
        if np.max(abs(self.d.cam_xpos-d.cam_xpos))>1e-7:raise RuntimeError('camera mismatch')
    def buffers(self,name):
        src=self.src;m=self.m;w=self.w;h=self.h
        src.update_scene(self.d,camera=name)
        f=h/(2*np.tan(np.deg2rad(m.camera(name).fovy[0])/2))
        k=K(name,w)
        # Principal point shift in the GL frustum. Rectify residual fx/fy below.
        for cam in src.scene.camera:
            near=cam.frustum_near
            cam.frustum_center=(.5*w-k[2]-.5)*near/f
            cam.frustum_top=(k[3]+.5)*near/f
            cam.frustum_bottom=(k[3]+.5-h)*near/f
        rgb=src.render()
        src.enable_segmentation_rendering()
        ids=src.render()[:,:,0]
        src.disable_segmentation_rendering()
        # MuJoCo 3.16.0 reversed Z. The second read reuses the ID pass.
        mj.mjr_readPixels(None,self.raw,src._rect,src._mjr_context)
        near=m.vis.map.znear*m.stat.extent;far=m.vis.map.zfar*m.stat.extent
        depth=near*far/(near+self.raw[::-1]*(far-near))
        return rgb,ids,depth,k,f
    def capture(self,d,name):
        if name not in self.s.cameras:raise ValueError(name)
        self.sync(d)
        rgb,ids,depth,k,f=self.buffers(name)
        origin,Q=ft(self.d,name)
        a=self.atlas
        def points(y,x):
            u=np.stack(((x-k[2])/f,(y-k[3])/f,np.ones(len(x))),axis=-1)
            return (u*depth[y,x,None])@Q.T+origin
        if name=='head':
            bg=ids<0
            rgb[bg]=self.bg[bg]
        y,x=np.where(ids==self.tab)
        if len(y):
            pts=points(y,x)
            ij=np.rint((pts[:,:2]+[.094,-.017]-a['desk_origin'])/a['table_step']).astype(int)
            i,j=np.clip(ij,0,np.array(a['table'].shape[1:3])-1).T
            fac=np.clip((-Q[2,2]-.45)/.44,0,1)
            surface=(1-fac)*a['table'][0,i,j]+fac*a['table'][1,i,j]
            shade=(rgb[y,x].mean(-1)/245.).clip(.55,1.)
            rgb[y,x]=(surface*shade[:,None]).clip(0,255).astype('uint8')
        for gid,n in self.parts.items():
            y,x=np.where(ids==gid)
            if not len(y):continue
            b=self.d.body(n)
            q=(points(y,x)-b.xpos)@b.xmat.reshape(3,3)
            ijk=np.rint((q-a[n+'_origin'])/float(a['voxel'])).astype(int)
            ix,iy,iz=np.clip(ijk,0,np.array(a[n].shape[:3])-1).T
            col=a[n][ix,iy,iz].astype('f')
            alpha=col[:,3:]/255.
            rgb[y,x]=(alpha*col[:,:3]+(1-alpha)*rgb[y,x]).clip(0,255).astype('uint8')
        from .finish import soften
        rgb=soften(rgb,ids,depth,self.tab,self.board,self.w,name)
        im=Image.fromarray(rgb)
        if abs(k[0]-f)>1.e-5:
            sx=f/k[0];cx=k[2]+.5
            im=im.transform(im.size,Image.Transform.AFFINE,(sx,0,cx*(1-sx),0,1,0),Image.Resampling.BILINEAR)
        if self.w>=320:im=im.filter(ImageFilter.GaussianBlur(.40*self.w/640))
        out=np.asarray(im,dtype='f')*self.gain+self.noise
        return np.clip(out,0,255).astype(np.uint8)
    def close(self):
        if self.src is not None:self.src.close();self.src=None
