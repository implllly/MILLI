"""Approximate contact shadow and diffuse falloff on the real tabletop.
Screen-space shading is deterministic, uses image depths only and introduces
no task-dependent clues or camera motion.
"""
from PIL import Image,ImageFilter
import numpy as np
def soften(rgb,ids,depth,tab,mat,w,name):
    h=3*w//4
    wrist=name in ('left_wrist','right_wrist')
    r=(w/400)*(1.8 if wrist else .82)
    x=rgb.astype('f')
    q=np.where(ids==tab,0,np.where(ids==mat,100,255)).astype(np.uint8)
    a=Image.fromarray(q)
    for sigma,strength in [(1.1,.48),(5.,.30),(14.,.16)]:
        soft=np.asarray(a.filter(ImageFilter.GaussianBlur(r*sigma)),dtype='f')
        x*=1.-((soft-q).clip(0.,255.)*(strength/255.))[:,:,None]
    z=np.minimum(255.,depth*(435 if wrist else 305)).astype('uint8')
    near=Image.fromarray(z)
    soft=np.asarray(near.filter(ImageFilter.GaussianBlur(4*r)),dtype='f')
    x*=1.-((z-soft).clip(0,13)*.009)[:,:,None]
    xx,yy=np.linspace(-1,1,w,dtype='f')[None,:],np.linspace(-1,1,h,dtype='f')[:,None]
    gain=1.03-.048*(xx*xx+yy*yy)-.03*xx+.015*yy
    x*=gain[:,:,None]
    return np.clip(x,0,255).astype(np.uint8)
