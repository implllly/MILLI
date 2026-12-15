"""Exact axis line / tessellated STEP intersections. Independent of ray acceleration libraries."""
from cad235 import maps
import numpy as np
def cast(v,labels,normal,coords):
    axes=np.arange(3)!=normal
    tri=v[:,:,axes]
    idx=((tri.min(1)<=coords)&(tri.max(1)>=coords)).all(1)
    a,b,c=np.moveaxis(tri[idx],1,0)
    def cross(x,y):return x[:,0]*y[:,1]-x[:,1]*y[:,0]
    e=b-a;f=c-a;h=coords-a;det=cross(e,f);q=abs(det)>1e-12
    det[~q]=1.
    s=cross(h,f)/det;t=cross(e,h)/det
    q&=(s>=-1e-8)&(t>=-1e-8)&(s+t<=1.+1e-8)
    w=np.c_[1.-s-t,s,t]
    val=(w*v[idx,:,normal]).sum(axis=1)
    return sorted(set(zip(val[q].round(4),labels[idx][q])))
def probe(key):
    m,ids=maps(key);v=m.vertices[m.faces]
    center,z=(0.,1.73)if key=='usb4105'else(3.5,4.13)
    front=-3.675 if key=='usb4105'else -12.99
    for depth in [.035,.23,.5,.8,1.25,1.78,2.1,2.5,2.9,3.2,3.5,4.,4.7,5.2,6.,6.2,6.5,7.1,8.,8.4,8.9]:
        y=front+depth
        print(key,depth,'W',cast(v,ids,0,[y,z+.003]),'H',cast(v,ids,2,[center+(.25 if key=='usb4105'else 1.04),y]))
if __name__=='__main__':
    for k in ['usb4105','usbA67643']:probe(k)
