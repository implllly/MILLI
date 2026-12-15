"""Manifold render skin for the same parametric part. No photography or external geometry."""
from .shape import *
from collections import Counter
from scipy.spatial import Delaunay
def inset(poly,w):
    a=np.roll(poly,-1,axis=0)-poly
    a/=np.linalg.norm(a,axis=1)[:,None]
    n=a[:,::-1]*[-1.,1.];m=np.roll(n,1,axis=0)
    return poly+(n+m)*(w/(1.+(n*m).sum(1)))[:,None]
def inside(p,v):
    x,y=p.T;ok=np.zeros(len(x),bool)
    for (a,b),(c,d)in zip(v,np.roll(v,1,axis=0)):
        if b!=d:ok^=((b>y)!=(d>y))&(x<(c-a)*(y-b)/(d-b)+a)
    return ok
def skin(c,count=448,land=.117):
    # Shaved outside edges leave the nominal side faces in the grasp region unaltered.
    raw=outline(c);outer=inset(raw,land)
    w=c.thick*.5;r=c.bore*.5;S=c.edge
    phi=math.tau*np.arange(count)/count;uv=np.column_stack((np.cos(phi),np.sin(phi)))
    p=np.concatenate((outer,*[v+uv*(r+S)for v in c.centers]))
    f=Delaunay(p).simplices
    centroid=p[f].mean(1)
    mask=inside(centroid,outer)
    for v in c.centers:mask&=np.linalg.norm(centroid-v,axis=1)>r+S
    f=f[mask];n=len(p)
    assert len(f)==n+2
    area=area_moments(outer)[0]-2.*area_moments(uv*(r+S))[0]
    a,b,d=p[f].transpose(1,0,2)
    assert abs(np.cross(b-a,d-a).sum()*.5-area)<1.e-7
    verts=[];faces=[];classmap=[]
    def ring(v,h):
        result=list(range(len(verts),len(verts)+len(v)))
        verts.extend([[float(a),float(b),h]for a,b in v]);return result
    def face(idx,tag):
        faces.append([int(q)for q in idx]);classmap.append(tag)
    def band(lo,hi,role,reverse=False):
        assert len(lo)==len(hi)
        for j in range(len(lo)):
            a=[lo[j-1],lo[j],hi[j],hi[j-1]]
            face(a[::-1]if reverse else a,role)
    top=ring(p,w);bottom=ring(p,-w)
    for a,b,d in f:
        face((a,b,d),'milled')
        face((a+n,d+n,b+n),'back')
    lo=ring(raw,-w+land);hi=ring(raw,w-land);k=len(raw)
    band(bottom[:k],lo,'break');band(lo,hi,'outside');band(hi,top[:k],'break')
    for j,v in enumerate(c.centers):
        lo=ring(v+uv*r,-w+S);hi=ring(v+uv*r,w-S);o=k+j*count
        band(bottom[o:o+count],lo,'bevel',True);band(lo,hi,'ream',True);band(hi,top[o:o+count],'bevel',True)
    edges=Counter()
    for v in faces:edges.update(zip(v,v[1:]+v[:1]))
    assert all(val==1 and edges[(j,i)]==1 for (i,j),val in edges.items())
    assert len(verts)-len(edges)//2+len(faces)==-2
    return dict(v=verts,f=faces,classes=classmap,line_break=land,roundness_um=r*(1.-math.cos(math.pi/count))*1000.)
def family():
    for k in (-.4,-.07,0.,.051,.16,.39):
        o=skin(Nest(spacing_error=k,normal_error=.036))
        print(k,len(o['v']),len(o['f']),o['roundness_um'])
if __name__=='__main__':family()
