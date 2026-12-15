"""Build a single closed visual surface using the mechanical ring section and both tooling holes."""
from .shape import *
from collections import Counter,defaultdict
def geometry(c):
    vertices=[];members=[];panels=[];bounds={}
    def index(b,p):
        for j,v in enumerate(vertices):
            if abs(p[0]-v[0])<.017 and abs(p[1]-v[1])<.017:
                members[j].add(b);return j
        vertices.append(tuple(p));members.append({b});return len(vertices)-1
    for j in range(c.n+1):
        for sign in ((1,-1)if j else (1,)):
            b='crown'if j==0 else 'cheek'+('p'if sign==1 else 'm')+str(j)
            for poly in parts(c,j,sign):
                if area(list(poly))<0.:poly=poly[::-1]
                f=[index(b,p)for p in poly]
                f=list(dict.fromkeys(f))
                if len(f)>=3:panels.append(f)
    # Add all points on shared edges so that every internal segment is represented twice.
    verts=np.array(vertices)
    for i,f in enumerate(panels):
        t=[]
        for a,b in zip(f,f[1:]+f[:1]):
            t.append(a)
            delta=verts[b]-verts[a];p=verts-verts[a]
            u=p@delta/(delta@delta)
            I=np.flatnonzero((u>1.e-5)&(u<.99999)&(np.linalg.norm(p-u[:,None]*delta[None,:],axis=1)<1.e-7))
            for j in sorted(I,key=lambda k:u[k]):t.append(int(j))
        panels[i]=t
        for a,b in zip(t,t[1:]+t[:1]):
            if (b,a)in bounds:del bounds[b,a]
            else:
                assert (a,b)not in bounds,(a,b,vertices[a],vertices[b],t)
                bounds[a,b]=1
    n=len(vertices)
    outer=[(a,b)for a,b in bounds]
    fs=[tuple(reversed(f))for f in panels]+[tuple(j+n for j in f)for f in panels]
    fs+=[(a,b,n+b,n+a)for a,b in outer]
    edges=Counter(tuple(sorted((a,b)))for f in fs for a,b in zip(f,f[1:]+f[:1]))
    assert set(edges.values())=={2},Counter(edges.values())
    # Extrusion of a simple C shape with two through-holes, Euler characteristic -2.
    assert 2*n-len(edges)+len(fs)==-2,(n,len(edges),len(fs))
    return dict(xy=vertices,names=[sorted(v)for v in members],faces=fs,chains=outer)
if __name__=='__main__':
    for n in (6,8,10,12,16):
        c=Band(n=n);v=geometry(c);print(n,len(v['xy']),len(v['faces']),len(v['chains']))
