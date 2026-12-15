"""Formed-shield revision. Optical contact regions follow their own solved body transforms.
The flexible necks are cosmetic connectors joining each moving contact to the mould.
"""
def create(G):
    globals().update({k:v for k,v in G.items()if not k.startswith('_')})
    global mounts
    mounts=[]
    for t in cfg['inner']:
        p=t['part'];n=t['n'];h=t['half'];a=t['kind'];M=Matrix(t['coord'])
        mat=gold if n.startswith(('contact','land'))else bright if n.startswith(('ground','latch'))else ins
        if a=='mesh':o=bevel(mesh(n,t['v'],t['f'],mat),.002,2)
        elif a=='box':o=block(n,h,mat,.015)
        elif a=='capsule':
            o=wheel(n,h[0],h[1],mat,0,n=24)
            for sign in [-1.,1.]:
                b.ops.mesh.primitive_uv_sphere_add(segments=20,ring_count=12,radius=h[0])
                link(apply(b.context.object,mat),p,M@transform((0,0,h[1]*sign)))
        else:raise ValueError(a)
        link(o,p,M)
        if p.startswith(('earth','leaf','detent')):
            film=mesh(p+' flexure',[(0.,0.,0.)]*32,[(i*4+j,i*4+(j+1)%4,(i+1)*4+(j+1)%4,(i+1)*4+j)
              for i in range(7) for j in range(4)]+[(3,2,1,0),(28,29,30,31)],mat)
            link(film,'plug',I)
            mounts.append((film,p))
    assert len(mounts)==22

def update(req):
    inv=Matrix(req['transforms']['plug']).inverted()
    for film,p in mounts:
        m=inv@Matrix(req['transforms'][p])
        x,y,z=m.translation
        latch=p.startswith('detent');signal=p.startswith('leaf')
        a=-4.67 if signal or latch else -1.55
        sign=1 if (y if latch else z)>0 else -1
        z0=3.315 if latch else (.75 if signal else .79)
        z1=sign*(y if latch else z)+(.245 if latch else .094 if signal else .151)
        end=x-(.39 if latch else .104 if signal else .249)
        width=.114 if latch else .086 if signal else .116
        for i in range(8):
            t=i/7.
            v=t*t*(3.-2.*t)
            xx=a+t*(end-a)
            for j,(w,q)in enumerate([(-1,-1),(1,-1),(1,1),(-1,1)]):
                zz=sign*((1.-v)*z0+v*z1+q*.029)
                film.data.vertices[4*i+j].co=(xx,zz,z+w*width)if latch else(xx,y+w*width,zz)
        film.data.update()
