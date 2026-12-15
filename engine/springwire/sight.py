"""Line-of-sight measurements beside the renderer. No RGB_API observations or controller feedback."""
import math
def inspect(G,x):
    b=G['b'];s=G['s'];Vector=G['Vector'];Matrix=G['Matrix'];cam=G['cam'];cfg=G['cfg']
    DG=b.context.evaluated_depsgraph_get()
    stand=Matrix(x['transforms']['cabinet']);origin=cam.matrix_world.translation
    W,H=x.get('reference',(640,480));fx,fy,cx,cy=x['K'];clip=cam.data.clip_start
    inverse=cam.matrix_world.inverted()
    def uv(world):
        a,h,d=inverse@world
        if d>=-clip:return (-1.e5,-1.e5)
        return cx-fx*a/d,cy+fy*h/d
    def one(P):
        target=stand@Vector(P);u,v=uv(target)
        if not (-.5<=u<W-.5 and -.5<=v<H-.5):return 'outside'
        ray=target-origin
        length=ray.length
        ray.normalize()
        advance=clip/(-(inverse@target)[2]/length)+.002
        hit,pt,_,_,obj,_=s.ray_cast(DG,origin+advance*ray,ray,distance=length-advance-.019)
        if hit:return obj.name.split('.')[0]
        return 'open'
    def area(P,dx,dy,rim=False):
        a,h,d=P
        labels={}
        total=0
        for i in range(-2,3):
            for j in range(-2,3):
                if rim and (i*i+j*j)>4:continue
                val=one((a+dx*i*.5,h+dy*j*.5,d))
                labels[val]=labels.get(val,0)+1
                total+=1
        c=uv(stand@Vector(P))
        def span(q,x0):return math.dist(uv(stand@Vector(q)),uv(stand@Vector(x0)))
        return dict(n=total,seen=labels.get('open',0),by=labels,uv=list(c),
                 width=span((a,h+dy,d),(a,h-dy,d)),height=span((a+dx,h,d),(a-dx,h,d)))
    data={}
    for i in (-1,0,1):
        h=i*cfg['part']['pitch'];key=str(cfg['part']['row']+cfg['part']['pos']+i)
        data[key]=dict(label=area((-13.44,h,.958),1.592,1.883),mouth=area((0,h,.045),1.793,1.793,True),
                       button=area((-5.38,h,.073),1.08,1.364))
    return data
def run(name,tag,period):
    import json,numpy as np
    from .capture import STORE,sha,textsha,Cell,Unit,View,matrix,cams,mj,MAP
    path=STORE/name
    cfg=json.loads((path/'config.json').read_text());s=json.loads((path/'summary.json').read_text())
    assert sha(path/'config.json')==s['config']and sha(path/'trace.npz')==s['trace']
    a=Unit(Cell(**cfg['design']));m,d=a.m,a.d
    assert textsha(a.xml)==cfg['xml']
    with np.load(path/'trace.npz')as z:q=z['qpos'];u=z['commands'];labels=z['phases']
    frames=sorted(set([0,len(q)-1,*range(0,len(q),period),*np.flatnonzero(labels[1:]!=labels[:-1]).tolist()]))
    shots=[]
    v=View(a,320,1,2)
    try:
        eye=v.e
        for j in frames:
            d.qpos[:]=q[j];d.ctrl[:]=u[j];d.time=(j+1)*.001;mj.mj_forward(m,d)
            row=[]
            for k,cam in MAP.items():
                assert m.body(m.camera(cam).bodyid.item()).name==cams[cam]['parent']
                c=d.camera(cam)
                req=dict(camera=cam,K=cams[cam]['K'],mount=matrix(c.xpos,c.xmat),
                     transforms={n:matrix(d.body(n).xpos,d.body(n).xmat)for n in eye.names},seq=eye.order,terminal_visibility=True)
                eye.proc.stdin.write(json.dumps(req)+'\n');eye.proc.stdin.flush()
                res=eye.read('FRAME')
                assert res['seq']==eye.order and res['projection']<.004
                eye.order+=1
                val=res['audit']
                shots.append(dict(id=name,index=j,camera=cam,time=d.time,phase=str(labels[j]),visibility=val))
                row.append([k,*(o['label']['seen']for o in val.values()),*(o['mouth']['seen']for o in val.values())])
            print(j,labels[j],row,flush=True)
    finally:v.close()
    dest=STORE.parent/(tag+'.json')
    with dest.open('x')as fp:json.dump(dict(trace=s['trace'],source={k:sha(k)for k in ('usbbay/render.py','springwire/appearance.py','springwire/sight.py')},views=shots),fp,indent=2)
if __name__=='__main__':
    import sys
    run(sys.argv[1],sys.argv[2],int(sys.argv[3]))
