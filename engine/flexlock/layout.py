"""Screen overhang, occlusion, arm-to-arm collision and joint limits for actual AC tool geometry."""
from .capture import *
from .drive import path,Policy
def view(s,cam,goals):
    d=s.d;cam=d.camera(cam);m=s.m
    ret=[];labels=[]
    for y in goals:
        v=y-cam.xpos
        g=np.array([-1],np.int32)
        t=mj.mj_ray(m,d,cam.xpos+.006*v/np.linalg.norm(v),v,None,1,-1,g)
        gid=int(g[0]);name=m.geom(gid).name or m.body(m.geom_bodyid[gid]).name if gid>=0 else '-'
        labels.append(name if t<1. and t>0 else '-')
    return ','.join(labels)
def evaluate(c,verbose=False):
    s=Cell(c);m=s.m;d=s.d;poses=list(path(c,Policy(down=24.,proof=.10)))
    seen=set();hits={};limit=99.;project=[];start=[];last=None
    for j,(label,f,_) in enumerate(poses):
        if j%65 and j!=len(poses)-1 and label==last:continue
        last=label
        s.setpair(f[:3],f[3],f[4:])
        q=d.qpos[:16];limit=min(limit,np.min(np.minimum(q-m.jnt_range[:16,0],m.jnt_range[:16,1]-q)))
        for pair,gap in zip(d.contact.geom,d.contact.dist):
            a,b=pair
            if max(m.geom_contype[pair])<NEAR and set(m.geom_contype[pair])!={FINGER,TOOL}:continue
            k=(m.geom(a).name or m.body(m.geom_bodyid[a]).name)+'/'+(m.geom(b).name or m.body(m.geom_bodyid[b]).name)
            hits[k]=min(gap*1.e3,hits.get(k,0.))
        if label in ('ready','contact')and label not in seen:
            seen.add(label)
            for cam in ['left_wrist','right_wrist']:
                uv=pixels(s,cam);a=np.array(uv)[:2,:2].round().astype(int)
                goals=[.001*c.world([0.,y,1.45])for y in [0.,-3.16,3.16]]+[c.world(c.source)*.001]
                x=[cam[0],a.flatten().tolist(),view(s,cam,goals)]
                (start if label=='ready'else project).append(x)
    print(c.X,c.angle,c.spread,c.back,c.side,c.other,'hits',len(hits),round(min(hits.values(),default=0.),2),list(hits)[:1],*[(*x[1][:2],x[2].split(',')[0])for x in start+project],flush=True)
if __name__=='__main__':
    for l,r in [(66,64),(59,47),(49,46),(42,39),(36,32),(31,29),(24,29),(25,65),(58,22),(66,34)]:
        try:evaluate(Design(spread=l,back=r))
        except Exception as e:print(l,r,repr(e))
