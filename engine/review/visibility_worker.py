"""Diagnostic-only line of sight in the same Cycles scene, without rendering RGB.
Reuse the pinned scene and camera setup verbatim, stopping before output. No global patches.
"""
from pathlib import Path
import sys,hashlib,math
def analyze(G,x):
    b=G['b'];scene=G['s'];vec=G['Vector'];cam=G['cam']
    graph=b.context.evaluated_depsgraph_get()
    origin=cam.matrix_world.translation;M=cam.matrix_world.inverted();near=cam.data.clip_start
    fx,fy,cx,cy=x['K'];w,h=x.get('reference',(640,480))
    def project(P):
        a,y,z=M@vec(P)
        return (cx-fx*a/z,cy+fy*y/z)if z<-near else (-1.e6,-1.e6)
    def probe(P):
        px,py=project(P)
        if not(-.5<=px<w-.5 and -.5<=py<h-.5):return 'outside'
        target=vec(P);r=target-origin;length=r.length;r.normalize()
        start=near*length/(-(M@target)[2])+.003
        ok,_,_,_,obj,_=scene.ray_cast(graph,origin+start*r,r,distance=length-start-.025)
        return obj.name.split('.')[0]if ok else 'open'
    def one(row):
        counts={}
        for p in row['point']:
            label=probe(p)
            counts[label]=counts.get(label,0)+1
        uv=[project(p) for p in row['axis']]
        axes=[math.dist(a,b) for a,b in zip(uv[::2],uv[1::2])]
        return dict(total=len(row['point']),open=counts.get('open',0),counts=counts,projected=axes)
    return {k:one(row)for k,row in x['landmarks'].items()}
file=Path('usbbay/render.py')
assert hashlib.sha256(file.read_bytes()).hexdigest()=='13916271bb6b52da8ed84657cdc89fd8beef6d6ae20e95ca3d5de3da08588c30'
sys.path.insert(0,str(file.parent.resolve()))
worker=file.read_text()
body=worker[:worker.index("    if cfg.get('task')=='terminal' and x.get('terminal_visibility'):")]
loop=worker[worker.index("print('PRECISIONCELL READY {}'"):]
source=body+"    return dict(projection=max(errs),seq=x['seq'],audit=analyze(globals(),x))\n"+loop
exec(compile(source,'<unchanged camera setup and diagnostic rays>','exec'),{'analyze':analyze,'__file__':str(file),'__name__':'__main__'})
