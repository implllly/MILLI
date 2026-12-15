"""Direct extraction from the public UNO-TH Rev3e EAGLE layout.
millimetres, board top is Z=0, positive Z points towards the component side.
"""
from pathlib import Path
from xml.etree import ElementTree as ET
from math import sin,cos,radians,pi,tan
import hashlib,json,sys
import numpy as np
ROOT=Path('experiments/tht')
DIGEST='599de43d9f8a0e1474564f75c732b474fee696529cf7f0cb38ab2511b51261f3'
def f(n,k,v=0.):return float(n.get(k,v))
def xy(n,s=''):return np.array([f(n,'x'+s),f(n,'y'+s)])
def angle(n):
    return float(n.get('rot','R0').split('R')[-1])
def rot(a):
    v=radians(a);return np.array([[cos(v),-sin(v)],[sin(v),cos(v)]])
def wire(w):
    a,b=xy(w,'1'),xy(w,'2')
    theta=f(w,'curve')
    if not theta:return np.array([a,b])
    c=(a+b)*.5+rot(90)@(b-a)*(.5/tan(radians(theta)*.5))
    return np.array([c+rot(z)@(a-c)for z in np.linspace(0.,theta,1+int(np.ceil(abs(theta)/5.)))])
def path(lines):
    edges=list(lines);x=edges.pop(0)
    while edges:
        for j,p in enumerate(edges):
            if np.linalg.norm(p[-1]-x[-1])<1.e-7:p=p[::-1]
            if np.linalg.norm(p[0]-x[-1])<1.e-7:
                x=np.vstack((x,p[1:]));edges.pop(j);break
        else:raise ValueError('broken outline')
    assert np.linalg.norm(x[0]-x[-1])<1.e-7
    return x[:-1]
def ring(v,r,n=48):
    t=np.arange(n)*(pi*2/n)
    return np.c_[np.cos(t),np.sin(t)]*r+v
def signed(x):
    return np.sum(x[:,0]*np.roll(x[:,1],-1)-x[:,1]*np.roll(x[:,0],-1))*.5
def read():
    raw=(ROOT/'UNO.brd').read_bytes();assert hashlib.sha256(raw).hexdigest()==DIGEST
    board=ET.fromstring(raw).find('drawing/board')
    plain=board.find('plain')
    out=path(wire(w)for w in plain.findall('wire')if w.get('layer')=='20')
    if signed(out)<0:out=out[::-1]
    via=[];drill=[];land=[];elements=[];silk=[];tracks=[];legend=[]
    nets={(z.get('element'),z.get('pad')):s.get('name')for s in board.find('signals')for z in s.findall('contactref')}
    def strokes(pkg,o=np.zeros(2),R=np.eye(2)):
        for w in pkg.findall('wire'):
            if w.get('layer')in ('21','25'):
                silk.append(dict(xy=(wire(w)@R.T+o).tolist(),w=f(w,'width')))
        for w in pkg.findall('circle'):
            if w.get('layer')=='21':
                t=ring(R@xy(w)+o,f(w,'radius'),32)
                silk.append(dict(xy=np.vstack((t,t[0])).tolist(),w=f(w,'width')))
    strokes(plain)
    for w in plain.findall('text'):
        s=w.text
        if w.get('layer') not in ('21','25')or not s or not(0<f(w,'x')<68.58 and 0<f(w,'y')<53.34):continue
        if s in ('TM','Arduino','www.arduino.cc'):continue
        legend.append(dict(text=s,xy=xy(w).tolist(),z=f(w,'size'),ratio=f(w,'ratio'),angle=angle(w)))
    holes=[dict(name='mount',xy=xy(w).tolist(),hole=f(w,'drill'),net='')for w in plain.findall('hole')]
    for s in board.find('signals'):
        for w in s.findall('via'):
            via.append(dict(name='via',xy=xy(w).tolist(),hole=f(w,'drill'),net=s.get('name')))
        for w in s.findall('wire'):
            if w.get('layer')in('1','16'):
                tracks.append(dict(xy=wire(w).tolist(),w=f(w,'width'),layer=w.get('layer'),net=s.get('name')))
    pkgs={(k.get('name'),p.get('name')):p for k in board.find('libraries')for p in k.findall('packages/package')}
    for e in board.find('elements'):
        name=e.get('name');ref=e.get('package');val=e.get('value')
        if ref.startswith(('TP-','FRAME')):continue
        pkg=pkgs[e.get('library'),ref];R=rot(angle(e));o=xy(e)
        top='M'not in e.get('rot','')
        if not top:R=np.diag([-1.,1.])@R
        if top:strokes(pkg,o,R)
        elements.append(dict(name=name,ref=ref,xy=o.tolist(),angle=angle(e),value=val,top=top))
        for pad in pkg:
            if pad.tag not in ('smd','pad','hole'):continue
            who=pad.get('name','')
            pos=(R@xy(pad)+o)
            pt=dict(name=name,top=top,pad=who,net=nets.get((name,who),''),xy=pos.tolist(),angle=(angle(e)+angle(pad))%360.)
            if pad.tag=='smd':
                pt.update(dim=[f(pad,'dx'),f(pad,'dy')],round=f(pad,'roundness'))
                land.append(pt);continue
            d=f(pad,'drill')
            pt.update(hole=d,diameter=f(pad,'diameter')or d+2*min(.508,max(.254,d*.25)),shape=pad.get('shape','round'))
            drill.append(pt)
    selected=sorted([p for p in drill if p['name']=='ICSP'],key=lambda z:z['pad'])
    assert len(selected)==6 and {v['hole']for v in selected}=={.95}
    mid=np.mean([p['xy']for p in selected],axis=0)
    pins=np.array([p['xy']for p in selected])-mid
    np.testing.assert_allclose(pins,[(x,y)for y in (2.54,0.,-2.54)for x in (-1.27,1.27)],atol=1.e-9)
    return dict(outline=out.tolist(),drills=drill,mounts=holes,via=via,lands=land,elements=elements,legend=legend,
                silk=silk,tracks=tracks,center=mid.tolist(),pitch=2.54,offsets=pins.round(5).tolist(),
                signals=[p['net']for p in selected],sha256=DIGEST)
def mesh(doc):
    sys.path.insert(0,str(ROOT/'lib'))
    from mapbox_earcut import triangulate_float64
    groups=doc['mounts']+doc['drills']+doc['via']
    loops=[np.array(doc['outline'])]+[ring(p['xy'],p['hole']*.5,64 if p['name']in ('mount','ICSP')else 24)[::-1]for p in groups]
    # The DC jack's three plated slots each comprise three overlapping drills.
    sys.path.insert(0,'experiments/h235/tools')
    from shapely import Polygon,unary_union
    slots=unary_union([Polygon(v)for v,p in zip(loops[1:],groups)if p['name']=='X1'])
    assert slots.geom_type=='MultiPolygon'and len(slots.geoms)==3
    loops=loops[:1]+[v for v,p in zip(loops[1:],groups)if p['name']!='X1']
    groups=[p for p in groups if p['name']!='X1']
    for g in slots.geoms:
        v=np.asarray(g.exterior.coords)[:-1]
        loops.append(v if signed(v)<0 else v[::-1]);groups.append({'name':'X1'})
    polygon=Polygon(loops[0],loops[1:]);assert polygon.is_valid
    ends=np.cumsum([len(x)for x in loops]).astype(np.uint32);v=np.vstack(loops)
    t=triangulate_float64(v,ends).reshape(-1,3)
    a,b,c=np.transpose(v[t],(1,0,2));areas=np.cross(b-a,c-a)*.5
    target=sum(signed(g)for g in loops)
    np.testing.assert_allclose(areas.sum(),target,atol=1.e-8,rtol=1.e-10)
    assert areas.min()>-1.e-11
    assert abs(target-polygon.area)<1.e-8
    ids=['outline']+[p['name'] for p in groups]
    np.savez_compressed(ROOT/'surface.npz',verts=v,tris=t,ends=ends,ids=np.array(ids))
    print('perforated faces',len(t),'net area',target,'holes',len(groups),'minimum triangle',areas.min())
if __name__=='__main__':
    d=read();(ROOT/'board.json').write_text(json.dumps(d,indent=1))
    print({k:len(v) if isinstance(v,list)else v for k,v in d.items()})
    print('ICSP',d['center'],d['signals'])
    mesh(d)
