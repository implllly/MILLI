"""Internal CPU Cycles worker called by rays.RayEyes. Units are mm."""
import sys,json,os,time
from pathlib import Path
folder=Path(sys.argv[1]);src=Path("workbench/precisioncell").resolve();sys.path.insert(0,str(src))
data=src/'data';cfg=json.loads((folder/'scene.json').read_text())
assert not os.getenv('CUDA_VISIBLE_DEVICES')
if hasattr(os,'sched_getaffinity'):
    avail=sorted(os.sched_getaffinity(0))
    start=os.getpid()%len(avail)
    os.sched_setaffinity(0,{avail[(start+i)%len(avail)]for i in range(cfg['threads'])})
import bpy as b
b.ops.wm.read_factory_settings(use_empty=True)
from ray_material import *
from mathutils import Euler,Quaternion
from bpy_extras.object_utils import world_to_camera_view

W=cfg['width'];H=W*3//4
s.render.engine='CYCLES'
s.cycles.device='CPU'
external_oidn=getattr(sys,'_milli_external_oidn',False)
if not external_oidn:s.cycles.denoiser='OPENIMAGEDENOISE'
s.cycles.samples=cfg['spp'];s.cycles.max_bounces=8
s.cycles.transmission_bounces=7;s.cycles.diffuse_bounces=3;s.cycles.glossy_bounces=3
s.cycles.use_adaptive_sampling=True;s.cycles.adaptive_threshold=.045
s.cycles.sample_clamp_indirect=3.5;s.cycles.use_denoising=not external_oidn
s.render.threads_mode='FIXED';s.render.threads=cfg['threads'];s.render.use_persistent_data=True
s.render.resolution_x=W;s.render.resolution_y=H;s.render.resolution_percentage=100
s.render.film_transparent=False
s.render.image_settings.file_format='PNG';s.render.image_settings.color_mode='RGBA'
s.render.image_settings.compression=5
s.view_settings.view_transform='AgX';s.view_settings.look='AgX - Medium High Contrast'
s.world=b.data.worlds.new('Electronics lab');s.world.use_nodes=True
bg=s.world.node_tree.nodes.get('Background')
bg.inputs['Color'].default_value=(.49,.52,.55,1.)
bg.inputs['Strength'].default_value=.5*cfg['light']
s.render.filepath=str(folder/'output.png')
film=cfg.get('film','cycles')
if film not in ('cycles','half-guides-v1'):raise ValueError(film)
if external_oidn or film=='half-guides-v1':
    import steady
    s.cycles.use_denoising=False
    s.view_layers[0].cycles.denoising_store_passes=True
optics=b.data.cameras.new('Calibrated RGB');cam=b.data.objects.new('onboard',optics)
s.collection.objects.link(cam);s.camera=cam
optics.type='PERSP';optics.clip_start=1.;optics.clip_end=4500.;optics.sensor_fit='HORIZONTAL'
optics.sensor_width=36.;optics.dof.use_dof=False
def paint(name,col,rough,met,grain=6,scale=(1,1,1),depth=.008,wear=False):
    m=metal(name,col,rough,met,scale,grain,depth)
    if wear:patina(m,col)
    return m
def plain(name,col,rough=.46,met=.06):
    p=b.data.materials.new(name);p.use_nodes=True
    u=p.node_tree.nodes.get('Principled BSDF')
    u.inputs['Base Color'].default_value=(*col,1);u.inputs['Roughness'].default_value=rough
    u.inputs['Metallic'].default_value=met
    return p
jaw=paint('AC-One black oxide',(.034,.035,.038),.38,.72,14,(1,1,1),.027,True)
Coating(jaw).set(3)
base=paint('Anodised body',(.023,.024,.026),.39,.64,9,depth=.018,wear=True)
pale=paint('Warm white enamel',(.64,.65,.65),.30,.23,8)
plate=paint('CNC aluminium',(.42,.44,.46),.33,.88,13,(.018,.7,.04),.021,True)
chrome=paint('Stainless socket cap',(.44,.45,.45),.22,.93,16,(.2,1.,1.),.008)
oxide=paint('Knurled dial',(.019,.025,.030),.39,.68,11,depth=.012,wear=True)
brass=paint('Turned brass',(.61,.32,.087),.26,.91,9,(.15,.8,.7),.011,True)
warm=paint('Hard coat',(.32,.26,.17),.41,.74,9,(.07,.94,.86),.013,True)
poly=plain('Soft touch black',(.007,.009,.011),.57)
etch=plain('Recess',(.012,.012,.014),.68)
ink=plain('Laser legend',(.64,.635,.57),.5)
silk=plain('Ivory',(.72,.711,.65),.42)
black=plain('Seal',(.008,.009,.010),.67)
panel=paint('Satin bead blasted panel',[(.072,.10,.106),(.087,.101,.103),(.065,.078,.103),(.078,.105,.111)][cfg['variation']]if not cfg['dim'] else [(.18,.12,.08),(.34,.36,.37),(.08,.06,.10),(.135,.11,.081)][cfg['variation']],.42,.72,9,(.1,.68,.72),.019,True)
def transform(p=(0,0,0),a=(0,0,0)):
    return Matrix.Translation(Vector(p))@Euler(a,'XYZ').to_matrix().to_4x4()
graph={}
def link(o,parent,T):
    if parent is None:o.matrix_world=T
    else:graph.setdefault(parent,[]).append((o,T))
    return o
def block(label,xyz,mat,w=0):
    x,y,z=xyz
    vs=[(i*x,j*y,k*z)for k in (-1,1)for j in (-1,1)for i in (-1,1)]
    fs=[(0,2,3,1),(4,5,7,6),(0,1,5,4),(2,6,7,3),(0,4,6,2),(1,3,7,5)]
    o=mesh(label,vs,fs,mat)
    if w:bevel(o,w,4)
    return o
def wheel(label,ro,h,mat,w=0,ri=0,n=64,a=0.):
    vs=[];fs=[]
    for k in range(n):
        ca,sa=cos(2*pi*k/n+a),sin(2*pi*k/n+a)
        vs.extend([(u*ca,u*sa,t)for u,t in [(ro,-h),(ro,h)]+([(ri,h),(ri,-h)]if ri else [])])
    if ri:
        for k in range(n):
            i=4*k;j=4*((k+1)%n)
            for q in range(4):fs.append((i+q,j+q,j+(q+1)%4,i+(q+1)%4))
    else:
        for k in range(n):
            i=2*k;j=2*((k+1)%n)
            fs.append((i,j,j+1,i+1))
        fs+=[tuple(reversed(range(0,2*n,2))),tuple(range(1,2*n,2))]
    o=mesh(label,vs,fs,mat)
    if w:bevel(o,w,3)
    return o
def text(parent,label,xyz,sz,mat=ink,theta=-pi/2):
    d=b.data.curves.new('Laser stipple','FONT')
    d.body=label;d.align_x='CENTER';d.align_y='CENTER';d.size=sz
    d.space_character=1.11;d.resolution_u=3
    ob=b.data.objects.new('Mark',d);s.collection.objects.link(ob)
    return link(apply(ob,mat),parent,transform(xyz,(0,0,theta)))
def screw(p,T,r):
    link(wheel('Seat',r*1.15,.08,black,.02,n=32),p,T@Matrix.Translation((0,0,-.15)))
    link(wheel('Cap',r,.25,chrome,.17,n=48),p,T)
    link(wheel('Recess',.49*r,.022,etch,.01,n=6,a=.12),p,T@Matrix.Translation((0,0,.252)))
    link(wheel('Inner',.37*r,.024,base,0,n=6,a=.12),p,T@Matrix.Translation((0,0,.254)))
def desk():
    # Site coordinates X[-94,891] mm, Y[-676,710] mm.
    p=plain('Measured desktop',(.58,.54,.44),.56,0.)
    nt=p.node_tree;bs=nt.nodes.get('Principled BSDF')
    tex=nt.nodes.new('ShaderNodeTexImage')
    tex.image=b.data.images.load(str(data/'desk.png'))
    uv=nt.nodes.new('ShaderNodeTexCoord')
    nt.links.new(uv.outputs['Generated'],tex.inputs['Vector'])
    nt.links.new(tex.outputs['Color'],bs.inputs['Base Color'])
    o=block('Desk',(492.5,693.,12.5),p,1.)
    o.location=(398.5,17.,-12.5)
for n,p,target,power,sx,sy,c in [
  ('Window',(116,-230,341),(365,-65,8),1650000,280,540,(.85,.93,1.)),
  ('Bench',(507,128,351),(354,-92,18),1030000,133,460,(1.,.945,.845)),
  ('Panel',(765,-276,195),(372,-70,11),515000,103,380,(1.,.94,.91)),
  ('Wall',(192,251,186),(342,-60,7),328000,66,390,(.89,.94,1.))]:
    t=cfg['warm']
    light(n,p,target,power*cfg['light'],sx,sy,[u*v for u,v in zip(c,(1+t,1,1-t))])
desk()

def assemble():
    originals=src.parents[1]/'assets'/'acone'/'meshes'
    root=Path(os.environ.get('PRECISIONCELL_ROBOT_MESHES',originals if originals.is_dir() else data/'native'))
    pieces=set();matrices=[]
    for g in cfg['shapes']:
        parent=g['body'];typ=g['type'];item=cfg['items'].get(parent,{})
        if typ=='robot':
            nm=g['link'];f=nm+'.STL'
            # Native millimetre conversion. Use the installed original meshes where available.
            path=root/f if (root/f).is_file() else data/f
            b.ops.wm.stl_import(filepath=str(path.resolve()),global_scale=1000.)
            o=b.context.object
            bake_scale(o)
            is_finger=nm in ('right_link17','right_link18','left_link7','left_link8')
            k=jaw if is_finger else pale if nm in ('base_white','right_link13','left_link3')else base
            apply(o,k)
            if is_finger:bevel(o,.026,2)
            link(o,parent,Matrix.Identity(4))
            continue
assemble()
from ray_site import setup
setup(globals())
from electronics import collect,flex
collect(globals())
if 'arm' in cfg:
    import replay_model,hardware
    replay_model.attach(globals(),hardware)
s.cycles.max_bounces=10
s.cycles.transmission_bounces=8
if os.environ.get('MILLI_VISUAL_PROFILE', 'legacy') != 'legacy':
    sys.path.insert(0, str(Path.cwd()))
    from visual_profile import configure
    from workcell_finish import enhance
    configure(s, enhance, globals())
def render(x):
    t=time.perf_counter()
    for n,objects in graph.items():
        T=Matrix(x['transforms'][n])
        for o,q in objects:o.matrix_world=T@q
    if 'arm'in cfg:replay_model.update(x)
    flex(x)
    cam.matrix_world=Matrix(x['mount'])
    # The URDF includes the front window of the head sensor itself, 0.21–4.4 mm from its optical centre.
    optics.clip_start=6. if x['camera']=='head' else (5. if x['camera']=='wrist_cam'else 1.)
    ww,hh=x.get('reference',(640,480))
    s.render.resolution_y=round(W*hh/ww)
    fx,fy,cx,cy=x['K']
    ratio=fx/fy
    s.render.pixel_aspect_x=max(1.,1./ratio);s.render.pixel_aspect_y=max(1.,ratio)
    optics.lens=fx*36./ww
    optics.shift_x=((ww-1)*.5-cx)/ww
    optics.shift_y=ratio*(cy-(hh-1)*.5)/ww
    s.cycles.seed=815
    b.context.view_layer.update()
    errs=[]
    for u,v,d in [(12,52,50.),(320,240,168.),(629,452,650.)]:
        p=cam.matrix_world@Vector(((u-cx)/fx*d,-(v-cy)/fy*d,-d))
        pred=world_to_camera_view(s,cam,p)
        errs.append(math.hypot(ww*pred.x-.5-u,hh*(1-pred.y)-.5-v))
    assert max(errs)<.004,errs
    if cfg.get('task')=='terminal' and x.get('terminal_visibility'):
        from springwire.sight import inspect
        return dict(projection=max(errs),seq=x['seq'],audit=inspect(globals(),x))
    if external_oidn or film=='half-guides-v1':
        media=steady.record(b,s,folder,x)
    else:
        b.ops.render.render(write_still=True)
        media={}
    return dict(projection=max(errs),seconds=time.perf_counter()-t,seq=x['seq'],objects=len(s.objects),spp=cfg['spp'],**media)
print('PRECISIONCELL READY {}',flush=True)
for line in sys.stdin:
    if line.strip()=='quit':break
    print('PRECISIONCELL FRAME '+json.dumps(render(json.loads(line))),flush=True)
if external_oidn or film=='half-guides-v1':steady.close()
