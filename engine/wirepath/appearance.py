"""A wired sensor distribution test panel. All moving solids and cable directors follow recorded poses in millimetres."""
import math
import numpy as np
from .surface import sweep,COUNT,EDGES
def create(G):
    globals().update({k:v for k,v in G.items()if not k.startswith('_')and k not in globals()})
    global C,shell,ivory,phenolic,turq,railmat,blackox,pad,strip,slate,jacket,bronze,shiny,cutout,tape,orange,graphite,nail,metallic,oxide2,inkblack,marker,zamak
    C=cfg['part']
    shell=paint('Slate enclosure',(.099,.119,.139),.392,.492,14,(1.,.09,1.),.017,True)
    ivory=paint('Light nylon 6.6',(.57,.546,.461),.399,.077,35,depth=.0051)
    phenolic=paint('POM catch',(.032,.044,.051),.416,.07,19,depth=.006,wear=True)
    turq=paint('DIN terminal dark petroleum',(.017,.147,.151),.442,.09,14,depth=.0069,wear=True)
    railmat=paint('Shot peened mounting plate',(.311,.338,.352),.388,.738,14,(.019,.276,.292),.0223,True)
    blackox=paint('Black phosphate',(.027,.033,.043),.353,.737,7,depth=.0092)
    pad=paint('Foamed bench pad',(.046,.091,.113),.684,.043,19,depth=.019)
    strip=paint('Adhesive marking sleeve',(.685,.657,.525),.455,.0074,17,depth=.008)
    slate=paint('Port map, grey',(.156,.175,.19),.368,.147,11,depth=.008)
    jacket=paint('Black grey polyurethane',(.015,.018,.022),.391,.012,7,depth=.0093)
    bronze=turned('Brass contact pins',(.717,.432,.097),.225,.831,8.4)
    shiny=turned('Ground chrome sleeve',(.522,.534,.528),.256,.943,7.4)
    cutout=plain('Recess',(.0043,.006,.008),.654,.081)
    tape=plain('Print on rubber',(.637,.664,.663),.493,.094)
    orange=paint('Vermilion elastomer',(.702,.131,.021),.418,.043,18,depth=.0077,wear=True)
    graphite=paint('Glass reinforced dark nylon',(.054,.062,.071),.405,.073,25,depth=.0071)
    nail=turned('Hard oxide',(.054,.061,.065),.3,.848,6.8)
    metallic=paint('Milled aluminium',(.434,.467,.497),.254,.857,19,(.14,1.,.069),.007,True)
    oxide2=paint('Blue steel',(.051,.09,.129),.328,.721,18,(.31,.08,.65),.011,True)
    inkblack=plain('Painted letters',(.015,.018,.022),.579,.112)
    marker=plain('Stencil white',(.659,.706,.682),.566,.184)
    zamak=turned('Brushed locking nut',(.229,.235,.228),.338,.81,4.8)
    foundation();module();junction();supports();guides();tools();distal();wiring();room();trim_panel()
def lighting():
    for obj in b.data.lights:
        obj.energy*={'Window':.48,'Bench':.75,'Panel':.69,'Wall':.36}.get(obj.name,.86)
    s.world.node_tree.nodes.get('Background').inputs['Strength'].default_value=.227
    s.view_settings.exposure=.398
    light('Ceiling diffuser',(365.,-211.,397.),cfg['C'],279000.,268.,108.,(1.,.922,.85))
    light('Bench work light',(443.,226.,265.),cfg['C'],614000.,252.,39.,(.845,.948,1.))
    light('Strip return',(562.,34.,221.),cfg['C'],207000.,17.,208.,(.722,.846,1.))
def printlabel(g,label,x,y,z,size,m,bold=False):
    g.mark(label,(x,y,z),size,m,(0.,0.,pi),bold)
def fixing(g,x,y,z,r=2.1,dark=False,h=.31):
    g.disc('Fastener counterbore',(x,y,z+.012),r*1.166,.03,cutout,.006)
    g.disc('Screw turned head',(x,y,z+h/2+.003),r,h,nail if dark else shiny,.046)
    g.disc('Hex inlet',(x,y,z+h+.012),r*.515,.019,cutout,.002,n=6,r=(0.,0.,.23*x+.081*y))
    g.disc('Hex floor',(x,y,z+h+.025),r*.406,.01,blackox if dark else zamak,.002,n=6,r=(0.,0.,.23*x+.081*y))
def foundation():
    lab=Group(None)
    lab.part('ESD mat',(402.,0.,.77),(590.,972.,1.54),pad,.462)
    for t in (0.,3.16):
        for a in (1,-1):
            lab.part('Weld seam',(402.+a*(286.-t),0.,1.542),(.51,951.-t*2,.022),graphite,.009)
            lab.part('Weld seam',(402.,a*(475.-t),1.542),(572.-t*2,.5,.022),graphite,.009)
    g=Group('cell');h=C['Z']-5.
    g.part('Box folded edges',(0,0,-5.-h*.49),(414.,194.,h*.971),shell,3.5)
    g.part('Dark gasket',(0,0,-5.4),(419.,199.,1.15),phenolic,.315)
    g.part('Face plate',(0,0,-2.5),(427.,211.,5.),railmat,.923)
    for z in (-6.8,-12.4,-15.72):
        g.part('Return seam',(0.,97.,z),(402.,.12,.67),blackox,.031)
    for x in (-199.,-128.,-48.,48.,128.,199.):
        for y in (-91.,91.):fixing(g,x,y,-.006,3.29,False,.265)
    for side in (-1,1):
        for y in (-48.,0.,48.):
            x=204.*side;fixing(g,x,y,.0,2.14,False,.16)
    # Bench assembly identification, two screw heads and a legible part number.
    g.part('Asset card',(143.,-81.,.112),(98.,18.,.223),oxide2,.262)
    for x in (99.,187.):fixing(g,x,-81.,.236,1.56,True,.201)
    printlabel(g,'SENSOR   /   BRANCH   03',143.,-84.,.235,4.23,marker,True)
    printlabel(g,'M8    -    PUR     3 x 0.25      /      A 17',143.,-77.2,.235,2.54,marker)
    for y in (-64.,77.):
        g.part('Witness line',(0.,y,.012),(366.,.29,.021),slate)
    for x in (-154.,-25.,114.):
        for j in (-1,1):
            g.part('Datum stroke',(x,77.+j*1.83,.012),(.336,3.66,.023),inkblack)
    for x in (-104.,66.):
        for y in (-72.,87.):
            for d in (-9.,-3.,3.,9.):
                g.part('Enclosure vent',(x+d,y,.017),(2.12,7.49,.04),cutout,.04)
                g.part('Turned vent lip',(x+d+.45,y,.041),(.495,6.3,.02),graphite)
def module():
    g=Group('cell',C['bridge']);X,Y,H=C['box'];h=H*.5
    g.part('Field IO distributor',(0,0,-.8),(X,Y,H-1.6),graphite,1.71)
    g.part('Peripheral gasket',(0.,0.,h-2.),(X-.47,Y-.68,.811),orange,.314)
    g.part('Casing',(0.,0.,h-1.14),(X-.41,Y-.56,1.461),phenolic,.523)
    g.part('I/O connector face',(0.,-1.,h-.489),(X-5.,Y-6.,.332),slate,.169)
    for x in (-38.2,38.2):
        for y in (-15.1,15.1):fixing(g,x,y,h-.312,1.626,True)
    for i,x in enumerate((28.5,9.5,-9.5,-28.5)):
        y=-1.
        g.disc('Skirt',(x,y,h-.264),7.659,.219,blackox,.086,n=6,r=(0.,0.,.21))
        g.disc('Nickel flange',(x,y,h-.107),6.5,.272,shiny,.082,ri=4.774)
        g.disc('Inner chamfer',(x,y,h-.051),4.94,.298,zamak,.057,ri=4.12)
        g.disc('Contact recess',(x,y,h-.011),4.2,.082,cutout,.008)
        g.disc('Moulded insert',(x,y,h+.043),3.14,.101,graphite,.021)
        for j in (0,1,2):
            a=pi*j*.5+pi/4;u=x+1.666*cos(a);v=y+1.666*sin(a)
            g.disc('Eyelet',(u,v,h+.122),.49,.1,bronze,.013)
            g.disc('Ferrule aperture',(u,v,h+.177),.363,.023,cutout)
        g.part('Polarization key',(x+2.,y-2.,h+.128),(.72,1.34,.11),phenolic,.023,r=(0.,0.,pi/4))
        printlabel(g,'X'+str(i+1),x,9.93,h-.302,2.82,marker)
        for d in (-1,1):
            g.disc('Recessed indicator',(x+d*1.75,-11.64,h-.281),.922,.124,blackox,.042)
            g.disc('Light pipe',(x+d*1.75,-11.64,h-.201),.719,.171,turq if d<0 else orange,.054)
    printlabel(g,'ISOLATED  I/O       |       M8  -  3P',0.,-16.13,h-.292,2.66,marker,True)
    g.part('Rib',(0.,16.13,h-.282),(66.,.421,.073),orange,.011)
def junction():
    g=Group('cell');x,y,z=C['origin'];X=x-24.
    g.part('Moulded splice block',(X,y,9.),(36.,31.,18.),phenolic,1.29)
    g.part('Dust gasket',(X,y,15.023),(36.12,31.11,.585),turq,.211)
    g.part('Laser etched cap',(X,y,18.024),(27.,22.,.126),graphite,.09)
    for a in (-1,1):
        for b0 in (-1,1):fixing(g,X+14.41*a,y+b0*12.21,17.996,1.591,True,.139)
    printlabel(g,'J3',X,y-2.71,18.106,6.,marker,True)
    printlabel(g,'SPLICE',X,y+4.,18.106,2.63,marker)
    for s0,a,w,r,m in ((1,.44,1.,5.4,nail),(1,2.43,3.24,5.61,zamak),(1,4.96,2.25,4.55,phenolic),(-1,2.6,5.26,6.53,zamak),(-1,7.,5.,5.84,blackox)):
        g.disc('Strain relief ferrule',(X+s0*(18.+a),y,z),r,w,m,.11,n=6 if m==zamak else 48,r=AX)
    g.disc('Sheath entry',(x-.79,y,z),3.48,1.93,jacket,.26,n=56,r=AX)
    g.bead('Upstream cable',[(X-26.,y,z),(-215.,y,10.),(-242.,y-8.,2.),(-267.,y+1.,-33.),(-294.,y+38.,-48.),(-352.,y+66.,-50.),(-510.,y+71.,-49.)],4.21,jacket)
    # The second branch is fixed to the panel, separate from the flexible test cable.
    for a,w,r,m in [(17.,3.,5.6,zamak),(20.,3.3,5.38,nail),(23.,4.,3.38,jacket)]:
        g.disc('Fixed lead gland',(X,y+a,z),r,w,m,.131,n=6 if m==zamak else 48,r=(pi/2,0.,0.))
    g.bead('Fixed branch',[(X,y+22.,z),(X,-6.,8.),(X,30.,5.8),(X,61.,5.8),(-184.,78.,5.9),(-199.,81.,6.31),
            (-220.,81.,4.),(-247.,79.,-23.),(-288.,80.,-50.),(-355.,58.,-51.),(-454.,61.,-49.)],1.815,jacket)
    for y0 in (12.,46.):
        g.part('P-clip foot',(X,y0,1.6),(18.,6.,3.2),phenolic,.47)
        g.disc('Wire saddle',(X,y0,5.61),3.53,5.61,graphite,.219,ri=1.78,r=(pi/2,0.,0.))
        for k in (-1,1):fixing(g,X+6.27*k,y0,3.2,1.53)
    for i,yy in enumerate((42.,45.,48.)):
        g.disc('Printed boot band',(X,yy-14.,5.81),1.906,2.53,strip,.08,r=(pi/2,0.,0.))
def supports():
    g=Group('cell');x,y,z=C['origin'];mid=x+C['s1'];last=x+C['length'];h=z-C['diameter']*.5-C['clearance']
    for lo,hi in ((x,mid-12.),(mid+12.,last-4.)):
        p=(lo+hi)*.5
        g.part('Cable feed pedestal',(p,y,(h-1.6)/2),(hi-lo,10.6,h-1.6),shell,.323)
        g.part('Anti-scuff strip',(p,y,h-.8),(hi-lo-.08,10.6,1.6),turq,.228)
        for i in (lo+7.,hi-7.):
            for s0 in (1,-1):fixing(g,i,y+s0*3.71,h-.021,1.10,True,.104)
        g.part('Feed reference line',(p,y+7.5,.011),(hi-lo-3.,.481,.021),slate)
    for i,(x,y)in enumerate(((last+C['lead'],y),(C['gate1']+C['length']+C['lead']-C['s1'],C['row']))):
        h=z-4.5-C['clearance']
        g.part('Park pedestal',(x,y,(h-.8)/2),(17.8,8.62,h-.8),metallic,.183)
        g.part('Rubber seat',(x,y,h-.4),(17.8,8.62,.8),phenolic,.181)
        for sign in (-1,1):
            g.part('Reference mark',(x+sign*13.,y,.017),(.44,21.,.026),inkblack)
            g.part('Reference mark',(x+sign*10.5,y+9.43,.017),(5.,.323,.026),inkblack)
        printlabel(g,('PICK'if i==0 else 'PARK'),x,y+15.1,.043,3.29,inkblack,True)
    u,v=-64.,11.
    for a,e,r,m in [(0.,1.18,10.55,shiny),(1.,2.18,9.72,cutout),(2.,16.42,10.55,turq),(16.14,17.,9.76,nail),(16.96,19.49,10.55,graphite)]:
        disk(g,'Bend guide',(u,v),r,a,e,m,.236)
    fixing(g,u,v,19.337,3.62,True,.178)
    for i in range(3):
        a=(i*.54)+1.42
        g.disc('Roller cap inset',(u+7.76*cos(a),v+7.76*sin(a),19.488),.804,.03,orange,.013)
    printlabel(g,'R1',u,v-17.7,.049,3.,inkblack,True)
def solid(item,m,edge):
    # Retain the actual compiled coordinates of the clip tips, toe pockets and contact surfaces.
    t=item['kind'];h=item['half'];P=Matrix(item['coord']);n=item['n'];parent=item['part']
    if t=='mesh':
        o=mesh(n,item['v'],item['f'],m)
        bevel(o,edge,3)
    elif t=='box':o=block(n,h,m,edge)
    elif t=='sphere':
        sphere(Group(parent),P.translation,h[0],m,n=28,l=17)
        return
    elif t in ('capsule','cylinder'):
        o=wheel(n,h[0],h[1],m,0. if t=='capsule'else edge,n=40)
        if t=='capsule':
            for z in (-h[1],h[1]):sphere(Group(parent),P@Vector((0.,0.,z)),h[0],m,n=36,l=21)
    else:raise ValueError(t)
    link(o,parent,P)
def guides():
    for el in cfg['solid']:
        if el['part'].startswith('ear'):solid(el,ivory if 'nib'not in el['n']else strip,.052)
        if el['part'].startswith('keeper'):solid(el,graphite if 'foot'in el['n']else phenolic,.132)
    for j in range(3):
        g=Group('keeper'+str(j))
        for sign in (-1.,1.):
            fixing(g,0.,sign*6.,3.04,1.42,False,.227)
            g.disc('Return pivot',(0.,sign*3.31,3.1),1.034,6.68,nail,.082,r=AX)
            for sx in (-1.,1.):g.disc('Pivot head',(sx*3.36,sign*3.31,3.1),.894,.193,zamak,.09,r=AX)
        g.part('Label',(0.,15.86,.102),(14.4,7.36,.2),oxide2,.143)
        printlabel(g,'K'+str(j+1),0.,15.91,.211,4.52,marker,True)
        for side in (-1.,1.):
            g.part('Centre reference',(side*8.8,0.,.015),(4.1,.352,.023),inkblack)
    g=Group('cell')
    printlabel(g,'CBL - 03',C['origin'][0]+C['s1'],-56.,.042,3.8,inkblack,True)
def tools():
    for el in cfg['solid']:
        if el['part'].startswith(('pinch','cage')):
            n=el['n']
            mat=metallic if n.endswith('web')else oxide2 if 'back'in n or n.endswith(('bridge','sole'))else jacket if 'pinch'in n else turq
            solid(el,mat,.056)
    for j,name in enumerate(('pinch','cage')):
        u=C['right']if j else C['left']
        a=math.radians(C['rtheta']if j else C['ltheta'])
        for i in range(2):
            s0=(C['rsign']if j else C['lsign'])*(1-2*i)
            g=Group(name+str(i))
            A=np.array(u)+7.45*np.array([sin(a),0.,cos(a)])
            g.part('Finger coupler',A+[0.,1.77*s0,0.],(8.76,3.7,4.62),blackox,.265,r=(0.,a,0.))
            for d in (-1,1):
                p=A+[d*2.32*cos(a),3.68*s0,-d*2.32*sin(a)]
                g.disc('Screw head',p,1.176,.39,shiny,.115,r=(pi*.5,0.,0.))
                g.disc('Drive socket',p+[0.,.202*s0,0.],.65,.037,cutout,.014,n=6,r=(pi*.5,0.,0.))
            if j:
                for x in (-6.35,6.35):
                    g.disc('Replaceable pad fastener',(x,s0*1.759,7.31),.76,.242,metallic,.053,r=(pi*.5,0.,0.))
                    g.disc('Drive recess',(x,s0*1.889,7.31),.414,.042,cutout,.022,n=6,r=(pi*.5,0.,0.))
def distal():
    g=Group('plug');l=C['lead'];w=C['boot_width']
    g.part('Overmold core',(0.,0.,0.),(18.,w,9.),graphite,.88)
    for z in (-4.28,4.28):
        g.part('Grip shoulder',(0.,0.,z),(16.9,w-.82,.544),phenolic,.215)
    for j in range(7):
        a=j-3.
        g.part('Strain relief channel',(a*2.042,0.,4.566),(.46,7.94,.12),jacket,.056)
    g.part('Molded marker',(0.,0.,4.646),(11.13,6.49,.138),strip,.23)
    printlabel(g,'B03',0.,0.,4.731,3.732,inkblack,True)
    g.disc('Bend relief',(-.5*(l+8.),0.,0.),2.84,l-8.,jacket,.28,r=AX)
    for j in range(5):
        g.disc('Bellows',(-l+.56+1.4*j,0.,0.),2.931+.093*j,.9,graphite,.19,r=AX)
    g.disc('Nut shoulder',(9.6,0.,0.),4.43,1.32,nail,.156,r=AX)
    g.disc('Nickel barrel',(13.52,0.,0.),4.46,7.22,shiny,.126,r=AX)
    for j in range(56):
        a=math.tau*j/56.
        g.part('Knurled rim',(13.44,4.42*cos(a),4.42*sin(a)),(5.12,.174,.141),zamak,.021,r=(a,.0,.047))
    for x in (10.364,16.676,17.91):
        g.disc('Barrel rolled groove',(x,0.,0.),4.481,.213,nail,.03,r=AX)
    g.disc('M8 shell',(18.68,0.,0.),3.828,4.68,zamak,.098,ri=2.877,n=72,r=AX)
    for j in range(6):
        g.disc('Threaded nose',(17.47+j*.563,0.,0.),3.886,.223,shiny,.071,ri=3.769,n=72,r=AX)
    g.disc('Insulator',(18.43,0.,0.),2.91,1.54,phenolic,.142,r=AX)
    for a in (pi*.25,pi*.75,pi*1.25):
        g.disc('Signal pin',(19.84,1.6*cos(a),1.6*sin(a)),.412,2.12,bronze,.132,r=AX)
def sheath():
    from PIL import Image as Raster,ImageDraw,ImageFont
    # Computed industrial jacket stencil, UV-locked to material coordinates.
    coat=plain('Printed jacket RAL 7021',(.017,.02,.025),.393,.021)
    nt=coat.node_tree;bs=nt.nodes['Principled BSDF']
    bs.inputs['Coat Weight'].default_value=.18;bs.inputs['Coat Roughness'].default_value=.367
    w,H=4096,384
    tex=Raster.new('L',(w,H),0)
    font=ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf',38)
    draw=ImageDraw.Draw(tex)
    text='PUR   3x0.25 mm2   /   B03   -   24 AWG     '
    for j in range(4):
        draw.text((56.+1030.*j,283.),text,font=font,fill=218,anchor='lm')
    a=np.array(tex)/255.;a=a[::-1,::-1]
    arr=np.ones((H,w,4),np.float32)
    arr[:,:,:3]=np.array([.014,.018,.022])+a[:,:,None]*np.array([.538,.533,.479])
    film=b.data.images.new('Jacket ink',width=w,height=H,float_buffer=True)
    film.colorspace_settings.name='Non-Color'
    film.pixels.foreach_set(arr.ravel());film.update()
    stamp=nt.nodes.new('ShaderNodeTexImage');stamp.image=film
    uv=nt.nodes.new('ShaderNodeTexCoord').outputs['UV']
    nt.links.new(uv,stamp.inputs['Vector']);nt.links.new(stamp.outputs['Color'],bs.inputs['Base Color'])
    v=nt.nodes.new('ShaderNodeVectorMath');v.operation='MULTIPLY';v.inputs[1].default_value=(C['length'],math.pi*C['diameter'],1.)
    nt.links.new(uv,v.inputs[0])
    noise=nt.nodes.new('ShaderNodeTexNoise');noise.inputs['Scale'].default_value=11.36
    noise.inputs['Roughness'].default_value=.684;noise.inputs['Detail'].default_value=5.
    nt.links.new(v.outputs['Vector'],noise.inputs['Vector'])
    bump=nt.nodes.new('ShaderNodeBump');bump.inputs['Distance'].default_value=.019;bump.inputs['Strength'].default_value=.384
    nt.links.new(noise.outputs['Fac'],bump.inputs['Height']);nt.links.new(bump.outputs['Normal'],bs.inputs['Normal'])
    return coat
def wiring():
    global flexline
    n=C['n'];h=C['length']/n;r=C['diameter']*.5
    m=(n-1)*EDGES+2;face=[];uv=[]
    pos=[];offset=0
    for i in range(m):
        u=0. if not i else 1. if i==m-1 else ((i-1)//EDGES+1)/n
        pos.append(u)
    for i in range(m-1):
        for j in range(COUNT):
            quad=[(i,j),(i,j+1),(i+1,j+1),(i+1,j)]
            face.append(tuple(a*COUNT+v%COUNT for a,v in quad));uv.extend((pos[a],v/COUNT)for a,v in quad)
    phi=2.*pi*np.arange(COUNT)/COUNT;H=np.arange(m)*C['length']/(m-1)
    verts=np.stack([np.broadcast_to(H[:,None],(m,COUNT)),np.tile(r*np.cos(phi),(m,1)),np.tile(r*np.sin(phi),(m,1))],-1)
    flexline=mesh('Dynamic PUR cable',verts.reshape(-1,3).tolist(),face,sheath())
    layer=flexline.data.uv_layers.new(name='Extruded sleeve')
    layer.data.foreach_set('uv',np.array(uv,dtype=np.float32).ravel())
    for f in flexline.data.polygons:f.use_smooth=True
    flexline.data.update()
def update(x):
    n=C['n'];f=np.array([x['transforms']['span'+str(j)]for j in range(n)])
    v=sweep(f,C['length']/n,C['diameter']*.5)
    flexline.data.vertices.foreach_set('co',v.astype(np.float32).ravel())
    flexline.data.update()
def room():
    g=Group(None,(749.,34.,207.),(pi/2.,0.,-pi/2.))
    g.part('Interface panel',(0.,0.,8.),(342.,103.,18.),shell,2.03)
    g.part('Fascia',(0.,0.,17.35),(337.,99.1,1.),railmat,.33)
    for x in (-157.,157.):
        for y in (-41.,41.):fixing(g,x,y,17.91,3.02,True)
    g.part('Patch card',(-82.,0.,18.66),(128.,39.,1.72),blackox,.56)
    g.mark('SENSOR    TEST',(-82.,5.77,19.63),10.16,marker)
    g.mark('DI    /    24 V      -      CH. 01   -   04',(-82.,-7.,19.63),4.83,tape)
    for j in range(4):
        x=9.+j*39.;y=-4.
        for r,a,z,m in [(13.,18.,19.69,graphite),(10.42,19.66,24.,shiny),(9.73,23.96,24.9,nail),(8.11,24.87,25.28,cutout)]:
            disk(g,'Backplate socket',(x,y),r,a,z,m,.142)
        for v in (0.,pi*.5,pi,1.5*pi):g.disc('Contact',(x+4.*cos(v),y+4.*sin(v),25.51),1.21,.71,bronze,.165)
        g.mark('CH '+str(j+1),(x,18.,18.),5.8,inkblack)
def trim_panel():
    g=Group('cell')
    # Index plate with service data, fiducial and center punch marks.
    g.part('Die-cut service label',(-146.,-79.3,.09),(74.,17.16,.182),strip,.15)
    printlabel(g,'A-17   /   J3    SIGNAL',-156.2,-81.47,.201,3.29,inkblack,True)
    printlabel(g,'FITTING PLATE   06',-156.2,-76.8,.201,2.29,inkblack)
    bars=[1,2,1,1,3,1,1,2,4,3,1,2,1,3,2,1,4,1,1,2,1,2,3,1,1,2,3,1]
    p=-111.75
    for j,h in enumerate(bars):
        p-=.266*h
        if j%2:continue
        g.part('Inventory line',(p+.133*h,-79.26,.198),(.266*h,11.1,.012),inkblack)
    for x,y in [(-101.,-82.),(81.,-82.),(-84.,63.),(172.,58.)]:
        for a in (-1.,1.):
            g.disc('Tapped insert',(x+4.*a,y,.021),1.851,.053,shiny,.015,ri=1.27)
            g.disc('Tap shadow',(x+4.*a,y,.012),1.315,.037,cutout,.02)
            g.disc('Counterbore shoulder',(x+4.*a,y,.038),1.192,.011,zamak,.006,ri=.987)
    for x in (-79.,95.):
        for a in (-1,1):
            g.part('Punch ticks',(x+a*3.3,8.,.027),(.403,2.19,.027),inkblack)
        g.part('Punch ticks',(x,8.,.026),(6.84,.367,.027),inkblack)
    for i in range(19):
        h=3.76 if i%5==0 else 1.74
        g.part('Gauge graduation',(78.+i*2.,77.+h/2,.032),(.253,h,.023),inkblack)
    printlabel(g,'mm',70.,80.,.042,2.478,inkblack)
    g.part('Interface flange',(0.,-1.,.08),(102.,19.,.172),blackox,.076)
    for x in (-47.15,47.15):fixing(g,x,-1.,.173,2.924,True,.224)
    for i in range(2):
        g.part('Lock tab',(0.,-23.55+45.27*i,.09),(76.,2.76,.166),nail,.111)
        for x in (-32.,32.):fixing(g,x,-23.55+45.27*i,.164,1.29,False,.161)
