"""M-key service pallet. Millimetres in each solved body; no added viewpoints or pose overrides."""
def create(G):
    globals().update({k:v for k,v in G.items() if not k.startswith('_')})
    global C,mask,trace,fr4,cardmask,feed,finish,glass,trim,al,lining,socket,chip,bga,et,inkjet,crown,plated,natural,lever,wire,anode,steel,tin,rubber,post,sleeve,accent,blades
    C=cfg['part']
    mask=paint('Anthracite solder mask',(.017,.021,.026),.337,.13,23,(.87,.66,1.),.0027)
    trace=paint('HA copper below resist',(.037,.047,.053),.272,.247,29,(.18,1.,.36),.0016)
    fr4=paint('Woven substrate',(.235,.202,.113),.542,.04,17,depth=.005)
    cardmask=paint('Night blue solder resist',(.009,.04,.067),.349,.16,25,(.96,.76,.44),.0025)
    feed=paint('Traces below blue lacquer',(.015,.072,.115),.318,.202,27,(.17,.89,.97),.0018)
    finish=paint('Satin brass rivet',(.374,.225,.073),.329,.772,11,(.335,.59,.69),.0035)
    glass=paint('Laser mark on die',(.214,.218,.216),.611,.042,36,depth=.001)
    trim=paint('Hard anodized aluminium',(.058,.076,.085),.417,.668,17,(.18,.84,.78),.0064,True)
    al=paint('Milled aluminium',(.415,.448,.469),.309,.838,14,(.085,.437,.741),.006,True)
    lining=paint('Dissipative liner',(.047,.085,.109),.727,.024,8,(1.,1.,1.),.047)
    socket=paint('Charcoal moulded LCP',(.009,.0092,.0097),.426,.044,34,depth=.0027)
    chip=paint('Transfer mould compound',(.024,.025,.024),.548,.032,19,depth=.0046)
    bga=paint('Matte encapsulant',(.017,.019,.022),.552,.041,18,depth=.004)
    et=plain('Oxide recess',(.004,.005,.005),.658,.04)
    inkjet=plain('Silk ivory',(.664,.694,.649),.512,.045)
    crown=paint('Spring phosphor bronze',(.673,.39,.132),.211,.91,17,(.16,.67,.26),.0017)
    plated=paint('Connector plating',(.843,.508,.121),.205,.913,24,(.18,1.,.52),.0014)
    natural=paint('ESD engineering polymer',(.511,.505,.413),.493,.017,19,depth=.0046)
    lever=paint('Black lever',(.034,.034,.031),.331,.032,23,depth=.004)
    wire=paint('Dark bore',(.014,.015,.017),.561,.119,9,depth=.005)
    anode=paint('Bead-blasted rail',(.142,.163,.167),.403,.756,13,depth=.009,wear=True)
    steel=paint('Counterbore steel',(.448,.467,.489),.257,.897,14,(.12,.66,.27),.0036)
    tin=paint('Solder fillet',(.514,.547,.549),.251,.836,21,(.414,.526,.614),.003)
    rubber=paint('ESD silicone grip',(.048,.047,.048),.697,.012,16,depth=.007)
    post=paint('Muted safety amber',(.648,.185,.024),.302,.029,18,depth=.0025)
    sleeve=paint('Dark grey dissipative acetal',(.067,.073,.079),.552,.034,14,depth=.006)
    accent=plain('Interface stencil',(.113,.48,.55),.466,.052)
    blades=[]
    for t in cfg['solids']:skin(t)
    service();controller();module();clamp();guide();bench()
def skin(t):
    n=t['n'];h=t['half'];p=t['part'];M=Matrix(t['coord']);kind=t['kind']
    if p=='fixture':
        mat=socket;w=.018
        if n=='host':mat=mask;w=.038
        if n.startswith(('bed','ceiling','backwall','stopbase','canopy')):w=0.
        if n=='bedplate':mat=al;w=1.37
        if n.startswith(('bolt','axle')):mat=steel;w=.19
        if n.startswith(('gull','wing')):mat=tin;w=.04
        if n.startswith(('spacer','boss')):mat=finish;w=.115
        if n=='cradle_mount':mat=anode;w=.93
        if n=='cassette':mat=sleeve;w=.62
        if n.startswith(('rail','rear_fence','nest')):mat=natural;w=.115
        if n in ('external','link0','link1'):mat=ins;w=.095
        if n.startswith(('pwm','qfn')):mat=bga;w=.048
        if n=='locator':w=.008
    elif p.startswith('blade'):
        mat=plated;w=0.
    elif p=='card':
        mat=cardmask;w=0.
        if n.startswith(('ic','pm')):mat=chip if n!='ic0'else bga;w=.109
        if n.startswith('bevel'):mat=fr4
        if n.startswith('pad'):mat=plated;w=.004
    elif p in ('retainer','shoe'):
        mat={'post':post,'shoe_contact':natural}.get(n,lever);w=.069
    else:
        mat=trim;w=.181
        if n.startswith(('finger_clip','adapter')):mat=anode;w=.137
        if n.startswith('edge'):mat=rubber;w=.083
        if n in ('pusher','shaft'):mat=steel;w=.072
        if n=='ferrule':mat=finish;w=.099
        if n=='attachment':mat=oxide;w=.713
    if kind=='box':o=block(n,h,mat,min(w,min(h)*.61))
    elif kind=='mesh':
        o=mesh(n,t['v'],t['f'],mat)
        if w>0.:bevel(o,w,2)
    elif kind=='cylinder':o=wheel(n,h[0],h[1],mat,w,n=48)
    elif kind=='capsule':
        # Continuous crown and both end caps from a single surface of revolution, on its true slidable body.
        seg=24;verts=[];faces=[]
        for side in (-1,1):
            for ang in np.linspace(-pi/2,0.,7)+((pi/2)if side>0 else 0.):
                rad=max(.00001,h[0]*cos(ang));a=h[1]*side+h[0]*sin(ang);i0=len(verts)
                for i in range(seg):
                    u=i0+i;v=i0+(i+1)%seg
                    if i0:faces.append((u-seg,v-seg,v,u))
                    verts.append((rad*cos(2*pi*i/seg),rad*sin(2*pi*i/seg),a))
        o=mesh(n,verts,faces,mat)
        for f in o.data.polygons:f.use_smooth=True
    else:raise ValueError(n)
    link(o,p,M)
def fix(parent,o):return link(o,parent,o.matrix_world.copy())
def stamp(p,label,xyz,size,m,side='axial',spin=0.):
    return fix(p,tag(transform(xyz,(0.,0.,spin)),label,(0.,0.,0.),size,m,side))
def cube(p,label,xyz,size,m,w=0.,a=(0.,0.,0.)):return link(block(label,[v*.5 for v in size],m,w),p,transform(xyz,a))
def disc(p,name,x,y,z,r,h,m,ri=0.,n=32,w=0.,a=0.):
    return link(wheel(name,r,h*.5,m,w,ri,n,a),p,transform((x,y,z)))
def sockethead(p,x,y,z,r,theta=0.):
    disc(p,'Hex chamfer',x,y,z+.002,r*.54,.014,anode,n=6,a=theta)
    disc(p,'Hex socket',x,y,z+.011,r*.451,.01,et,n=6,a=theta)
    disc(p,'Socket floor',x,y,z+.019,r*.344,.012,wire,n=6,a=theta)
def via(p,x,y,z,m):
    disc(p,'Plated via',x,y,z+.005,.201,.014,m,n=16)
    disc(p,'Via bore',x,y,z+.014,.116,.009,et,n=14)
def track(p,route,z,m,w=.119):
    for (x,y),(a,d)in zip(route,route[1:]):
        cube(p,'Copper track',((x+a)*.5,(y+d)*.5,z),(math.hypot(a-x,d-y),w,.006),m,0.,(0.,0.,math.atan2(d-y,a-x)))
def service():
    p='fixture';top=11.-C['Z'];cx,cy,cz=C['source']
    for x in (-96.,17.):
        for y in (-20.1,59.11):
            disc(p,'Fixing counterbore',x,y,top+.002,3.46,.018,wire)
            disc(p,'Chamfer',x,y,top+.008,3.663,.014,steel,ri=3.42)
            disc(p,'Flush screw',x,y,top+.021,3.046,.018,steel)
            sockethead(p,x,y,top+.029,2.72,.58+x/4.)
    for x in (-77.,-57.,-37.,-17.,3.):
        for y in (-22.,61.48):
            disc(p,'Locating hole',x,y,top+.008,1.565,.022,etch)
            disc(p,'Seat bevel',x,y,top+.019,1.78,.014,anode,ri=1.461)
    stamp(p,'2280    M     /    07',(-93.,.41,top+.019),2.38,trim,'top')
    stamp(p,'PCB     04',(9.,38.,top+.017),2.28,trim,'top')
    for j in range(5):
        x=cx-74.5+j*15.25
        cube(p,'Milled feed channel',(x,cy,-1.591),(7.12,16.5,.018),wire)
        for u in (-3.6,3.6):cube(p,'Pocket highlight',(x+u,cy,-1.588),(.09,16.55,.021),anode)
    for x in (cx-79.5,cx-.39):
        for y in (cy+11.45,cy-11.45):
            disc(p,'Loader countersink',x,y,-1.593,1.60,.021,et)
            disc(p,'Fastener',x,y,-1.579,1.344,.019,steel)
            sockethead(p,x,y,-1.565,1.316,y*.17)
    for x in (cx-8.5,cx-66.9):
        for y in (cy+12.16,cy-12.16):
            disc(p,'Rail dowel',x,y,cz-C['thickness']*.5+.48,.372,.014,steel)
    stamp(p,'M    2280',(cx-38.,cy+11.34,-1.585),2.04,inkjet)
    for x in (-82.,13.5):
        for y in (-14.3,14.3):
            sockethead(p,x,y,1.5,2.213,.4*x+y)
            disc(p,'Washer',x,y,.007,3.154,.014,steel,ri=2.334)
            disc(p,'GND pad',x,y,.005,3.42,.012,finish,ri=3.16)
def controller():
    p='fixture'
    for sgn in (-1,1):
        cube(p,'Carrier PCB laminate',(-35.,sgn*19.001,-.82),(105.84,.009,1.414),fr4,.003)
        cube(p,'Board reference',(-38.,11.27*sgn,.006),(67.51,.135,.013),inkjet)
        cube(p,'Board index',(-71.73,10.17*sgn,.006),(.149,2.33,.013),inkjet)
        for j in range(17):
            x=-8.06-3.951*j;y=17.63*sgn if sgn<0 else 12.25
            if -37.1<x<-30.43 and sgn<0:continue
            via(p,x,y,.005,finish)
        for j in range(15):
            y=sgn*(.75+j*.466)
            x=-5.-j*.46
            track(p,[(-2.,y),(x,y),(x-2.66,y+sgn*2.66),(-42.,y+sgn*2.66)],.003,trace,.142)
        for j in range(4):
            x=-73.64
            disc(p,'Probe pad',x,sgn*(12.+j*1.59),.015,.59,.026,plated)
        stamp(p,'TP'+str(3 if sgn>0 else 7),(-76.,sgn*14.81,.019),1.031,inkjet,'top')
    stamp(p,'M.2     /     2280',(-45.,5.81,.027),2.902,inkjet)
    stamp(p,'SSD    VERIFY     REV.  B',(-45.,1.63,.027),1.684,inkjet)
    stamp(p,'J1',(-6.16,12.81,.024),1.642,inkjet)
    stamp(p,'1',(-3.85,11.85,.019),1.441,inkjet)
    stamp(p,'75',(-3.79,-12.28,.019),1.369,inkjet)
    stamp(p,'GND   TRIG   CLK   DAT',(-50.,12.965,.023),1.151,inkjet)
    stamp(p,'PROBE   B',(-65.,15.97,.018),1.936,inkjet)
    stamp(p,'J5',(-40.49,16.81,.018),1.267,inkjet)
    stamp(p,'C12       R16        D2',(-20.76,-16.11,.021),1.4,inkjet)
    stamp(p,'U3',(-38.,-14.39,.019),1.37,inkjet)
    for x in (5.9,7.6):
        for i in range(6):
            y=-8.625+i*3.18
            cube(p,'Castellated tin lead',(x+(.643 if x>7 else -.745),y,.463),(.357,1.414,.878),tin,.072)
    for j in range(12):
        x=-56.73+2.54*(j%6);y=15.3+2.54*(j//6)
        cube(p,'Contact cavity',(x,y,2.548),(1.787,1.735,.027),shade,.012)
        cube(p,'Contact void',(x,y,2.566),(1.304,1.314,.024),et,.008)
        for i in (-1,1):
            cube(p,'Leaf socket contact',(x+i*.626,y,2.581),(.19,.902,.017),finish,.006)
    for j in range(7):
        for k in (-1.,1.):
            cube(p,'QFN solder joint',(-36.037+(2.458+k*2.49),-16.688+j*.529,.049),(.27,.24,.096),tin,.037)
    disc(p,'IC dot',-35.4,-13.21,.94,.214,.025,glass)
    stamp(p,'7M4',(-33.58,-15.01,.944),1.357,glass)
    for j in range(8):
        x=9.61+j*1.23
        for side in (-1.,1.):
            y=side*3.74
            cube(p,'Output connector lead',(x,y,3.211),(.419,1.35,.017),steel,.008)
    cube(p,'Flat cable latch',(14.,0.,3.201),(9.08,4.37,.054),sleeve,.024)
    stamp(p,'TEST', (14.,0.,3.231),1.558,inkjet)
def module():
    g=C['thickness']*.5;p='card'
    for sgn in (-1.,1.):
        cube(p,'Glass fibre side',(-41.,sgn*(C['width']*.5+.001),0.),(77.87,.006,C['thickness']-.14),fr4,.002)
        for i in range(12):
            x=-8.-i*5.38;y=sgn*9.967
            via(p,x,y,g,finish)
        for j in range(5):
            y=sgn*(7.374+.358*j);x=-53.6-j*.465
            track(p,[(-20.41,y),(-23.-j*.36,y),(-23.65-j*.36,y+sgn*.65),(x,y+sgn*.65),(x-1.14,y-sgn*.49),(-65.,y-sgn*.49)],g+.003,feed,.159)
        for i in range(7):
            y=sgn*(.591+.435*i)
            track(p,[(-4.021,y),(-4.853,y),(-5.456,y+.603*sgn),(-6.11,y+.603*sgn)],g+.003,feed,.125)
        stamp(p,'U'+str(1 if sgn>0 else 4),(-22.523,sgn*8.39,g+.029),1.301,inkjet)
        for j in range(3):
            x=-76.95
            disc(p,'Factory pad',x,sgn*(5.9+j*1.781),g+.013,.598,.023,plated)
    # Plated half-annulus at the rear cut. No cap across the pilot hole.
    for sign in (-1,1):
        v=[];f=[]
        for i in range(33):
            a=pi*(i/32.-.5)
            v.extend([(-80.+r*cos(a),r*sin(a),sign*(g+.004))for r in (C['rear_r']+.003,3.037)])
            if i:
                j=2*i;f.append((j-2,j-1,j+1,j)if sign>0 else(j,j+1,j-1,j-2))
        link(mesh('Half-round ground contact',v,f,plated),p,I)
    stamp(p,'M  KEY',(-9.1,-8.48,g+.014),1.474,inkjet)
    stamp(p,'80',(-74.99,1.513,g+.016),1.774,inkjet)
    for j,(x,sx,sy,h)in enumerate([(-13.34,14.8,13.4,.901),(-33.4,18.6,14.08,1.214),(-53.91,18.6,14.08,1.214)]):
        y=sy*.5;z=g+h
        disc(p,'Identification dimple',x-sx*.5+1.03,y-1.,z+.007,.386,.019,glass)
        disc(p,'Laser dot',x-sx*.5+1.03,y-1.,z+.019,.299,.014,bga)
        if j<2:
            for off,name,size in [(2.769,'PS  4208'if not j else'3D  NAND',1.91),(.333,' 61 B  22'if not j else'K9  3AT1  512G',1.296),(-1.635,'R83T   K1'if not j else'2126    AH',1.037)]:
                stamp(p,name,(x,off,z+.011),size,glass)
        else:
            white=paint('Serial label',(.724,.732,.72),.522,.034,31,depth=.0025)
            cube(p,'Laser label',(x,0.,z+.011),(17.668,12.942,.029),white,.014)
            cube(p,'Label identifier',(x-6.95,3.864,z+.03),(1.312,2.337,.011),accent)
            stamp(p,'NVMe  2280',(x+.946,3.79,z+.043),2.157,et)
            stamp(p,'PS    04    /    3.3 V',(x+.01,1.36,z+.039),1.243,et)
            # Printed unit identifier. Stripes are a texture, not decoding evidence.
            rng=np.random.default_rng(1567)
            for u in range(53):
                w=float(rng.choice([.085,.118,.174,.208]))
                cube(p,'Label bar',(x-7.613+u*.291,-1.391,z+.032),(w,2.947,.017),et)
            stamp(p,'SN    11  04  026  082',(x,-4.381,z+.044),1.236,et)
    stamp(p,'PWR  23',(-68.93,-1.989,g+.805),1.302,glass)
    for j in range(2):
        for i in range(4):disc(p,'Test land',-58.45+i*1.849,(-8.94 if j else 8.97),g+.019,.411,.02,plated)
    for j in range(6):
        cube(p,'Chip terminal',(-9.52+(j-2.5)*.73,9.198,g+.351),(.334,.163,.618),tin,.043)
        cube(p,'Regulator terminal',(-18.33+(j-2.5)*.697,-9.243,g+.374),(.288,.179,.701),tin,.036)
def clamp():
    p='stylus';h=C['hr'];x=C['back'];y=C['offset_y']
    disc(p,'Nose ring',0.,0.,h-5.886,1.579,.566,anode,1.166,w=.091)
    disc(p,'Lock nut',0.,0.,h-4.341,2.154,.063,steel,n=6,w=.022)
    sockethead(p,0.,0.,h-4.311,2.216,.62)
    for i in (0,1):
        p='holder%d'%i;sgn=1.-2*i
        for xx in (-16.,16.):
            disc(p,'Clamp nut',xx,1.991*sgn,5.567,.926,.033,steel,w=.012)
            sockethead(p,xx,1.991*sgn,5.589,.812,xx)
            for j in (-1.,1.):
                cube(p,'Parting relief',(xx+j*1.361,sgn*3.112,3.631),(.233,.02,2.909),anode,.008)
        stamp(p,'L'+str(i+1),(-9.46,1.922*sgn,5.584),1.604,inkjet)
        for xx in (7.,8.1,9.2):cube(p,'Inlay',(xx,2.*sgn,5.581),(.438,1.434,.016),anode)
    p='retainer';disc(p,'Lever pin',0.,0.,5.042,.991,.057,steel,w=.022)
    sockethead(p,0.,0.,5.072,.849,.659)
    disc(p,'Cap centre',3.8,0.,6.666,.383,.011,lever,n=18)
    cube(p,'Lock indicator',(2.116,0.,5.019),(1.245,.346,.014),post)
    x=-80.055;y=C['offset']
    disc('fixture','Boss pad',x,y,.017,3.416,.023,plated,ri=2.665,n=48)
    for i in (0,1):
        for r in range(3):
            a=math.radians(C['open']-C['swing']*i)+r*.058
            cube('fixture','Cam index',(x+7.*cos(a),y+7.*sin(a),.008),(1.62,.199,.014),inkjet if i else post,0.,(0.,0.,a))
    stamp('fixture','80',(-85.,-6.61,.014),1.672,inkjet,'top')
    stamp('fixture','OPEN',(-84.2,8.3,.014),1.344,inkjet)
    for u in range(24):
        a=math.radians(C['open']-5.-u*4.21)
        cube('fixture','Cam arc',(x+6.991*cos(a),y+6.991*sin(a),.009),(.112,.607,.011),inkjet,0.,(0.,0.,a))
def guide():
    p='fixture'
    for n in range(1,76):
        if n in range(59,67)or n==C['missing']:continue
        y=.25*(38-n);v=1 if n%2 else -1
        x=3.743 if v==1 else -4.49
        cube(p,'Contact land',(x,y,.016),(1.076,.334,.031),finish,.013)
        cube(p,'Solder meniscus',(x,y,.085),(.79,.309,.159),tin,.069)
        cube(p,'Socket foot',(x-.20*v,y,.175),(.89,.236,.114),steel,.039)
        cube(p,'Folded contact return',(x-.429*v,y,.319),(.125,.229,.351),tin,.034)
        # The collision proxy is an independent capsule in each spring. Its visible leaf follows its solved deflection.
        start=(-1.59,y,3.778)if v==1 else(-3.098,y,2.346)
        name='blade%02d'%n
        o=curve(R,'Bent contact',[start,(start[0]+.38,y,start[2]-.196*v),(start[0]+.58,y,start[2]-.27*v)],.084,crown)
        blades.append((o.data.splines[0].bezier_points,name,start,v))
        if v==1:
            cube(p,'Housing slot',(1.678,y,4.162), (2.309,.319,.016),et,.008)
            cube(p,'Spring visible through port',(1.91,y,4.171), (1.582,.189,.019),finish,.008)
    for y in (-10.385,10.385):
        cube(p,'Moulded end slot',(1.377,y,4.16),(2.89,.666,.016),wire,.007)
        cube(p,'Stamping',(1.569,y,4.17),(1.93,.425,.014),steel,.005)
    stamp(p,'M',(-.76,-6.125,4.179),.827,natural)
    stamp(p,'2280',(-.879,3.374,4.178),1.078,glass,'top')
def update(req):
    Q=R.inverted()
    for path,name,start,v in blades:
        end=(Q@Matrix(req['transforms'][name])).translation
        a=Vector(start)
        b=a.lerp(end,.512)
        b.z+=.042*v
        for r,u in zip(path,(a,b,end)):
            r.co=u
            r.handle_left_type='AUTO';r.handle_right_type='AUTO'
def bench():
    nt=lining.node_tree;col=nt.nodes['Principled BSDF'].inputs['Base Color']
    p=nt.nodes.new('ShaderNodeTexNoise');p.inputs['Scale'].default_value=.106
    p.inputs['Detail'].default_value=7.;p.inputs['Roughness'].default_value=.815
    nt.links.new(nt.nodes.new('ShaderNodeTexCoord').outputs['Object'],p.inputs['Vector'])
    mix=nt.nodes.new('ShaderNodeMixRGB');mix.blend_type='MULTIPLY';mix.inputs[0].default_value=.466
    mix.inputs[1].default_value=col.default_value
    nt.links.new(p.outputs['Fac'],mix.inputs[2]);nt.links.new(mix.outputs[0],col)
    box(I,'Grounded bench mat',(404.,0.,1.),(584.,877.,2.),lining,.92)
    faint=plain('Mat model lines',(.102,.144,.158),.757,.047)
    mark=plain('Mat stencil',(.477,.548,.556),.608,.054)
    for side in (-1,1):
        for i in range(3):
            y=side*(177.+i*4.24)
            box(I,'Bench datum',(380.,y,2.013),(389.,.38,.019),faint)
        for i in range(6):
            x=213.+65.*i
            box(I,'Alignment tick',(x,side*181.241,2.024),(.63,13.53,.015),mark)
        for j in range(14):
            box(I,'ESD margin',(173.+j*29.,side*126.,2.01),(.518,3.01,.016),faint)
            box(I,'ESD margin',(173.+j*29.,side*126.,2.01),(3.01,.518,.016),faint)
    for i in range(81):
        length=5.35 if not i%10 else 3.27 if not i%5 else 1.672
        box(I,'2.5 mm rule',(205.+length*.5,100.-2.5*i,2.013),(length,.231,.015),mark)
        if not i%10:tag(I,str(int(i*2.5)),(199.,100.-2.5*i,2.017),3.651,mark,'top')
    tag(I,'E S D    /    A S S E M B L Y',(507.,-60.,2.029),4.433,mark,'top')
    tag(I,'E P A    0 7',(497.,-44.,2.029),4.009,mark,'top')
    for x,y in ((156.,409.),(659.,-405.),(659.,409.)):
        cylinder(I,'Grounding stud',(x,y,2.153),5.418,.309,steel,w=.119,k=48)
        cylinder(I,'Grounding face',(x,y,2.284),3.492,.191,trim,w=.075,k=48)
        cylinder(I,'Socket',(x,y,2.445),2.022,.172,wire,w=.061,k=48)
    light('Left strip',(291.,121.,173.),cfg['C'],54200,43,206,(1.,.91,.842))
    light('Front fill',(113.,-65.,148.),cfg['C'],64700,129,224,(.96,.962,.95))
