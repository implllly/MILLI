"""Industrial transfer-to-gauge workcell. Machined top, reamed bore lands, four raised grip zones and spring stylus.
Names use the exact simulated bodies. Millimetres throughout, all observations through the three stock cameras.
"""
import math
import numpy as np
def create(G):
    globals().update({k:v for k,v in G.items()if not k.startswith('_')and k not in globals()})
    global C,steel,blackened,gray,al,ream,breaks,dark,front,green,oil,clear,creme,stock,bed,rubber,letter,engrave,coat,dull,red,sapphire,bronz,accent,peen,white,frost
    C=cfg['part']
    steel=turned('Bright ground Cr steel',(.377,.411,.445),.196,.945,5.4)
    blackened=paint('Phosphate hard steel',(.053,.065,.073),.348,.71,21,(.164,.382,.56),.009,True)
    stock=paint('Face milled aluminium',(.546,.558,.576),.324,.935,21,(.09,.371,.391),.0043,True)
    al=paint('Anodized natural alloy',(.41,.44,.459),.312,.873,21,(.04,1.,.16),.0138,True)
    ream=paint('Bore walls',(.354,.365,.382),.276,.927,14,(.84,.82,.077),.0074)
    breaks=paint('New chamfer',(.592,.618,.63),.157,.959,11,depth=.0026)
    dark=plain('Socket shadow',(.006,.007,.008),.712,.114)
    front=paint('Oiled iron',(.119,.144,.157),.362,.724,21,(.48,.12,.296),.0137,True)
    gray=paint('Stone gray',(.306,.339,.335),.504,.075,8,depth=.041,wear=True)
    green=paint('Worn sea green lacquer',(.029,.127,.119),.319,.379,11,depth=.028,wear=True)
    creme=paint('Warm enamel',(.533,.527,.479),.452,.24,14,depth=.017)
    white=paint('Fixture polymer',(.578,.581,.539),.369,.057,15,depth=.006)
    bed=paint('Ground machine vice',(.276,.29,.319),.323,.896,18,(.032,.755,.038),.012,True)
    oil=paint('T-slot bottom',(.026,.031,.032),.446,.352,11,depth=.029)
    rubber=paint('Conductive neoprene',(.05,.058,.062),.638,.033,24,depth=.017)
    letter=plain('Pale legend',(.847,.81,.708),.421,.12)
    engrave=plain('Laser oxidation',(.038,.039,.042),.523,.265)
    coat=paint('Hard black nickel',(.021,.024,.03),.259,.717,12,(.056,.83,.27),.003,True)
    dull=paint('Soft jaw anodizing',(.132,.157,.162),.339,.796,19,(.072,1.,.21),.008,True)
    red=plain('Index enamel',(.528,.022,.016),.307,.068)
    bronz=turned('Leaded bronze',(.536,.314,.117),.279,.873,9.)
    accent=paint('Oxide orange',(.694,.163,.027),.397,.08,17,depth=.009)
    peen=paint('Nitrided pedestal',(.118,.155,.172),.301,.818,21,(.052,.51,.162),.0076,True)
    clear=plain('Braided air line',(.005,.076,.207),.265,.16)
    frost=plain('White polyamide',(.416,.481,.463),.537,.033)
    sapphire=plain('Ruby stylus',(.469,.002,.035),.118,.032)
    bs=sapphire.node_tree.nodes['Principled BSDF'];bs.inputs['IOR'].default_value=1.764
    bs.inputs['Transmission Weight'].default_value=.64;bs.inputs['Coat Weight'].default_value=.4
    millgrain(stock);machine();stockpiece();fixture();tooling();wall();hardware()
def lighting():
    for ob in b.data.lights:ob.energy*={'Window':.312,'Bench':.48,'Panel':.45,'Wall':.28}.get(ob.name,.57)
    s.world.node_tree.nodes.get('Background').inputs['Strength'].default_value=.312
    s.view_settings.exposure=.54
    light('Ceiling',(322.,-132.,438.),cfg['C'],414000.,384.,171.,(.911,.954,1.))
    light('North strip',(525.,331.,226.),cfg['C'],169000.,40.,401.,(1.,.925,.808))
    light('Back strip',(594.,-149.,134.),cfg['C'],113000.,29.,266.,(.849,.914,1.))
    light('Diffuse reflection',(170.,145.,187.),cfg['C'],111000.,104.,237.,(.879,.948,1.))
    light('Spindle reflection',(275.,-298.,207.),cfg['C'],221000.,75.,294.,(.917,.943,1.))
    light('Concealed work lamp',(199.,8.,224.),(379.,0.,143.),88000.,366.,41.,(1.,.947,.864))
def update(x):return
def millgrain(mat):
    # Arcuate face-mill passes and wide, subtle scallops in roughness, fixed in stock coordinates.
    nt=mat.node_tree;bs=nt.nodes['Principled BSDF']
    def op(key,a,c):
        u=nt.nodes.new('ShaderNodeMath');u.operation=key
        for i,v in enumerate((a,c)):
            if isinstance(v,(int,float)):u.inputs[i].default_value=v
            else:nt.links.new(v,u.inputs[i])
        return u.outputs[0]
    g=nt.nodes.new('ShaderNodeSeparateXYZ')
    nt.links.new(nt.nodes.new('ShaderNodeTexCoord').outputs['Object'],g.inputs[0])
    x,y=g.outputs[0],g.outputs[1]
    phase=op('ADD',x,op('MULTIPLY',.0159,op('MULTIPLY',y,y)))
    v=op('MULTIPLY',op('SINE',op('MULTIPLY',phase,7.32),0.),.029)
    scalar=op('ADD',op('MULTIPLY',op('SINE',op('MULTIPLY',phase,22.1),0.),.032),v)
    q=op('ADD',scalar,bs.inputs['Roughness'].links[0].from_socket)
    nt.links.new(q,bs.inputs['Roughness'])
    if 'Anisotropic IOR Level'in bs.inputs:bs.inputs['Anisotropic IOR Level'].default_value=.372
def stockpiece():
    g=Group('bridge_plate');a=cfg['outer'];z=C['thick']*.5
    o=mesh('Milled gauge bridge',a['v'],a['f'],stock)
    names=('milled','back','outside','break','bevel','ream')
    for m in (al,al,breaks,breaks,ream):o.data.materials.append(m)
    assert len(o.data.polygons)==len(a['classes'])
    for face,category in zip(o.data.polygons,a['classes']):
        face.material_index=names.index(category)
    g.bring(o)
    # Engraved stock ID and direction witness. The back has a separate visible marking for flipped controls.
    mark(g,'D2   /   064',.35,2.34,z+.012,3.29,engrave,True)
    mark(g,'A L   6 0 6 1',.23,-1.60,z+.012,2.20,engrave)
    g.part('Fine underline',(.0,.199,z+.006),(15.1,.152,.006),engrave)
    for x in (-1.,1.):
        g.disc('Witness dimple',(x*13.,.0,z+.007),.67,.008,ream,0,n=32)
        g.disc('Dimple shadow',(x*13.,.0,z+.013),.312,.007,dark,0,n=24)
    for y in (-.3,.3):
        g.part('Arrow',(-10.,y,z+.011),(1.05,.224,.005),engrave,r=(0.,0.,y*1.92))
    g.part('Arrow stem',(-9.174,.0,z+.009),(2.32,.194,.006),engrave)
    g.mark('BACK',(.0,.0,-z-.006),3.71,engrave,(pi,0.,0.),True)
    for j,(x,y)in enumerate(cfg['rings']):
        # Fine oil streaks and reamer burnishing on the flat. Keep the bores open.
        m=ream
        for k in range(2):
            r=C['bore']*.5+C['edge']+.147+k*.072
            g.disc('Facing witness',(x,y,z+.002),r,.004,m,0.,r-.022,n=164)
def mark(g,text,x,y,z,size,m=None,bold=False,a=0.):
    g.mark(text,(x,y,z),size,m or letter,(0.,0.,math.pi+a),bold)
def screw(g,x,y,z,r,alpha=0.,blued=True):
    k=coat if blued else steel
    g.disc('Spot face',(x,y,z+.008),r*1.18,.018,dark,.006,n=52)
    g.disc('Rim',(x,y,z+.023),r*1.146,.021,ream,.006,r*1.045,n=52)
    g.disc('Captive fastener',(x,y,z+.031),r,.053,k,.022,n=56)
    g.disc('Lead',(x,y,z+.064),r*.563,.014,dull,.002,n=6,r=(0,0,alpha))
    g.disc('Hex drive',(x,y,z+.073),r*.492,.012,dark,.002,n=6,r=(0,0,alpha))
def prop(g,label,x,y,z,w,h,sz,text,base=None):
    g.part(label,(x,y,z+.088),(w,h,.179),base or coat,.084)
    mark(g,text,x,y,z+.192,sz,letter,True)
def physical(item,m,edge):
    t=item['kind'];h=item['half'];P=Matrix(item['coord']);n=item['n'];parent=item['part']
    if t=='mesh':
        o=mesh(n,item['v'],item['f'],m)
        if edge:bevel(o,edge,3)
    elif t=='box':o=block(n,h,m,edge)
    elif t=='sphere':
        sphere(Group(parent),P.translation,h[0],m,n=52,l=28)
        return
    elif t=='cylinder':o=wheel(n,h[0],h[1],m,edge,n=96)
    else:raise ValueError(t)
    link(o,parent,P)
def machine():
    # The workplate rests on a cast base. Five extruded T slots, with raised lips and machined side closures.
    top=-27.7;g=Group('inspection');s0=C['Z']
    g.part('Lower elastomer',(15.,0.,-s0+2.6),(374.,239.,4.98),rubber,1.72)
    g.part('Lower casting',(15.,0.,(-s0+3.-50.)*.5),(371.,235.,s0-52.),green,4.8)
    g.part('Striker lip',(15.,0.,-50.46),(369.,237.,2.6),front,.76)
    g.part('Extrusion body',(15.,0.,-45.2),(370.,248.,9.),al,1.22)
    offsets=np.arange(-2,3)*46.
    for o in offsets:g.part('Slot bottom',(15.,o,-40.54),(369.97,18.6,.31),oil,.13)
    for k,(a,b0)in enumerate(zip([-124.,*offsets],[*offsets,124.])):
        l=0. if not k else 1.;r=0. if k==5 else 1.
        for u,lo,hi,name,m in ((8.38,-40.7,-33.15,'Table tenon',front),(4.97,-33.15,top,'Ground table top',bed)):
            off=.5*(a+b0+(l-r)*u)
            tap=k in (1,4)and hi==top
            part=g.part(name,(15.,off,.5*(lo+hi)),(370.,b0-a-(l+r)*u,hi-lo),m,0. if tap else .327)
            if tap:
                for i in range(7):
                    cutter=wheel('Spot drill',3.725,4.5,dark,0,n=64)
                    cutter.location=(-135.+42.*i,math.copysign(68.,off)-off,0.)
                    cut(part,cutter)
                bevel(part,.167,3)
    for x in (-157.,187.):
        for y in (-108.,-68.,-23.,23.,68.,108.):
            screw(g,x,y,top,4.13,.049*y)
        for y in (-36.,36.):g.disc('Cap bore',(x,y,top+.01),3.2,.023,oil,.007)
    for i in range(7):
        x=-120.+42.*i
        for y in (-68.,68.):
            threaded(g,x,y,top)
    prop(g,'Cast name',(28.),108.,top,103.,16.,5.4,'J I G    /    2 8 6   -   D',green)
    for x in (-19.,75.):screw(g,x,108.,top+.193,1.055,x,False)
    # End coverage is decorative. This is outside the pick and the insertion path.
    for x in (-169.95,199.95):
        sgn=1 if x>0 else -1
        for y in offsets:
            for off in (-11.,11.):
                Group('inspection',(x,y+off,-44.),(0.,sgn*pi/2.,0.)).disc('Lubrication port',(0.,0.,.02),1.56,.13,oil,.02)
    g.part('Rule bed',(-88.,107.8,top+.13),(109.,12.,.31),al,.11)
    for i in range(101):
        x=-38.-i
        k=5.1 if i%10==0 else 3.5 if i%5==0 else 1.88
        g.part('Photo etched graduation',(x,113.4-k*.5,top+.303),(.117 if k>3. else .082,k,.012),dark)
        if i%10==0:mark(g,str(i),x,105.,top+.313,2.72,engrave,True)
    lab=Group(None)
    lab.part('Bench',(415.,.0,-18.),(794.,1337.,35.),gray,2.04)
    lab.part('Liner',(408.,4.,-.18),(692.,1222.,.45),rubber,.13)
def fixture():
    # Retain the orientation and the convex envelope of both locating pins directly from the engine.
    for q in cfg['solid']:
        n=q['n']
        if q['part']not in ('nest','feeder'):continue
        if n.startswith('locator'):physical(q,steel,0.)
        elif n.startswith('rest'):physical(q,steel,.045)
        elif n.startswith('fixture_bolt'):physical(q,blackened,.283)
        elif n=='surface':physical(q,al,.62)
        elif n=='clamp_block':physical(q,peen,.527)
        elif n=='carrier':physical(q,green,1.11)
        elif n.startswith('nest_'):physical(q,blackened,.45)
        elif n.startswith('tray_stop'):physical(q,bronz,.095)
        else:raise KeyError(n)
    g=Group('nest');z=-C['standoff']
    g.part('Pedestal sole',(0.,0.,-26.575),(114.,81.,2.25),blackened,.46)
    for i,x in enumerate((-32.,32.)):
        if i==1 and C['profile']=='missing':
            g.disc('Vacant dowel seat',(x,.0,z+.004),5.36,.014,dark,.002)
            continue
        g.disc('Press fit shadow',(x,.0,z+.009),5.78,.022,dark,.006,ri=4.995,n=102)
        g.disc('Seat bevel',(x,.0,z+.031),5.692,.026,steel,.004,ri=5.381,n=102)
        high=C['primary'if i==0 else 'secondary']+z
        g.disc('Turned face',(x,.0,high+.001),3.275,.0021,steel,0,n=112)
        g.disc('Center drill',(x,.0,high+.003),.59,.004,ream,0,n=80)
        g.disc('Deep center',(x,.0,high+.006),.247,.004,engrave,0,n=64)
        mark(g,'B'if not i else 'C',x,20.5,z+.005,4.74,engrave,True)
        mark(g,'P R I M A R Y'if not i else 'S E C O N D',x,15.27,z+.005,2.16,engrave)
    for j,(x,y)in enumerate(C['stations']):
        g.disc('Button seat',(x,y,z+.003),2.76,.015,engrave,0.,0. if C['omitted']==j else 2.217,n=56)
        if C['omitted']!=j:g.disc('Recess ring',(x,y,z+.027),2.65,.025,bronz,.006,ri=2.23,n=48)
        mark(g,str(j+1),x+math.copysign(5.23,x),y,z+.014,3.5,engrave,True)
    for x in (-49.,49.):
        for y in (-31.,31.):
            if y>0:screw(g,x,y,3.65,2.473,x)
            else:screw(g,x,y,z,4.13,x)
    prop(g,'Inspection plate ID',.0,31.3,z+.01,58.,9.,3.17,'D 2    /   6 4 . 0 0 0',peen)
    h=4.6+12.1*.5
    for x in (-22.,22.):screw(g,x,-35.,h,3.,.13*x,False)
    mark(g,'G O  /  1 0',0.,-35.,h+.014,2.96,letter)
    f=Group('feeder')
    f.part('Painted riser',(0.,0.,-32.85),(104.,65.,7.7),front,.88)
    for j in (-1.,1.):
        x=49.5*j
        for y in (-27.,27.):screw(f,x,y,-4.,3.56,x+y)
        screw(f,x,0.,5.28,2.08,.117*x,False)
        for y in (-19.15,19.15):
            for dx in (-4.2,4.2):screw(f,32.*j+dx,y,6.34,1.52,x+y,False)
        for y in (-8.,8.):f.disc('Button base',(42.*j,y,-3.64),2.42,.827,steel,.093)
    for x in (-19.,19.):
        f.part('Machined recess',(x,0.,-3.991),(12.1,25.15,.02),front,.008)
    prop(f,'Magazine',.0,26.5,-4.,62.,9.,3.,'D 2     /    F E E D    1',blackened)
    for x in (-37.5,37.5):
        f.disc('Status lamp bezel',(x,26.5,-3.945),2.2,.145,steel,.056)
        f.disc('Amber window',(x,26.5,-3.825),1.64,.139,accent,.043)
def tooling():
    for q in cfg['solid']:
        n=q['n'];key=q['part']
        if key not in ('point0','point1','shoe0','shoe1','stylus'):continue
        if n.endswith('face'):physical(q,rubber,.168)
        elif n.endswith('back'):physical(q,dull,.254)
        elif n.endswith('core'):physical(q,coat,.063)
        elif n.endswith('stem'):physical(q,steel if n=='pin_stem'else blackened,.032 if n=='pin_stem'else .23)
        elif n=='pin_ring':physical(q,bronz,.094)
        elif n=='ruby':physical(q,sapphire,.0)
        elif n.endswith('stock'):physical(q,al,.297)
        elif n.endswith('sleeve'):physical(q,coat,.123)
        else:physical(q,blackened,.173)
    for i in range(2):
        x=C['lsign']*(1-2*i)
        # Socket screws and streaking on the accessible outer walls of the toe blocks.
        g=Group('shoe'+str(i),(0.,x*3.155,1.67),(-x*pi/2,0.,0.))
        for j in (-1.,1.):screw(g,j*7.4,-.04,.0,1.72,j+.316*i)
        mark(g,'G 0 4  -  '+('L'if i else 'R'),0.,.34,.01,1.65,letter,True)
        w=Group('shoe'+str(i))
        for a in (-1.,1.):
            for z in (-.53,.0,.53):
                w.part('Heel texture',(a*7.38,-x*.314,2.31+z),(4.3,.002,.064),oil,.0)
    h=Group('point1',(0.,C['right_gap']*.5,0.))
    for z,r,t,m in ((40.5,5.527,2.5,blackened),(36.8,5.39,.366,bronz),(35.69,5.375,.239,coat),
                     (28.01,5.414,2.493,blackened),(26.21,5.408,.331,red),(23.1,4.516,.965,steel)):
        h.disc('Linear head collar',(.0,.0,z),r,t,m,.048,n=84)
    for i in range(48):
        a=math.tau*i/48.
        h.part('Diamond grip',(5.436*cos(a),5.436*sin(a),28.1),(.173,.118,2.16),front,.021,r=(0.,0.,a))
    for i in range(6):
        r=1.853;y=16.67+i*.5
        Group('stylus').disc('Plunger graduation',(.0,.0,y),r,.092 if i%5 else .169,engrave,.004,n=56)
    Group('stylus').disc('Stylus ferrule',(.0,.0,4.28),.88,.924,bronz,.057)
def wall():
    # The workbench is backed by the inside of a compact gauging enclosure, with an air-preparation manifold.
    b0=Group(None,(742.,7.,202.),(pi/2.,0.,-pi/2.))
    b0.part('Painted rear guard',(0.,35.,-13.),(1423.,684.,24.),creme,4.)
    b0.part('Drain shield',(5.,-154.,1.2),(1218.,142.,4.7),gray,2.01)
    b0.part('Swarf guard rim',(5.,-82.,6.2),(1202.,6.2,12.),green,1.37)
    for x in (-333.,334.):
        b0.part('Guard post',(x,-17.,6.),(42.,539.,17.),al,1.09)
        b0.part('Guard post recess',(x,-17.,14.54),(7.46,518.,.18),oil,.071)
    for x in np.arange(-275.,312.,86.):
        for y in (-101.,-144.):screw(b0,x,y,3.55,3.7,x*.63,False)
    b0.part('Ejector mounting',(26.,-17.,4.),(319.,64.,13.),front,3.23)
    for i in range(4):
        x=-63.+i*39.7;y=-13.
        b0.part('Air valve',(x,y,21.),(36.,51.,24.),al,1.52)
        b0.part('Manual override',(x,y+12.,34.1),(23.,14.8,4.),blackened,.45)
        b0.disc('Indicator',(x,y+12.,36.),3.2,1.04,accent,.21)
        b0.disc('Swivel fitting',(x,y-11.,38.),8.44,13.1,front,.51,n=6)
        b0.disc('Collet',(x,y-11.,45.45),7.3,3.88,clear,.517)
        b0.bead('Hose',[(x,y-11.,45.),(x,y-11.,61.),(x+9.,y-18.,81.),(x+58.,y-38.-i*8.,96.+i*8.),
            (x+181.,y-57.-i*10.,78.),(272.,-74.-i*11.,27.)],3.957,clear if i%2 else rubber)
    b0.part('Machine plate',(-211.,-14.,2.),(123.,55.,5.),green,2.88)
    b0.mark('D A T U M',(-211.,-8.,4.6),12.,letter)
    b0.mark('INSPECTION    04',(-211.,-25.,4.6),6.46,letter)
    for x in (-265.,-157.):screw(b0,x,-14.,4.53,2.32,x)
def threaded(g,x,y,z):
    # Inactive table accessory sockets. The arm never uses them as locating features.
    D=Group(g.parent,(x,y,z))
    D.disc('Tap bottom',(0.,0.,-5.30),3.722,.112,oil,.015,n=60)
    lathe(D,'Chamfered spot drill',[(3.744,-.128),(3.673,-.183),(3.112,-.735),(3.178,-.804),
        (3.706,-.45),(3.74,-.304)],steel,84)
    n=48;vs=[];fs=[]
    for j in range(53):
        h=.415+j*.093
        for k in range(n):
            theta=math.tau*k/n
            f=(h+k/n)%1.
            r=3.536-.571*np.clip(1.238-2.58*abs(f-.5),0.,1.)
            if h<.77:r=max(r,3.886-h)
            vs.append((r*cos(theta),r*sin(theta),-h))
    for j in range(52):
        for k in range(n):
            a=n*j+k;t=j*n+(k+1)%n
            fs.append((a,t,t+n,a+n))
    D.bring(mesh('Internal thread insert',vs,fs,front))
def hardware():
    wall0=Group(None,(742.,7.,202.),(pi/2.,0.,-pi/2.))
    wall0.part('Tube bulkhead',(272.,-92.,5.),(32.,76.,17.),front,2.)
    for i in range(4):
        x=272.;y=-74.-i*11.
        wall0.disc('Bulkhead cap',(x,y,20.),5.63,14.5,steel,.56,n=6)
        wall0.disc('Hose outlet',(x,y,28.5),5.43,4.6,blackened,.41,n=48)
        wall0.disc('Hose lead',(x,y,31.2),4.39,1.22,bronz,.088)
    for y in (-122.,-60.):screw(wall0,272.,y,13.5,2.11,y,False)
    for j in (-1.,1.):
        for k in (-1.,1.):screw(wall0,26.+146.*j,-17.+24.*k,10.54,3.35,j+.765*k,False)
    for i in range(4):
        x=-63.+i*39.7;y=-13.
        wall0.part('Channel number',(x,y,34.),(22.,8.25,1.75),white,.193)
        wall0.mark('Y'+str(i+1).zfill(2),(x,y,35.),5.95,engrave,(0.,0.,0.),True)
        for vx in (-13.13,13.13):screw(wall0,x+vx,y-19.,33.,2.04,x+vx*.313,True)
    # Recessed air pressure instrument and reference marks on the equipment panel.
    g=Group(None,(742.,7.,202.),(pi/2.,0.,-pi/2.))
    g.disc('Regulator rim',(137.,-16.,14.),26.3,16.,blackened,1.12,n=100)
    g.disc('Case edge',(137.,-16.,21.),24.9,3.6,steel,.69,ri=21.4,n=96)
    g.disc('Gauge face',(137.,-16.,22.),21.4,.42,creme,.061,n=88)
    for j in range(41):
        a=pi*1.26-j*pi*.038
        h=4.3 if j%5==0 else 2.2
        g.part('Gauge scale',(137.+(20.-h*.5)*cos(a),-16.+(20.-h*.5)*sin(a),22.27),(h,.44,.083),engrave if j<36 else red,r=(0.,0.,a))
        if j%10==0:g.mark(str(j//5),(137.+13.6*cos(a),-16.+13.6*sin(a),22.37),3.8,engrave)
    g.mark('bar',(137.,-24.,22.36),3.41,engrave)
    g.part('Needle',(140.1,-10.6,22.72),(20.,.952,.28),red,.092,r=(0.,0.,1.059))
    g.disc('Needle seat',(137.,-16.,22.91),1.77,.63,coat,.2,n=28)
    g=Group('nest')
    for j in (-1.,1.):
        for y in (-9.,9.):
            x=j*55.
            g.disc('Oil channel',(x,y,-C['standoff']+.004),1.744,.021,front,.006,n=40)
            g.disc('Oil plug',(x,y,-C['standoff']+.014),1.359,.042,steel,.013,n=32)
            g.part('Bleed screw',(x,y,-C['standoff']+.052),(2.19,.395,.027),engrave,r=(0.,0.,x+.06*y))
