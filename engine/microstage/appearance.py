"""Inverted measuring stage with an open three-place glass cassette. Only installed AC-One optics."""
import math
import numpy as np
def create(G):
    globals().update({k:v for k,v in G.items()if not k.startswith('_')and k not in globals()})
    global C,blued,chrome2,mat,ceramic,blond,stainless,lacquer,cyan,op,cover,graphite,body,blank,carbon,lettering,accent,resin,traymat,groove,shadow,softmetal
    C=cfg['part']
    blued=paint('Anodized metrology black',(.024,.028,.032),.354,.613,22,(.091,.86,.184),.0081,True)
    chrome2=turned('Polished stainless shaft',(.538,.528,.508),.207,.947,7.6)
    mat=paint('Low-reflectance gray urethane',(.162,.189,.209),.694,.01,25,depth=.023)
    ceramic=paint('Alumina strip',(.703,.675,.596),.321,.138,26,depth=.0045)
    blond=paint('Aged white enamel',(.625,.627,.589),.351,.133,21,depth=.0136)
    stainless=paint('Stainless sheet',(.412,.434,.445),.275,.852,9,(.46,.023,.471),.0127,True)
    lacquer=turned('Coated machined brass',(.189,.145,.083),.265,.873,4.4)
    cyan=paint('Petrol lacquer',(.009,.087,.125),.355,.414,15,depth=.0141)
    op=plain('Powdered optical black',(.006,.007,.009),.761,.013)
    cover=paint('Dark gray silicone',(.0375,.041,.045),.586,.012,24,depth=.0116)
    graphite=turned('Wheel anodizing',(.033,.042,.048),.351,.562,6.3)
    body=paint('Pewter housing',(.207,.231,.243),.383,.347,14,depth=.019,wear=True)
    blank=plain('Lens shade',(.008,.023,.028),.141,.46)
    carbon=plain('Blackened markings',(.009,.013,.017),.48,.114)
    lettering=plain('Pale engraving',(.75,.745,.691),.406,.063)
    accent=plain('Amber index',(.806,.179,.027),.412,.096)
    resin=paint('PEEK tip',(.394,.263,.136),.375,.023,33,depth=.006)
    traymat=paint('Molded acetyl',(.052,.119,.153),.397,.075,24,depth=.0111,wear=True)
    groove=plain('Recess shadow',(.012,.014,.017),.541,.21)
    shadow=paint('Closed-cell foam',(.066,.081,.09),.716,.04,22,depth=.013)
    softmetal=paint('Brushed alloy',(.415,.452,.479),.347,.779,16,(.098,.955,.326),.0184,True)
    bench();parts();fixture();feeder();arm();slides()
def lighting():
    for ob in b.data.lights:
        ob.energy*={'Window':.51,'Bench':.71,'Panel':.49,'Wall':.5}.get(ob.name,.74)
    s.world.node_tree.nodes.get('Background').inputs['Strength'].default_value=.196
    s.view_settings.exposure=.46
    light('Long softbox',(509.,-96.,451.),cfg['C'],446000.,406.,71.,(.87,.94,1.))
    light('Right return',(286.,274.,226.),cfg['C'],201000.,47.,222.,(1.,.94,.877))
    light('Side line',(395.,-242.,115.),cfg['C'],64000.,14.,144.,(.88,.951,1.))
def update(x):return
def mark(g,lab,x,y,z,size,m=None,bold=False,angle=0.):
    g.mark(lab,(x,y,z),size,m or lettering,(0.,0.,math.pi+angle),bold)
def bolt(g,x,y,z,r=1.84,m=None):
    m=chrome2 if m is None else m
    g.disc('Milled seat',(x,y,z+.007),r*1.207,.024,groove,.009)
    g.disc('Captive screw',(x,y,z+.09),r,.212,m,.065)
    g.disc('Hex drive',(x,y,z+.199),.56*r,.012,op,.002,n=6,r=(0.,0.,x+y))
    g.disc('Screw socket floor',(x,y,z+.208),.395*r,.011,graphite,.002,n=6,r=(0.,0.,x+y))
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
def bench():
    # An inverted metrology station and a compact diffused-light enclosure at the back of a vibration bench.
    lab=Group(None)
    lab.part('Antistatic bench mat',(407.,8.,.795),(615.,1073.,1.59),mat,.42)
    for y in (-514.,532.):
        lab.part('Mat border',(412.,y,1.588),(571.,.774,.027),body,.012)
    back=Group(None,(771.,27.,168.),(pi/2.,0.,-pi/2.))
    back.part('Instrument wall',(0.,55.,-12.),(1596.,630.,22.),blond,3.)
    back.part('Inspection hood',(0.,-63.,6.),(752.,203.,14.),body,7.)
    back.part('Suspension slots',(0.,-81.,16.),(731.,106.,7.),shadow,1.46)
    for k in range(7):
        back.part('Extrusion',(0.,-128.+k*15.1,22.),(731.,13.,6.16),softmetal,1.06)
    back.part('Guide rail',(0.,-5.,19.),(728.,11.,3.),graphite,.46)
    back.part('Controller mounting',(0.,53.,.8),(511.,87.,8.4),blond,2.6)
    back.part('Driver',(3.,57.,11.),(488.,65.,12.),softmetal,2.24)
    for x in (-224.,231.):
        for y in (37.,74.):bolt(back,x,y,17.,2.12)
    back.part('Identity legend',(-93.,57.,17.2),(198.,30.,1.24),blued,.76)
    back.mark('OPTICS      /      METROLOGY',(-93.,59.5,17.9),7.32,lettering)
    back.mark('L I G H T     C O N T R O L                0 3',(-93.,49.,17.93),3.82,lettering)
    for j in range(3):
        x=61.+j*52.
        back.disc('Encoder skirt',(x,57.,19.2),15.84,4.1,op,.652)
        back.disc('Encoder grip',(x,57.,25.72),12.35,12.,graphite,.864)
        back.disc('Encoder top',(x,57.,31.69),11.32,.85,chrome2,.214)
        a=1.22+j*.49
        back.part('Witness',(x+8.*cos(a),57.+8.*sin(a),32.138),(5.21,.88,.04),carbon,.013,r=(0.,0.,a))
        for i in range(23):
            a=i*math.tau/28.-.896
            back.part('Index',(x+18.88*cos(a),57.+18.88*sin(a),17.043),(3.4 if i%5==0 else 2.,.432,.06),carbon,.006,r=(0.,0.,a))
    g=Group('deck');h=C['Z']
    g.part('Pressed steel frame',(0.,0.,-h*.5-15.),(347.,211.,h-34.),blond,5.23)
    g.part('Gasket',(0.,0.,-39.),(347.,210.,1.47),shadow,.39)
    g.part('Overhanging cover',(0.,0.,-35.),(348.,212.,6.),blond,2.37)
    for x in (-153.,149.):
        for y in (-91.,91.):
            bolt(g,x,y,-32.,3.04,stainless)
            g.disc('Levelling foot',(x,y,-h+2.),11.,6.,cover,1.)
    for i in range(13):
        g.part('Vent',(-148.,-42.+i*6.,-31.92),(25.,2.42,.18),shadow,.079)
    g.part('Model strip',(-73.,87.8,-31.45),(111.,15.3,1.),cyan,.53)
    mark(g,'M I C R O S C O P E     /     X Y    -    0 3',-73.,88.,-30.93,3.82,lettering,True)
    for i in range(3):
        x=-8.+i*12.
        g.disc('Switch light ring',(x,88.,-31.8),2.8,.64,blued,.166)
        g.disc('Lamp',(x,88.,-31.42),2.24,.38,accent if i==0 else traymat,.119)
    g.part('Drawer pull',(49.,93.,-31.46),(44.,10.,1.07),body,.27)
    for j in range(11):g.part('Grip groove',(33.+3.*j,93.,-30.93),(.42,7.,.022),chrome2,.005)
    for j in range(2):
        t=(-91.-21.*j,-95.)
        bolt(g,t[0],t[1],-32.,2.17)
def parts():
    for el in cfg['solid']:
        t=el['part'];name=el['n'];w=.093
        if t.startswith(('edge','probe')):
            m=cover if 'rubber'in name else resin if name.endswith(('tip','ledge0','ledge1'))else softmetal if name.endswith('web')else blued
            w=.019 if 'ledge'in name else .048
        elif t=='stage':
            if name in ('xybase','slider','objective','hinge'):continue
            m=ceramic if name.startswith('land')else chrome2 if name.startswith(('datum','end'))else blued
            w=.054 if m==ceramic or m==chrome2 else .11
        elif t=='cassette':
            if name=='tray':continue
            m=ceramic if name.startswith('runner')else softmetal if name.startswith('clip')else traymat
        elif t=='finger':
            m=cover if name=='rubber'else cyan if name=='button'else stainless
        else:raise KeyError(t)
        solid(el,m,w)
def fixture():
    g=Group('stage')
    g.part('Stage carriage',(0.,0.,-24.),(172.,147.,16.),blued,3.12)
    g.part('Carriage gasket',(0.,0.,-20.),(172.46,147.11,.66),op,.2)
    g.part('Adjusting slide',(0.,0.,-14.),(155.,134.,6.),body,.79)
    for j in (1.,-1.):
        g.part('Gib strip',(j*75.,0.,-11.61),(4.53,128.,1.26),stainless,.22)
        g.part('Axial rail',(j*80.,.0,-15.42),(3.63,131.,1.32),graphite,.17)
        for y in (-61.,61.):bolt(g,75.*j,y,-10.93,1.62)
    for y in (51.,-51.):
        for x in (-73.,74.):
            bolt(g,x,y,-1.497,2.81,graphite)
    # Scale and vernier registered to the slide carrier.
    g.part('Stage scale',(-6.,47.,-1.242),(117.,12.,.54),stainless,.208)
    for i in range(-55,56):
        h=4.42 if i%10==0 else 3.51 if i%5==0 else 1.932
        g.part('One millimetre division',(-i-6.,41.6+h*.5,-.955),(.138 if i%5 else .183,h,.054),carbon,.007)
        if i%10==0:mark(g,str(i+50),-i-6.,49.02,-.939,2.88,carbon)
    g.part('X vernier',(-4.,57.43,-1.5),(51.,8.89,1.81),graphite,.3)
    for i in range(-10,11):
        h=3.05 if i%5 else 4.79
        g.part('Fine engraved tick',(-i*1.9-4.,53.43+h*.5,-.586),(.142 if i%5 else .226,h,.04),lettering if i else accent,.009)
    for x in (-26.,18.):bolt(g,x,57.2,-.59,1.28)
    g.part('Cut aluminium track',(-63.,-5.,-1.234),(9.,75.,.535),softmetal,.234)
    for i in range(65):
        l=3.77 if i%10==0 else 2.8 if i%5==0 else 1.55
        g.part('Y rule',(-59.-l/2.,i-37.,-.961),(l,.127,.022),carbon,.007)
        if i%10==0:mark(g,str(i),-64.9,i-37.,-.943,2.19,carbon,False,pi*.5)
    for x in (-52.,30.):
        for i in range(5):
            g.part('Slot in carriage',(x+2.05*i,-41.73,-1.48),(.689,6.96,.15),op,.031)
    mark(g,'76  x  26',-7.,-42.,-1.476,3.28,lettering,True)
    mark(g,'TRANSMITTED   /   0.10',-7.,-47.,-1.469,1.83,lettering)
    for x in (-31.,30.):
        bolt(g,x,-17.15,-.169,1.83,graphite)
    for x in (-24.5,12.8):
        g.part('Bright ground edge',(x,-13.851,1.578),(4.72,.28,.022),softmetal,.004)
    # Concentric objective, service sleeve and diffuser, below the glass.
    for r,a0,a1,m in [(9.78,-12.,-9.,graphite),(9.7,-9.,-8.32,stainless),(9.34,-8.32,-7.45,cyan),
        (9.25,-7.45,-6.39,graphite),(8.31,-6.39,-5.52,lacquer),(7.89,-5.52,-5.32,op),(7.38,-5.32,-5.26,blank)]:
        disk(g,'Objective casing',(0.,0.),r,a0,a1,m,.045)
    gl=plain('Circular opal field',(.738,.821,.779),.32,.04)
    bs=gl.node_tree.nodes['Principled BSDF']
    bs.inputs['Emission Color'].default_value=(.797,.91,.936,1.)
    bs.inputs['Emission Strength'].default_value=.377
    disk(g,'Diffuse field',(0.,0.),6.954,-5.29,-5.19,gl,.027)
    x,y=C['pivot']
    for r,a0,a1,m in [(3.8,-1.51,.96,blued),(3.72,4.349,5.14,graphite),(3.49,5.14,5.611,chrome2),(2.38,5.61,6.15,stainless)]:
        disk(g,'Torsion pivot',(x,y),r,a0,a1,m,.119)
    g.disc('Pivot drive',(x,y,6.14),1.47,.084,op,.034,n=6)
    h=Group('finger')
    mark(h,'OPEN',-13.,.0,4.471,2.1,carbon,True)
    for xx in (-21.,-5.,17.,37.):bolt(h,xx,0. if xx<0 else 8.62,4.456,1.03,graphite)
    x=-C['handle_rad'];z=C['handle_z']+C['handle_h']*.5
    h.disc('Push cap',(x,0.,z+.05),3.36,.117,cover,.046)
    h.disc('Cap locator',(x,0.,z+.12),2.69,.046,accent,.021,ri=1.96)
    if not C['missing']:bolt(h,C['slide_rad'],0.,4.78,1.56)
    for i in range(3):g.part('Witness arrow',(-77.97,23.+i*.88,-1.44),(5.82-1.832*i,.65,.062),accent,.018)
def feeder():
    p=Group('cassette');d=C['pitch']
    p.part('Three bay cradle',(0.,0.,-24.5),(90.,d*3.+13.,39.),traymat,2.44)
    p.part('Parting line',(0.,0.,-20.),(90.19,d*3.+13.085,.46),groove,.155)
    p.part('Top ledge',(0.,0.,-5.58),(90.14,d*3.+13.025,1.16),cyan,.332)
    for j in range(3):
        y=(j-1)*d
        p.part('Dark slide bed',(.0,y,-4.85),(73.,12.91,.313),shadow,.135)
        p.part('Contrast panel',(4.,y,-4.671),(53.1,11.55,.056),body,.027)
        for t in (-1.,1.):
            p.part('Carrier tick',(-30.,y+t*5.,-4.675),(5.37,.32,.04),lettering,.019)
            bolt(p,-38.1,y+10.26*t,C['thick']+C['upper']+1.19,1.06,graphite)
        # Numbering stays with the rack. Serial identities move with the slides.
        p.part('Index recess',(42.,y,-4.912),(5.29,13.74,.21),blued,.085)
        mark(p,str(j+1).zfill(2),42.,y,-4.77,3.98,lettering,True,angle=.5*pi)
        for fx in (-41.,41.):
            if j!=1:bolt(p,fx,y+math.copysign(23.,y),-4.96,1.68,graphite)
    for a in (-1.,1.):
        mark(p,'S L I D E    C A S S E T T E    /    0 3',0.,a*(1.5*d+3.02),-4.976,2.07,lettering)
def arm():
    for j,name in enumerate(('edge','probe')):
        u=C['right']if j else C['left']
        a=math.radians(C['rtheta']if j else C['ltheta'])
        for i in range(2):
            f=(C['rsign']if j else C['lsign'])*(1-2*i)
            g=Group(name+str(i))
            A=np.array(u)+7.55*np.array([sin(a),0.,cos(a)])
            g.part('Jaw coupler',A+[0.,1.6*f,.0],(8.55,3.67,4.88),blued,.179,r=(0.,a,0.))
            for t in (-2.27,2.27):
                mid=A+[t*cos(a),3.5*f,-t*sin(a)]
                g.disc('Machine screw',mid,1.087,.389,chrome2,.085,r=(.5*pi,0.,0.))
                g.disc('Drive',mid+[0.,.201*f,0.],.562,.023,op,.008,n=6,r=(.5*pi,0.,0.))
            if j:continue
            for x in (-5.47,5.47):
                g.disc('Blade fixing',(x,1.987*f,2.53),1.076,.136,chrome2,.041,r=(pi*.5,0.,0.))
                g.disc('Hex inset',(x,2.063*f,2.53),.551,.024,op,.006,n=6,r=(pi*.5,0.,0.))
def slides():
    glass=plain('Soda lime velvet edge 1.52',(.936,.987,.974),.013,.0)
    bs=glass.node_tree.nodes['Principled BSDF']
    bs.inputs['IOR'].default_value=1.52
    bs.inputs['Transmission Weight'].default_value=1.
    bs.inputs['Coat Weight'].default_value=.028
    bs.inputs['Coat Roughness'].default_value=.01
    edge=glass.copy();bse=edge.node_tree.nodes['Principled BSDF']
    bse.inputs['Base Color'].default_value=(.352,.548,.526,1.)
    bse.inputs['Roughness'].default_value=.319
    bse.inputs['Transmission Weight'].default_value=.69
    ground=paint('Frosted field',(.518,.609,.596),.601,.001,75,depth=.00185)
    ground.node_tree.nodes['Principled BSDF'].inputs['Transmission Weight'].default_value=.178
    scale=plain('Chromium deposit',(.024,.026,.026),.256,.692)
    c=C;z=c['thick']*.5
    for i in range(3+int(c['twin']!=-1)):
        j=c['serials'][i]if i<3 else 7
        g=Group('glass'+str(i))
        o=g.part('Ground edge slide',(0.,0.,0.),(c['length'],c['width'],c['thick']),glass,.049)
        o.data.materials.append(edge)
        for f in o.data.polygons:
            if abs(f.normal.z)<.6:f.material_index=1
        # Frosted area occupies the last 20 mm on both faces.
        x=c['length']*.5-10.
        for side in (-1.,1.):
            g.part('Frosted handle',(x,0.,side*(z+.0025)),(19.84,c['width']-.16,.006),ground,.0023)
        lab='MC-'+str(j).zfill(2)
        mark(g,lab,x,-2.68,z+.012,3.83,carbon,True)
        mark(g,('GRID','10 / 100','DOTS','SPARE')[j-4],x,1.26,z+.012,2.33,carbon,False)
        g.part('Serial stripe',(x,-7.81,z+.011),(15.34,1.89,.009),[cyan,lacquer,graphite,softmetal][j-4],.004)
        for m in (-1,1):g.part('Edge witness',(x,10.11*m,z+.012),(16.04,.213,.0057),carbon,.002)
        bars=([1,1,2,4,1,3,2,3,1,1,3,2,2,1,1,2,3,1], [3,2,2,1,1,2,2,1,1,2,4,2,1,3,2,1,1,2],[1,2,1,2,1,4,1,3,2,1,2,1,2,4,3,1,1,3])[j%3]
        px=x-7.32
        for l in bars:
            dx=.287*l
            g.part('Index bars',(px+dx*.5,6.21,z+.012),(dx,3.86,.007),carbon,0.)
            px+=dx+.201
        y0=z+.008
        g.disc('Etched black reticle',(0.,0.,y0),8.19,.006,scale,ri=8.036,n=120)
        for k in range(4):
            angle=k*math.pi*.5
            g.part('Fiducial',(8.115*cos(angle),8.115*sin(angle),y0+.005),(1.62,.185,.005),scale,0.,r=(0.,0.,angle))
        if j==4:
            for k in np.linspace(-5.,5.,21):
                t=.038 if abs(k%1.)<.01 else .019
                g.part('Crosshatch',(0.,k,y0),(10.,t,.004),scale)
                g.part('Crosshatch',(k,0.,y0+.0007),(t,10.,.004),scale)
        elif j==5:
            g.part('Calibration datum',(0.,1.97,y0),(10.04,.047,.006),scale)
            for k in range(101):
                h=2.89 if k%10==0 else 1.685 if k%5==0 else .949
                g.part('Graduation',(5.-k*.1,1.97-h*.5,y0),(.035 if k%5==0 else .016,h,.005),scale)
                if k%20==0:mark(g,str(k//10),5.-k*.1,-2.119,y0+.001,.98,scale)
        else:
            for x0 in np.linspace(-5.,5.,9):
                for y in np.linspace(-5.,5.,9):
                    if math.hypot(x0,y)<6.82:g.disc('Chromium dots',(x0,y,y0),.237,.008,scale,n=24)
        mark(g,'mm',0.,6.41,z+.011,1.26,scale)
