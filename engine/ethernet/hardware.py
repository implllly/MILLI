"""RJ45 wiring station. Lengths mm. X into sockets, left Y, up Z.
EDS-205 envelope and 8P8C-6 drawn dimensions. Inferred internals for engineering review.
"""
import math,sys
def collect(G):
    globals().update({k:v for k,v in G.items()if not k.startswith('_')})
    global I,R,Q,ins,elast,shade,shell,ss,teal,alloy,amber,blue,grey,pcmat,gold,boot,body,blackstrap,smoke
    I=Matrix.Identity(4)
    R=transform(cfg['C'],(0,0,cfg['A']))
    Q=transform(cfg['P'],(0,0,cfg['A']))
    ins=paint('Moulded PA66',(.009,.011,.0125),.51,.012,6,depth=.017)
    elast=paint('Grey elastomer',(.12,.135,.145),.47,.021,8,depth=.009)
    shade=paint('Dull graphite PC',(.039,.043,.049),.46,.038,10,depth=.008)
    shell=paint('Stamped nickel',(.49,.516,.55),.325,.84,13,(1.,.31,.17),.004,False)
    ss=paint('Zinc plate',(.45,.47,.475),.375,.87,8,(.08,.05,.01),.028,True)
    teal=plain('Badge cyan',(.009,.22,.237),.44,.02)
    alloy=paint('EMC enamel',(.565,.595,.597),.47,.24,6,depth=.017)
    amber=plain('Indicator amber',(.39,.185,.016),.205,.24)
    blue=paint('Cat 6 UTP PVC',(.012,.078,.272),.493,.015,5,depth=.011)
    grey=paint('Warm grey UTP',(.41,.418,.39),.5,.01,5,depth=.016)
    pcmat=plain('Clear polycarbonate',(.795,.875,.90),.115,0.)
    p=pcmat.node_tree.nodes.get('Principled BSDF')
    p.inputs['Transmission Weight'].default_value=.945;p.inputs['IOR'].default_value=1.582;p.inputs['Coat Weight'].default_value=.17
    gold=paint('Contact gold',(.82,.457,.105),.195,.94,4,(1.,.1,1.),.007)
    boot=paint('Dark moulded jacket',(.012,.015,.019),.493,.018,5,depth=.006)
    body=plain('Terminal green',(.024,.196,.078),.425,.022)
    blackstrap=paint('Black nylon',(.018,.018,.017),.465,.02,5,depth=.008)
    smoke=plain('Black aperture',(.0028,.003,.003),.811,0.)
    rail();enclosure()
    if cfg.get('leads',True):patches()
    supply();lab()
def loc(p,xyz,a=(0.,0.,0.)):return p@transform(xyz,a)
def box(p,n,xyz,dim,mat,r=0.,a=(0.,0.,0.)):
    return link(block(n,[u*.5 for u in dim],mat,r),None,loc(p,xyz,a))
def cylinder(p,n,xyz,r,L,mat,a=(0.,0.,0.),w=0,ri=0,k=32):
    return link(wheel(n,r,L*.5,mat,w,ri,k),None,loc(p,xyz,a))
def curve(p,n,path,r,mat,corners=False):
    cu=b.data.curves.new(n,'CURVE');cu.dimensions='3D';cu.resolution_u=18
    cu.bevel_depth=r;cu.bevel_resolution=5 if r>1. else 3;cu.use_fill_caps=True
    if corners:
        sp=cu.splines.new('POLY');sp.points.add(len(path)-1)
        for u,v in zip(sp.points,path):u.co=(*v,1.)
    else:
        sp=cu.splines.new('BEZIER');sp.bezier_points.add(len(path)-1)
        for u,v in zip(sp.bezier_points,path):
            u.co=v;u.handle_left_type='AUTO';u.handle_right_type='AUTO'
    o=b.data.objects.new(n,cu);s.collection.objects.link(o)
    return link(apply(o,mat),None,p)
FACE=(-0.,-math.pi/2,0.)
AX=(0.,math.pi/2,0.)
def tag(p,name,xyz,sz,mat=None,side='front',bold=False):
    if mat is None:mat=ink
    cu=b.data.curves.new('Factory print','FONT')
    cu.body=name;cu.size=sz;cu.align_x='CENTER';cu.align_y='CENTER'
    cu.space_character=1.04;cu.resolution_u=4
    if bold:cu.offset=.018
    o=b.data.objects.new('Print '+name,cu);s.collection.objects.link(o);apply(o,mat)
    # columns show print right, print up, print face normal
    plane=Matrix(((0,0,-1),(-1,0,0),(0,1,0))).to_4x4() if side=='front' else Matrix(((0,1,0),(-1,0,0),(0,0,1))).to_4x4() if side=='top' else Matrix(((1,0,0),(0,0,1),(0,-1,0))).to_4x4() if side=='right' else Matrix(((-1,0,0),(0,0,1),(0,1,0))).to_4x4()
    if side=='axial':plane=Matrix.Identity(4)
    return link(o,None,loc(p,xyz)@plane)
def torx(p,xyz,r,up=False,a=0.):
    t=loc(p,xyz,(0,0,0)if up else FACE)
    cylinder(t,'Flat bearing washer',(0,0,.25),1.26*r,.5,ss,w=.09)
    cylinder(t,'Captive bolt',(0,0,1.12),r,1.48,chrome,w=.45)
    cylinder(t,'Countersink',(0,0,1.862),.55*r,.018,base,w=.004,k=6)
    for angle in [a,a+pi*.5]:
        box(t,'Cross bit',(0,0,1.878),(1.5*r,.38*r,.026),black,.01,(0.,0.,angle))
def rail():
    # DIN rail and powder-coated upright bench fixture
    box(R,'Mounting plate',(91,0,7),(3,243,150),alloy,1.2)
    for y in (-119.8,119.8):
        box(R,'Turned side',(81.5,y,7),(18,2.5,150),alloy,.72)
        box(R,'Foot',(59,y*.83,-65.5),(62,35,5),ss,.5)
        for x in (39,72):
            torx(R,(x,y*.83,-63),3.,True,x*.18)
        for z in (-45,58):torx(R,(89.45,y*.90,z),2.9,False,z*.018)
    box(R,'Rail bed',(88.5,0,9),(1.6,222,27),ss,.32)
    for j in range(-6,7):
        y=16.5*j
        box(R,'Slotted rail',(87.68,y,9),(.12,11,5.95),shade,.05)
        box(R,'Rail hole',(87.596,y,9),(.08,10.2,5.3),alloy,.025)
    for j in (-1,1):
        box(R,'Rail stem',(84.6,0,9+j*13.2),(7.9,222,1.25),ss,.34)
        box(R,'Rail lip',(80.7,0,9+j*15.2),(1.25,222,4.8),ss,.26)
        for y in (j*34,j*99):torx(R,(87.34,y,9),2.65,False,j*.42)
    for y in (-99,99):
        box(R,'Folded rail end bracket',(74,y,9),(13.8,8.4,36),elast,.7)
        box(R,'Retaining tang',(66.8,y,9),(1.9,6.8,21),ss,.28)
        torx(R,(65.7,y,9),2.3,False,.42)
    # Service trunking with removable lid. Slots receive outgoing leads.
    for y in (-85,85):
        box(R,'Vertical slotted wire duct',(73,y,6),(30,22,144),elast,.8)
        for j in range(14):
            box(R,'Duct slots',(68,y-(11.05 if y>0 else -11.05),j*9.8-55),(20,.2,4.9),shade,.08)
        box(R,'Removable cover',(57.25,y,6),(3.1,24,144),alloy,.87)
    box(R,'Device identification',(89.27,39.,59.),(.42,46.,13.5),silk,.2)
    tag(R,'NET  01', (88.96,39.,59.45),7.7,poly,bold=True)
    for y in [-46,-36.5,-27.,-17.5]:
        box(R,'DIN feedthrough terminal',(59,y,6),(42,9.4,52),elast,.54)
        for z in (-10.,23.):
            cylinder(R,'Wire channel',(37.8,y,z),3.35,1,ins,AX,.25)
            cylinder(R,'Copper barrel',(37.2,y,z),2.54,.9,ss,AX,.18,1.85)
            box(R,'Spring release',(37.8,y,z+(7.6 if z<0 else -7.6)),(1.55,5.9,4.49),amber,.48)
        box(R,'Label strip',(37.96,y,6),(1.3,9.3,6.9),silk,.3)
        tag(R,str(int((y+46)/9.5)+1),(37.19,y,6),4.3,black)

PITCH=16.25
def enclosure():
    # x zero is the metal rim. Top is +56, foot -44. Latch toward -Y.
    box(R,'Switch housing',(45.,0.,6.),(58.,24.45,100.),shade,1.85)
    box(R,'Upper shell',(8.8,0,48.3),(16.8,24.9,15.4),shade,1.2)
    box(R,'Lower shell',(8.8,0,-42.7),(17.,24.8,2.6),shade,.98)
    for sign in [-1.,1.]:
        box(R,'Front side',(8.84,sign*10.13,-.12),(16.9,4.57,81.),shade,.66)
        box(R,'Panel surround',(.49,sign*10.86,5.9),(.73,1.17,95.6),ins,.3)
        for j in range(33):
            box(R,'Cooling ribs',(38.1,sign*12.23,-41.4+j*2.91),(65,.44,1.3),shade,.22)
        for j in range(11):
            for k in [-1,1]:
                x0=8.+5.78*j
                if k>0 or j<4 or j>6:
                    box(R,'Vent',(x0,k*6.75,56.03),(3.7,5.55,.14),ins,.05)
                    box(R,'Vent core',(x0,k*6.75,56.11),(2.93,4.94,.08),smoke,.02)
    box(R,'Rail clamp',(76.6,0,5.9),(5.3,18.6,33),shade,.67)
    box(R,'Front badge',(.027,0,50.4),(.54,19.72,7.4),teal,.25)
    tag(R,'SWITCH',(-.27,0,50.45),4.75,silk,bold=True)
    tag(R,'PWR',(.185,1.7,42.78),2.95,silk)
    cylinder(R,'Pilot bezel',(.16,7.,42.98),1.86,1.03,shell,AX,.18)
    cylinder(R,'Power indicator',(-.39,7.,42.98),1.38,.62,amber,AX,.18)
    box(R,'Rating sticker',(38.2,12.66,7.0),(51,.42,28),silk,.14)
    for row,line in enumerate(['Industrial Ethernet Switch','5 PORT      10/100 Mbps','PWR     12 - 48 VDC','SN     2412 1773   06','ASSEMBLY   /   E05']):
        tag(R,line,(38.2,12.91,16.5-row*3.95),2.92 if row else 3.58,poly,'left')
    for i in range(32):
        box(R,'Code 39',(22.5+i*.97,12.9,-3.),(.21+.18*(i%3),.12,2.61),poly)
    box(R,'Three-way supply',(41.,0.,60.2),(16.6,13.,8.5),body,.53)
    red=plain('Red ferrule',(.38,.018,.007))
    for j,x in enumerate([35.92,41.,46.08]):
        cylinder(R,'Supply screw',(x,2.,64.52),1.73,.38,shell,w=.18)
        box(R,'Supply slot',(x,2.,64.725),(2.69,.48,.1),ins,.03,(0,0,.41*j))
        box(R,'Wire exit',(x,-6.57,60.38),(3.7,.43,4.17),ins,.18)
        if j!=1:
            cylinder(R,'Ferrule',(x,-8.6,60.4),1.36,4.,red if j==0 else ins,(pi/2,0,0),.16)
            curve(R,'Supply lead',[(x,-10,60.4),(x,-23,60.4),(x+2.,-46,62.-3*j),(59+j*2,-73.,63.-j*5)],.98,red if j==0 else ins)
    for port in range(1,6):jack(loc(R,(0,0,(port-3)*PITCH)),port)
def jack(p,index):
    if 'arm'in cfg and index==cfg['slot']:
        for h in (-1,1):
            box(p,'Shield folded lip',(7.48,0,h*7.96),(15.,16.35,.3),shell,.10)
            box(p,'PCB shield side',(7.45,h*8.064,0),(15.1,.31,15.9),shell,.09)
            box(p,'Shield return',(.049,0,h*7.3),(.3,15.92,1.56),shell,.09)
            box(p,'Shield stamp',(.044,-5.87,h*5.1),(.27,4.2,2.46),shell,.11)
            box(p,'EMI ledge',(.034,6.37,h*5.01),(.32,3.28,2.69),shell,.1)
            box(p,'Lens seat',(-.23,6.5,h*5.15),(.91,2.14,2.2),ins,.23)
            box(p,'Indicator window',(-.648,6.5,h*5.15),(.54,1.73,1.42),body if h==1 else amber,.21)
            box(p,'Seam',(.152,9.62,h*7.96),(.24,2.23,.24),ins,.032)
        box(p,'Polished latch wall',(.08,-7.57,0),(.31,.68,7.18),shell,.09)
        box(p,'Folded front edge',(.058,6.1,0),(.31,3.43,7.46),shell,.053)
        tag(p,str(index),(-.036,9.78,.12),3.31,ink,bold=True)
        return
    # Shield and two dielectric walls are open at x = 0. Socket and tongue are separate.
    box(p,'Rear stop',(14.3,0,0),(2.8,16.22,16.13),ins,.2)
    for h in (-1,1):
        box(p,'Shield folded lip',(7.48,0,h*7.96),(15.,16.35,.3),shell,.10)
        box(p,'Slot roof',(6.65,0,h*6.923),(13.25,15.8,1.83),ins,.17)
        box(p,'PCB shield side',(7.45,h*8.064,0),(15.1,.31,15.9),shell,.09)
        box(p,'Shield return',(.12,0,h*7.3),(.3,15.92,1.56),shell,.09)
        box(p,'Wall latch opening',(6.5,-5.65,h*4.65),(13.,4.62,2.87),ins,.14)
        box(p,'Shield stamp',(.044,-5.87,h*5.1),(.27,4.27,2.46),shell,.11)
        box(p,'EMI ledge',(.034,6.37,h*5.01),(.32,3.28,2.69),shell,.1)
        box(p,'Lens seat',(-.23,6.5,h*5.15),(.91,2.14,2.2),ins,.23)
        box(p,'Indicator window',(-.648,6.5,h*5.15),(.54,1.73,1.42),body if h==1 else amber,.21)
    box(p,'Contact carrier',(6.83,6.16,0),(13.3,3.67,12.13),ins,.15)
    box(p,'Latch bed',(6.6,-7.46,0),(13.2,1.07,6.95),ins,.1)
    box(p,'Polished latch wall',(.08,-7.44,0),(.31,.95,7.18),shell,.09)
    box(p,'Folded front edge',(.058,6.1,0),(.31,3.43,7.46),shell,.053)
    for sign in (-1,1):
        box(p,'Latch catch',(2.99,-5.47,2.43*sign),(5.92,2.36,1.44),ins,.13)
    for i in range(8):
        z=(i-3.5)*1.02
        box(p,'Guide slot',(10.74,4.31,z),(4.43,.31,.67),shade,.075)
        curve(p,'Contact spring',[(1.18,4.405,z),(2.6,4.12,z),(7.5,3.32,z),(10.95,2.99,z),(12.6,3.14,z)],.172,gold)
    tag(p,str(index),(-.036,9.78,.12),3.31,ink,bold=True)
    for h in (-1,1):box(p,'Seam',(.152,9.62,h*7.96),(.24,2.23,.24),ins,.032)
def plug(p,jacket,loaded=False):
    # Origin at leading face of plastic housing. Latch cut separately for later motion.
    box(p,'Clear plug core',(-11.25,.0,0),(22.5,7.24,11.68),pcmat,.34)
    box(p,'Barb holder',(-10.65,-3.68,0),(21.12,.86,9.62),pcmat,.23)
    for side in (-1,1):
        box(p,'Clear guide rail',(-6.,1.18,side*5.41),(11.5,5.61,.72),pcmat,.29)
    copper=plain('Crimp copper',(.64,.169,.059),.285,.72)
    wirecolors=[(.86,.72,.51),(.78,.191,.024),(.64,.79,.46),(.043,.144,.551),(.70,.8,.89),(.03,.41,.10),(.70,.57,.44),(.28,.097,.042)]
    for j in range(8):
        z=(j-3.5)*1.02
        box(p,'IDC contact',(-3.08,3.578,z),(5.14,.38,.56),gold,.096)
        box(p,'Contact nose',(-.51,3.096,z),(.44,1.12,.56),gold,.091)
        box(p,'Insulation barb',(-4.14,2.88,z),(.76,1.34,.34),copper,.058)
        t=plain('Conductor jacket',wirecolors[j],.48,.045)
        curve(p,'Insulated wire',[(-21.,.21,.35*z),(-13.,.67,.68*z),(-8.,2.11,z),(-1.24,2.23,z)],.381,t)
        cylinder(p,'Copper face',(-1.24,2.23,z),.19,.186,copper,AX,.01)
    box(p,'Lock foot',(-2.13,-4.22,0),(2.49,1.17,6.1),pcmat,.17)
    # Retention beam and asymmetric ears. Nominal shape for visual review.
    spring=loc(p,(-2.8,-4.49,0),(0,0,.197 if not loaded else .115))
    box(spring,'Flexible latch',(-7.9,0,0),(16.4,.73,3.25),pcmat,.19)
    for z in (-2.27,2.27):
        box(spring,'Latch shoulder',(-4.11,.008,z),(3.24,.98,1.5),pcmat,.13)
        box(spring,'Lead ramp',(-2.04,.15,z),(1.98,.58,1.5),pcmat,.136,(0,0,.21))
    box(spring,'Release tab',(-15.1,-.16,0),(3.21,.88,3.48),pcmat,.29)
    box(p,'Crimp ring',(-21.72,0,0),(2.98,8.15,12.1),jacket,.47)
    box(p,'Rubber strain relief',(-27.16,0,0),(10.61,9.97,12.52),jacket,1.75)
    for j in range(4):
        for sign in (-1,1):
            box(p,'Grip ribs',(-24.42-j*1.85,5.01*sign,0),(.88,.69,8.36),jacket,.3)
    for i in range(7):
        r=4.71-.252*i
        cylinder(p,'Relief flutes',(-32.32-1.91*i,0,0),r,1.56,jacket,AX,.36)
    cylinder(p,'Cable core',(-38,0,0),2.87,13.,jacket,AX,.15)
    tag(p,'CAT.6',(-27.,0,6.31),2.8,ink if jacket!=grey else shade,'top',True)

def patches():
    # Existing patch leads. Keep access to the centre by routing out to the sides.
    for slot,col,h in [(4,grey,1),(2,boot,-1)]:
        p=loc(R,(12.65,0,h*PITCH))
        plug(p,col,True)
        path=[(-43.,0.,0.),(-52.,0.,0.),(-60.,0.,0.),(-76,6*h,1.5*h),(-91,30*h,1.4*h),(-96,65*h,-3*h),(-73,107*h,-6*h),(-40,118*h,-6*h),(10,108*h,-5*h),(43,75*h,-3*h),(70,68*h,-3*h),(70,74*h,-3*h)]
        if h<0:path=[(-43.,0,0),(-52.,0.,0.),(-60.,0.,0.),(-78.,-7.,-12.),(-95.,-30.,-36.),(-100.,-66.,-46.),(-75.,-102.,-47.),(-40.,-118.,-47.),(3.,-113.,-45.),(35.,-94.,-40.),(51.,-67.,-25.),(62.,-62.,-15.),(70.,-75.,-13.)]
        curve(p,'Installed UTP',path,2.97,col)
        st=loc(p,(-52,0,0),(0,0,0))
        cylinder(st,'Port ID sleeve',(0,0,0),3.19,12.4,silk,AX,.17)
        tag(st,'P0'+str(slot),(0,0,3.21),2.2,black,'axial',True)
def supply():
    if 'arm'not in cfg:plug(loc(Q,(27.15,0,0)),blue)
    # Flexible feed, a service loop and a two-point presentation cradle.
    path=[(-16.,0,0),(-38,0,-.7),(-70,3,-11),(-109,14,-41),(-145,46,-51),(-125,107,-51),(-56,141,-51),(-12,162,-51),(19,219,-51),(19,349,-51),(25,568,-51),(10,708,-51)]
    if 'arm'not in cfg:curve(Q,'Test cable',path,2.925,blue)
    box(Q,'Extrusion support',(-4,0,(-31.-cfg['P'][2])/2),(73,39,cfg['P'][2]-31.),ss,1.22)
    for j in [-1,1]:
        box(Q,'Slot recess',(-4,j*19.56,-42.5),(71,.24,6.95),shade,.11)
        box(Q,'Slot bottom',(-4,j*19.68,-42.5),(70,.16,4.5),ins,.078)
    box(Q,'Machined nest foot',(-4,0,-28.5),(73,39,5),plate,1.23)
    for x in (-33.,23.):
        for y in (-13.,13.):torx(Q,(x,y,-26.01),2.08,True,x+y)
    for x,z,h in [(18.2,-5.84,11.68),(-24.6,-2.926,5.85)]:
        box(Q,'Removable jaw support',(x,0,(-26+z-.14)*.5),(5.4,12.68,26+z-.14),shade,.56)
        for side in (-1,1):
            yf=(5.02 if x>0 else 4.73)*side
            box(Q,'U saddle',(x,yf,z+1.17),(5.4,3.12,2.62),shade,.39)
        box(Q,'Saddle liner',(x,0,z-.085),(5.36,7.54,.17),poly,.082)
    box(Q,'ID label',(-5,14.8,-25.95),(29.,6.,.17),silk,.05)
    tag(Q,'LAN     0'+str(cfg.get('slot',3)),(-5,14.8,-25.81),3.1,black,'axial')

def lab():
    """Actual back of the workbench. Opaque geometry, no room photograph."""
    felt=paint('Grey powder coat',(.24,.273,.291),.61,.072,6,depth=.019)
    trim=paint('Powder satin',(.411,.45,.453),.48,.21,8,depth=.013)
    extrusion=paint('Brushed extrusion',(.34,.397,.42),.368,.73,8,(1.,1.,.016),.015)
    for y in [-470.,0.,470.]:
        box(I,'Back splash',(778,y,384),(14,468.9,768),felt,1.3)
    box(I,'Safety return',(784,0,750),(24,2390,1500),shade,.8)
    for y in (-690.,-422.,436.,687.):
        box(I,'Upright extrusion',(744,y,375),(41,38.5,750),extrusion,.89)
        for u in (-8.7,8.7):
            box(I,'Profile lip',(723.43,y+u,375),(.2,5.9,750),shade,.075)
            box(I,'Profile shadow',(723.3,y+u,375),(.1,4.44,750),ins,.045)
        for z in [74.,422.]:torx(I,(723.15,y,z),3.42,False,z)
    box(I,'Bench return',(746.,0,21),(41,1372,42),trim,.78)
    box(I,'Wire trough',(744.,0,83.),(41.,839.,55.),shade,1.12)
    box(I,'Cable lid',(721.,0,83.),(6.4,840.,51.),trim,1.12)
    box(I,'Closure seam',(717.72,0,62),(.41,838.,.92),ins,.17)
    for y in (-384,-182.,182.,384.):
        torx(I,(717.57,y,84.),2.45,False,y*.05)
    for y in [-212.,212.]:
        box(I,'Rear support',(761.,y,308.),(16.5,421,394.),alloy,1.5)
        for zz in [134.,478.]:
            for y0 in (-188.,188.):torx(I,(752.52,y+y0,zz),2.8,False,y*.78)
    for h in (-1,1):box(I,'Side return',(316,h*692.,291.),(914,10,604),felt,1.7)
