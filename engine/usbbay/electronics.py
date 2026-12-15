"""AC-One / GCT USB4105. Inspection cell, units mm. X into the DUT."""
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
    task=cfg.get('task','typec')
    if task=='typec':build()
    elif task in ('icsp','typea','m3','ffc','m2','rail','terminal','spindle'):
        sys.path.insert(0,str(Path.cwd()))
        if task=='icsp':from throughhole.appearance import create
        elif task=='m3':from fastener.appearance import create
        elif task=='ffc':from flexlock.appearance import create
        elif task=='m2':from edgekey.appearance import create
        elif task=='rail':from railmount.appearance import create
        elif task=='terminal':from springwire.appearance import create
        elif task=='spindle':from spindlering.appearance import create
        else:from usbbay.frontpanel import create
        create(globals())
    else:raise ValueError(task)
    lab()
    s.view_settings.exposure=.68
    light('ESD lamp',(225.,24.,207.),cfg['C'],224000,155,115,(.93,.977,1.))
    light('Side lamp',(335.,-223.,124.),cfg['C'],142000,211,45,(.99,.944,.87))
    light('Cool strip',(467.,198.,180.),cfg['C'],173000,72,260,(.91,.93,1.))
    if task=='terminal':
        from springwire.appearance import lighting
        lighting()
    if task=='spindle':
        from spindlering.appearance import lighting
        lighting()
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

def jack():
    import bmesh
    g=np.load('experiments/h235/usb4105.npz')
    xyz=(g['v']-[0,-3.675,1.73])@np.array([[0,-1,0],[1,0,0],[0,0,1]])
    for k in range(1,37):
        ids,t=np.unique(g['f'][g['id']==k].ravel(),return_inverse=True)
        idx=(k-1)%18+1
        if idx<=9 and 'inner'in cfg:continue
        mat=gold if idx<=8 else ins if idx==9 else bright if idx==18 else ss
        o=mesh('USB4105 %02d'%k,xyz[ids].tolist(),t.reshape(-1,3).tolist(),mat)
        u=bmesh.new();u.from_mesh(o.data)
        bmesh.ops.recalc_face_normals(u,faces=list(u.faces))
        for f in u.faces:f.smooth=True
        for e in u.edges:e.smooth=e.calc_face_angle(0)<.53
        u.to_mesh(o.data);u.free()
        link(o,None,R)
        if idx>=10 and idx<=17:
            yy=(xyz[ids,1].min()+xyz[ids,1].max())/2
            box(R,'Reflow pad',(7.7,yy,-1.678),(1.33,.29,.105),ss,.044)
    for h in [-1,1]:
        for x in [1.18,5.24]:
            box(R,'Shield tab land',(x,h*4.375,-1.661),(1.81,.88,.138),ss,.06)
def sleeve():
    def stadium(x,r):
        return [(x,h*(2.925+r*cos(a)),h*r*sin(a))for h in (1.,-1.)for a in np.linspace(-pi/2,pi/2,42)]
    lines=[(-6.65,1.2),(-.105,1.2),(0,1.10),(0,.984),(-6.65,.984)]
    vs=sum([stadium(*L) for L in lines],[]);n=84
    faces=[(j*n+i,j*n+(i+1)%n,((j+1)%len(lines))*n+(i+1)%n,((j+1)%len(lines))*n+i) for j in range(len(lines))for i in range(n)]
    o=mesh('Type C drawn shell 8.25',vs,faces,bright);bevel(o,.012,2)
    link(o,'cable',I)
    def use(o):
        graph.setdefault('cable',[]).append((o,o.matrix_world.copy()))
    if 'inner'in cfg:
        sys.path.insert(0,str(Path.cwd()))
        from usbbay.contacts_visual import create
        create(globals())
    else:use(box(I,'Inner carrier',(-5.6,0,0),(2.10,6.8,1.89),black,.07))
    for side in (()if 'inner'in cfg else (-1,1)):
        use(box(I,'Insulator',(-3.045,0,.812*side),(3.2,6,.31),ins,.07))
        for j in [-2.75,-1.25,-.75,-.25,.25,.75,1.25,2.75]:
            use(curve(I,'Spring',[(x,j,z*side) for x,z in [(-4.2,.59),(-2.64,.285),(-2,.55)]],.102,gold))
        for j in [-2.1,0,2.1]:
            use(curve(I,'Ground',[(x,j,z*side) for x,z in [(-1.8,.78),(-.81,.473),(-.26,.78)]],.14,ss))
    use(box(I,'TPE overmould',(-13.975,0,0),(14.65,12,7),boot,1.07))
    use(box(I,'Lead-in seam',(-7.08,0,0),(.9,10.8,5.46),shade,.33))
    use(box(I,'Tooling seam',(-14,0,0),(13.71,12.02,.056),ins,.022))
    use(cylinder(I,'Bend limiter',(-24.625,0,0),2.72,8.1,boot,AX,.35))
    for j in range(5):
        use(cylinder(I,'Flex band',(-21.61-j*1.46,0,0),2.89,.92,boot,AX,.19))
    use(cylinder(I,'Solder end',(-21,0,0),3.08,2.05,ins,AX,.39))
    for y in (-2.,2.):use(box(I,'Cable highlight',(-14.1,y,3.501),(3.1,.16,.019),shade,.008))
    use(tag(I,'USB',(-14,0,3.516),1.32,elast,'top'))
    global lead
    lead=curve(R,'Braided cable',[(t,0,0)for t in range(cfg.get('points',10))],2.05,boot)
def flex(req):
    if 'inner'in cfg:
        from usbbay.contacts_visual import update
        update(req)
    if cfg.get('task')=='spindle':
        from spindlering.appearance import update
        return update(req)
    if cfg.get('task')=='terminal':
        from springwire.appearance import update
        return update(req)
    if cfg.get('task')=='rail':
        from railmount.appearance import update
        return update(req)
    if cfg.get('task')=='m2':
        from edgekey.appearance import update
        return update(req)
    if cfg.get('task')=='ffc':
        from flexlock.appearance import update
        return update(req)
    if cfg.get('task') in ('icsp','m3'):return
    if 'tether' in req:
        line=lead.data.splines[0].bezier_points
        assert len(req['tether'])==len(line)
        for i,(g,v) in enumerate(zip(line,req['tether'])):
            g.co=R.inverted()@Vector(v)
            g.handle_left_type='AUTO'
            g.handle_right_type='AUTO'
        return
    p=R.inverted()@Matrix(req['transforms']['cable']);x,y,z=p.translation
    route=[(x-27,y,z),(x-42,y,z-.9),(x-79,y-3,-16),(x-114,y-26,-39),(x-147,y-76,-43.9),
           (-266,-133,-43.9),(-223,-217,-43.9),(-123,-238,-43.9),(-66,-277,-43.9),(-75,-362,-43.9)]
    for a,v in zip(lead.data.splines[0].bezier_points,route):a.co=v
def pcb():
    f=loc(R,(0,0,-1.73))
    # board spans x=1.55..79.55. Machined location, lower support lands and electrical test islands.
    box(f,'FR4 core',(40.55,0,-.8),(78,64,1.53),core,.31)
    for z in (-.045,-1.555):box(f,'Solder resist',(40.55,0,z),(78,64,.09),pcbgreen,.043)
    def printat(text,x,y,size=1.28):tag(f,text,(x,y,.033),size,silk,'top')
    def via(x,y,r=.23):
        cylinder(f,'Cu annulus',(x,y,.018),r,.035,foil,k=12)
        cylinder(f,'Drill',(x,y,.039),r*.59,.011,etch,k=12)
    for k in range(15):
        y=(k-7)*.48
        curve(f,'USB breakout',[(7.7,y,.005),(11,y,.005),(16+abs(y),y*2.45,.005),(22+abs(y),y*2.45,.005)],.076,track,True)
        via(22+abs(y),y*2.45)
    for h in (-1,1):
        for j in range(16):
            y=.6*(j-7.5)
            curve(f,'GPIO feed',[(38+y,8*h,.003),(38+y,11*h,.003),(40+2.22*y,h*(16.8+abs(y)*.71),.003),(40+2.22*y,h*23,.003)],.075,track,True)
            via(40+2.22*y,h*23)
        for j in range(22):via(8+2.88*j,h*30.87,.21)
        for x in [6.,75.]:
            y=h*27.4
            cylinder(f,'Insert land',(x,y,.024),3.41,.048,gold,w=.014)
            cylinder(f,'M3 standoff',(x,y,-14.1),3.12,25,brass,w=.2,k=6)
            torx(f,(x,y,.05),2.18,True,x+y)
    printat('J1',4,6.5,1.73);printat('USB-C',3.7,-9,1.66)
    printat('CTRL    /    IO 32      REV. B',16,19,1.63)
    printat('SWD',65,23);printat('U1',30,8)
    printat('P1   GND   CLK   DIO   +3V3',65,-12)
    def qfp(x,y,n,d):
        t=loc(f,(x,y,0))
        box(t,'LQFP epoxy',(0,0,.77),(d,d,1.36),ins,.23)
        cylinder(t,'Laser index',(-d*.38,d*.38,1.46),.407,.018,shade)
        tag(t,'M4   32',(0,0,1.463),1.26,elast,'top')
        tag(t,'64   QFP',(-1.52,0,1.463),1.,elast,'top')
        for k in range(4):
            u=loc(t,(0,0,0),(0,0,k*pi/2))
            for i in range(n):
                yy=(i-.5*(n-1))*.5
                box(u,'Toe fillet',(d*.5+.83,yy,.062),(1.12,.31,.127),ss,.056)
                curve(u,'Gullwing',[(d*.5+a,yy,z)for a,z in [(-.07,.62),(.34,.59),(.58,.178),(1.1,.147)]],.106,chrome,True)
    qfp(38,0,16,10.)
    for h in (-1,1):
        for col in (0,1):
            for i in range(14):
                y=h*(26+2.54*col)
                x=24+i*2.54
                cylinder(f,'PTH land',(x,y,.015),.86,.035,foil,w=.012)
                cylinder(f,'Through',(x,y,.041),.47,.022,etch)
    for x in (69.,71.54):
        box(f,'Pin header',(x,0,1.25),(2.54,25.4,2.5),ins,.21)
        for j in range(10):
            y=2.54*(j-4.5)
            box(f,'Breakaway post',(x,y,4.12),(.64,.64,8.24),gold,.115)
    for i in range(8):
        for j in range(3):
            p=loc(f,((12.,21.5,53.)[j],(i-3.5)*2.04+(13,-16,0)[j],0.))
            box(p,'Passive',(0,0,.34),(1.6,.81,.65),tan if (j+i)%3 else ins,.105)
            for h in (-1,1):
                box(p,'End termination',(.74*h,0,.365),(.45,.86,.68),ss,.089)
                box(p,'Pad',(.85*h,0,.06),(.82,.91,.122),ss,.052)
    box(f,'Crystal base',(30,-14,.18),(5.7,3.86,.36),ins,.17)
    box(f,'Metal lid',(30,-14,.84),(5.36,3.6,1.14),chrome,.53)
    tag(f,'12.000',(30,-14,1.42),.94,elast,'axial')
    for x,y in [(11,-26),(55,13),(61,-13),(55,-24)]:
        cylinder(f,'Tantalum base',(x,y,.4),2.74,.8,ins,w=.2)
        cylinder(f,'Aluminium can',(x,y,3.13),2.47,5.4,ss,w=.22)
        tag(f,'47', (x,y,5.84),1.45,base,'top')
    for x,y in [(13,26),(63,-26),(63,26)]:cylinder(f,'Fiducial',(x,y,.015),.77,.036,gold,w=.018)

def build():
    global bright,pcbgreen,core,track,tan,foil
    bright=paint('Drawn nickel',(.53,.529,.508),.255,.934,15,(.08,.98,1.),.0011)
    pcbgreen=paint('Soldermask',(.009,.119,.070),.316,.061,18,depth=.0032)
    pcbgreen.node_tree.nodes.get('Principled BSDF').inputs['Coat Weight'].default_value=.265
    track=plain('Covered trace',(.018,.143,.085),.26,.199)
    core=paint('Woven FR4',(.315,.302,.131),.543,.05,10,depth=.004)
    tan=plain('X7R',(.263,.14,.056),.46)
    foil=plain('ENIG',(.742,.461,.157),.296,.897)
    mat=paint('Static dissipative vinyl',(.029,.118,.117),.616,.007,7,depth=.029)
    box(I,'ESD' ,(404,0,1.),(584,877,2.),mat,.9)
    p=R
    box(p,'Bedplate',(47,0,-41.95),(110,111,8.1),plate,2.)
    box(p,'Bolster',(41,0,-33.115),(90,86,9.57),panel,.86)
    for h in (-1,1):
        for j in [4,89]:
            torx(p,(j,h*48,-37.9),3.01,True,j*.16)
        for j in [13,72]:
            cylinder(p,'Dowels',(j,h*32.99,-15.5),1.,25.64,chrome,w=.25)
        box(p,'POM edge rest',(37,h*30.34,-15.83),(43,3.,25.),ins,.28)
        box(p,'Toe clamp',(58,h*36.36,-13.35),(9,7.75,29.96),base,.45)
        box(p,'Captive tab',(58,h*34,.48),(6.,11.9,4.42),plate,.66)
        torx(p,(58,h*36.8,2.69),1.95,True,h*.73)
    tag(p,'DUT   01    /    I O',(40,47,-37.87),3.64,etch,'axial')
    jack();pcb();sleeve()
    box(Q,'Feed plate',(-16,0,-42.45),(63,53,7.1),plate,1.77)
    box(Q,'Riser',(-16,0,-24.7),(40,27,28.4),panel,.9)
    box(Q,'Support',(-13.975,0,-7.0),(14.4,8,7.),ins,.56)
    for h in (-1,1):
        for x in (-37.,4.):torx(Q,(x,h*18,-38.9),2.23,True,x)
        box(Q,'Tail saddle',(-24,h*4.13,-5.05),(5.,2.1,10.9),shade,.56)
    tag(Q,'IN',(-14,19,-38.872),3.96,etch,'top')
