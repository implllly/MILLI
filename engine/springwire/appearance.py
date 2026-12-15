"""Mechanical appearance in live rigid-body frames. No camera, pose correction or reference images."""
import math
def create(G):
    globals().update({k:v for k,v in G.items()if not k.startswith('_')})
    global C,Group,fast,pa,wall,gate,hot,clearance,face,burnish,tin,red,bluewire,conductor,stamp,strip,steel,frame,bakelite,pad,black,milled,oxide,green,seal,matt,lining,rail,clip,sidewall
    C=cfg['part']
    pa=paint('PT natural grey mould',(.397,.404,.40),.39,.032,18,(1.,.51,.99),.0057)
    wall=paint('Grey PA outer edge',(.307,.324,.324),.427,.051,19,depth=.0055)
    gate=paint('Orange PBT plunger',(.97,.230,.0017),.346,.018,23,depth=.0036)
    hot=paint('Inside of orange gate',(.572,.097,.002),.418,.041,23,depth=.0042)
    clearance=plain('Polymer shade',(.095,.10,.102),.647,.045)
    face=paint('Moulded polyamide identification plate',(.763,.755,.709),.445,.026,15,depth=.0033)
    burnish=paint('Stainless spring strip',(.579,.45,.252),.302,.879,8,(.13,.67,.18),.0045)
    tin=paint('Tinned crimp face',(.571,.554,.526),.269,.901,25,(.79,.51,.19),.0019,True)
    red=paint('Red wire sleeve',(.625,.0087,.0055),.316,.014,24,depth=.004)
    bluewire=paint('Blue panel lead',(.008,.115,.365),.368,.021,9,(1.,.7,.144),.0062)
    conductor=paint('Bundled copper strands',(.65,.294,.103),.239,.93,11,depth=.0039)
    stamp=plain('Black transfer ink',(.018,.018,.016),.59,.017)
    strip=paint('Thermal printed stock',(.801,.734,.603),.587,.017,24,depth=.0036)
    steel=paint('Bright tool steel',(.52,.529,.524),.259,.931,12,(.41,.084,.15),.0035,True)
    frame=paint('Black anodized flexure holder',(.056,.065,.069),.39,.59,16,(.35,.956,.46),.0047,True)
    bakelite=paint('Grey acetal pad backer',(.115,.137,.142),.471,.058,20,depth=.0063)
    pad=paint('Nitrile V pads',(.022,.027,.028),.56,.013,19,depth=.013)
    black=plain('Recess black',(.0042,.0046,.0044),.62,.029)
    milled=paint('Fine milled aluminium',(.414,.442,.448),.318,.796,12,(.046,.574,.81),.0061,True)
    oxide=paint('Black oxide',(.083,.089,.088),.412,.852,10,(.09,.23,.54),.008,True)
    green=paint('DIN indexing mark',(.012,.252,.187),.438,.029,21,depth=.0044)
    seal=paint('Dust plug',(.085,.115,.134),.484,.046,18,depth=.0091)
    matt=paint('Grounded elastomer surface',(.028,.065,.068),.694,.015,9,(.92,.78,.71),.029,True)
    lining=paint('Control cabinet envelope',(.211,.251,.267),.465,.426,16,depth=.013)
    rail=paint('Zinc passivated steel',(.519,.508,.478),.414,.809,8,(1.,.078,.33),.0077,True)
    clip=paint('Grey side wall',(.307,.34,.353),.483,.041,21,depth=.0097)
    sidewall=paint('Ivory grey cable duct',(.439,.458,.463),.441,.057,14,depth=.0086)
    from railmount import appearance as tools
    for n in ('transform','link','block','wheel','tag','curve','mesh','bevel','pi','I'):setattr(tools,n,globals()[n])
    tools.letter,tools.contact,tools.deep,tools.alloy2,tools.led=stamp,steel,black,oxide,steel
    Group=tools.Group;fast=tools.fast
    global coated
    coated=paint('Warm zinc phosphate',(.254,.271,.286),.422,.656,8,(.19,.084,.14),.013,True)
    for m in (pa,face,lining,matt,pad,bluewire,gate,clip,sidewall):
        grain(m)
    mechanism()
    cabinet()
    feed()
    cable()
def profile(name,rings,n,mat):
    # From top outer edge radially inward, down through the complete throat, back outside.
    vs=[];fs=[]
    for z,r,square in rings:
        for k in range(n):
            a=math.tau*k/n;x=math.cos(a);y=math.sin(a)
            d=r/max(abs(x),abs(y))if square else r
            vs.append((d*x,d*y,z))
    for row in range(len(rings)):
        a=row*n;b=((row+1)%len(rings))*n
        for j in range(n):
            k=(j+1)%n
            fs.append((a+j,a+k,b+k,b+j))
    return mesh(name,vs,fs,mat)
def layers(g,name,rings,mat,at=(0,0,0),w=.0,n=48):
    o=profile(name,rings,n,mat)
    if w:bevel(o,w,2)
    return g.bring(o,at)
def plunger(g):
    g.part('Recessed push stem',(0,0,-2.735),(2.19,2.792,4.45),hot,.102)
    g.part('Push button',(0,0,-.596),(2.84,3.518,.79),gate,.124)
    g.part('Blade key bridge',(0,0,-.143),(1.142,3.42,.326),gate,.065)
    for x in (1,-1):
        for y in (1,-1):g.part('Blade guide',(x*.985,y*1.09,-.171),(.774,1.21,.378),gate,.099)
def socket(g,entry,active):
    a=C['mouth']*.5;b=C['socket']*.5;h=C['well'];d=C['lead']*.5
    layers(g,'Funnel',[(0,2.566,1),(0,a,0),(-.49,b,0),(-h+.225,b,0),(-h,d,0),(-7.48,d,0),(-7.84,d+.22,0),(-7.84,2.566,1)],pa,w=.029,n=48)
    g.part('Edge of fork',(3.359,0,-4.12),(1.595,5.124,8.238),pa,.113)
    g.part('Web at button',(-2.982,0,-3.94),(.881,5.123,7.88),pa,.069)
    g.part('Far wall',(-7.57,0,-3.028),(.791,5.119,6.048),pa,.115)
    for j in (-1,1):
        g.part('Side divider',(-5.29,j*2.301,-3.447),(3.862,.541,6.878),pa,.068)
    if entry and active:
        if C['button']:plunger(Group(entry))
    else:
        plunger(Group(g.parent,tuple(g.matrix@Vector((-5.38,0,-.02))),tuple(g.matrix.to_euler())))
        g.disc('Blind hole',(0,0,-4.48),1.16,.14,black)
    if not active:
        g.disc('Dust barrier',(0,0,-.344),1.92,1.71,seal,.083)
        g.disc('Blocking plug',(0,0,.356),2.132,.658,seal,.132)
        g.part('Plug notch',(0.,0.,.687),(2.6,.42,.017),clearance,.005,(0,0,.66))
def terminal(i):
    dy=(i-C['pos'])*C['pitch'];g=Group('cabinet',(0.,dy,0.))
    live=abs(i-C['pos'])<=C['neighbours']
    label=('plus1_'if i>C['pos']else'minus1_'if i<C['pos']else'')+'release'
    # Skin split corresponds to the two mould halves and the stepped open bridge.
    outline=[(-42.71,-20.15),(-42.68,-6.22),(-41.78,-5.73),(-41.65,-2.37),(-40.82,-1.18),
             (-39.84,-1.18),(-39.81,-7.86),(-28.02,-7.86),(-28.02,-1.24),(-26.96,-1.24),
             (-26.53,-5.79),(-19.13,-5.79),(-19.03,-1.38),(-17.48,-1.13),(-8.06,-1.13),
             (-7.96,-8.03),(-7.98,-17.5),(2.61,-17.5),(2.61,-7.91),(4.04,-7.91),
             (4.785,-11.81),(4.785,-19.91),(3.99,-21.83),(1.42,-21.92),(1.42,-25.98),
             (3.08,-26.77),(3.08,-28.42),(-.91,-28.42),(-2.26,-26.45),(-34.78,-26.45),
             (-36.47,-28.48),(-41.53,-28.48),(-41.84,-26.72),(-39.24,-25.77),(-39.19,-22.14)]
    g.form('Stiffened housing',outline,-2.559,2.559,pa,.118)
    g.part('Foot',(-18.36,0,-27.82),(32.46,5.118,3.),wall,.214)
    for h in range(5):
        g.part('Mould facet',(4.554,0.,-12.34-h*1.37),(.49,4.968,.66),wall,.079)
        g.part('Rear facet',(-42.58,0.,-12.34-h*1.37),(.375,4.968,.668),wall,.087)
    socket(g,label,live)
    # Non-operating side has a raised protective cap over the blind inlet.
    socket(Group('cabinet',(-37.18,dy,-.065),(0,0,pi)),None,False)
    g.part('Opposite shoulder',(-41.93,0,-3.74),(1.066,5.064,6.07),pa,.157)
    g.part('Skirt',(-27.851,0,-4.174),(2.26,5.06,5.86),pa,.156)
    g.part('Wire number undercut',(-13.71,0,-1.21),(10.47,5.04,.492),wall,.117)
    for j in (-1,1):
        g.part('Snap leg',(-13.87+j*2.15,0.,-.635),(1.07,4.34,1.63),face,.092,(0,-.19*j,0.))
    g.part('Number tag',(-13.88,0,.344),(9.791,5.027,1.145),face,.165)
    g.mark('%02d'%(C['row']+i),(-13.44,.005,.927),3.83,stamp,(0,0,pi*.5),True)
    g.part('Number rule',(-17.23,0,.933),(.442,4.234,.018),green,.006)
    g.part('Wire mark',(-10.412,0.,.933),(.456,1.151,.018),stamp,.006)
    g.part('Bridge root',(-22.98,0,-5.69),(7.76,5.086,.828),wall,.125)
    g.part('Bridge edge',(-22.98,0,-4.07),(.928,4.937,2.58),pa,.164)
    for j in (-1,1):
        x=-22.978+j*1.89
        g.part('Jumper well',(x,0,-5.221),(2.43,3.57,.179),clearance,.065)
        g.part('Jumper opening',(x,0,-5.113),(1.586,2.461,.054),black)
        g.part('Bridge finger',(x,j*.981,-5.068),(1.04,.248,.117),burnish,.029)
        g.part('Bridge cheek',(-22.97,j*2.256,-4.521),(7.51,.574,1.732),pa,.102)
    if not live:
        g.part('Cap carrier',(-1.792,0,-12.38),(12.473,5.104,9.15),pa,.18)
def mechanism():
    for q in cfg['solids']:
        k=q['n'];p=q['part'];v=Matrix(q['coord']);typ=q['kind']
        if p.startswith('sleeve'):
            mat=pad if k.startswith('jaw')else bakelite if k.startswith('bridge')else frame
            w=.05 if mat==pad else .113
        elif k=='tinned':mat=tin;w=.019
        elif k.endswith('bus'):mat=burnish;w=.028
        elif k.endswith(('blade_flat','shoulder')):mat=steel if p.endswith('blade')else hot;w=.025
        elif k.endswith(('chute0','chute1','stop')):mat=wall;w=.075
        elif k=='shoulder_insulator':mat=red;w=.018
        elif p=='dispenser'and k.startswith(('tray_die','tray_clamp')):mat=oxide;w=.052
        elif p=='dispenser'and k=='tray_stand':mat=frame;w=1.26
        else:continue
        if typ=='mesh':
            o=mesh(k,q['v'],q['f'],mat)
            if w:bevel(o,w,3)
        elif typ=='box':o=block(k,q['half'],mat,w)
        else:raise ValueError(k)
        link(o,p,v)
    for j in range(2):
        g=Group('sleeve%d'%j)
        t=(1-2*j)*C['lsign']
        for h in (10.01,16.22):
            x=2.03+(h-10)*.41
            g.disc('Tapped hole',(x,2.104*t,h),1.382,.161,oxide,.062,r=(pi/2.,0,0))
            g.disc('Grade 12.9',(x,2.237*t,h),1.038,.341,steel,.11,r=(pi/2,0,0))
            g.disc('Hex socket',(x,2.405*t,h),.587,.032,black,n=6,r=(pi/2,0,.0))
        g.part('Wear indicator',(-1.8,t*2.131,-.23),(.59,.014,6.93),face,.005)
        g.part('Side witness',(2.6,t*1.331,-.34),(.015,.54,6.14),green,.004)
    stylus()
def stylus():
    g=Group('driver');p=C['pen'];ang=C['rtheta']*pi/180.
    route=[(0,0,.713),(0,0,7.2),(-11.2,0.,14.6),tuple(p),
           (p[0]+67*math.sin(ang),0,p[2]+67*math.cos(ang))]
    for i,(a,b0,r,m)in enumerate(zip(route,route[1:],(.713,1.174,2.434,4.072),(steel,steel,oxide,frame))):
        # Shaft and rounded edge are defined on the same 3-D centre segment as contact.
        g.bead('Offset button driver', [a,b0], r,m,True)
        if i:
            g.disc('Fillet',a,r,.45*r,m,.145*r,r=(0.,ang,0.))
    # Spherical tip, explicitly triangulated for repeatable ray intersections.
    from railmount.appearance import diode
    g.bring(diode(.713),route[0])
    h=Group('driver',tuple(p),(0,ang,0))
    h.disc('Driver collar',(0,0,4.66),5.293,12.94,bakelite,.42)
    h.disc('Collar ring',(0,0,11.73),5.26,.958,steel,.096)
    h.disc('Compression nut',(0,0,15.87),5.584,6.83,frame,.316,n=6)
    h.disc('Knurl root',(0,0,25.2),4.482,10.32,oxide,.271)
    for i in range(7):h.disc('Turned line',(0,0,21.74+i*1.21),4.67,.49,frame,.098)
    h.disc('Offset driver boss',(0,0,57.96),7.4,16.67,frame,.531)
    h.disc('Drive socket',(0,0,66.43),8.1,2.28,milled,.215)
    h.part('Integral tool bracket',(0.,0.,69.04),(11.68,16.24,4.78),frame,.971)
    h.mark('T2',(0,-7.513,58.63),3.86,face,(pi*.5,0,0),True)
    a=Vector(route[2]);b0=Vector(route[3]);q=b0-a
    u=Group('driver',tuple(a+q*.46),(0,math.atan2(q.x,q.z),0))
    for j in (-1,1):
        u.disc('Insulating band',(0,0,7.86+j*2.21),2.465,.89,gate,.104)
    u.disc('Grip overmould',(0,0,-4.341),2.472,18.424,pad,.23)
    for j in range(9):u.disc('Fine grip rib',(0,0,-11.91+j*1.71),2.493,.49,bakelite,.075)
def cable():
    global cord
    g=Group('ferrule')
    c=C['crimp'];t=C['length'];a=C['jacket']*.5
    g.disc('Stamped red sleeve',(0.,0.,(c+t+.94)*.5),a,t-c-.94,red,.066,ri=1.45,n=64)
    g.disc('Collar lining',(0,0,t-.88),1.47,.24,hot,.056,ri=1.22)
    g.disc('Vinyl friction ring',(0,0,t-.476),a+.003,.116,red,.016,ri=1.635)
    g.disc('Insulation datum',(0,0,t-1.352),a+.003,.097,hot,.011,ri=1.635)
    for i in range(4):
        f=Group('ferrule',(0,0,0),(0,0,pi*i*.5))
        for j in range(4):
            x=C['barrel']*.5
            f.part('Crimp imprint',(x+.0009,0.,2.28+j*1.57),(.006,.819,.184),oxide,.002,(.33*(-1)**j,0,0))
    g.disc('Cut seal',(0.,0.,-.0002),.458,.003,conductor,.001,n=32)
    for k in range(7):
        x,y=(0.,0.)if not k else (.284*math.sin(k*pi/3.),.284*math.cos(k*pi/3.))
        g.disc('Copper core',(x,y,-.0025),.123,.003,burnish,n=12)
    g.disc('Lead insulation',(0,0,(t-1.51+28.31)*.5),C['wire']*.5,28.31-t+1.51,bluewire,.029,n=48)
    # Microprint on the outward facing insulation. Keep it within the jacket silhouette.
    for u,y in enumerate((18.62,24.55)):
        g.disc('Jacket identification',(0,0,y),C['wire']*.5+.002,.232,face,.016,ri=1.172)
    pts=cfg['knots']
    cord=curve(I,'Passive stranded lead',pts,C['wire']*.5,bluewire)
    cord.data.bevel_resolution=4;cord.data.resolution_u=6
    a,b0=Vector(pts[-2]),Vector(pts[-1]);v=b0-a;ang=math.atan2(v.x,v.z)
    h=Group('line10',tuple(v),(0,ang,0))
    h.disc('PVC sleeve exit',(0,0,-.71),1.251,1.424,bluewire,.045)
    h.disc('Copper core',(0,0,.01),.606,.026,conductor,.007)
    for k in range(7):
        a0,b1=(0.,0.)if not k else (.353*math.sin(k*pi/3.),.353*math.cos(k*pi/3.))
        h.disc('Visible strand',(a0,b1,.032),.167,.048,burnish,.015,n=16)
def update(req):
    transforms=req['transforms'];k=cfg['knots']
    a=cord.data.splines[0].bezier_points
    assert len(a)==len(k)
    for i,p in enumerate(a):
        if i<len(k)-1:
            p.co=Matrix(transforms['line%d'%i]).translation
        else:
            p.co=Matrix(transforms['line10'])@(Vector(k[-1])-Vector(k[-2]))
        p.handle_left_type=p.handle_right_type='AUTO'
def feed():
    g=Group('dispenser')
    h=C['length']-.28;r=C['jacket']*.5+C['collar_fit']
    layers(g,'Carrier guide',[(h,4.95,0),(h,r+.504,0),(h-.484,r,0),(9.69,r,0),(9.69,5.,0),(h-.61,5.,0)],steel,w=.056)
    g.disc('Ground shoulder',(0,0,10.09),5.313,1.064,oxide,.127,ri=4.9)
    g.disc('Receptacle chamfer',(0,0,-1.872),8.032,.484,milled,.061,ri=6.211)
    for side in (-1,1):
        y=side*18.89+1.12
        g.disc('Spotface',(-10.02,y,-2.202),3.151,.13,black,.029)
        fast(g,-10.02,y,-1.614,2.355,side*.231,1)
        g.disc('Spotface',(9.311,y,-2.202),3.151,.13,black,.029)
        fast(g,9.311,y,-1.614,2.355,side*1.39,1)
    g.part('Collet insert',(-.312,.024,-2.084),(24.,24.3,.338),bakelite,.163)
    g.mark('W7',(-8.808,0,-1.895),4.917,face,(0,0,pi*.5),True)
    g.mark('1.0',(8.438,0,-1.895),3.37,face,(0,0,-pi*.5))
    g.part('Service tray label',(-.77,28.117,-16.62),(26.93,.191,18.54),strip,.099)
    g.mark('W7',(-.77,28.22,-13.48),7.63,stamp,(pi*.5,0,pi),True)
    g.mark('RD   /   10',(-.77,28.224,-21.8),3.114,stamp,(pi*.5,0,pi))
    for z in (0,1):
        d=-C['Z']-C['pick'][2]+3.
        g.part('Nest foot',(-1,1,d+z*.734-.27),(33.79,53.76,1.393),pad,.275)
    for x in (-14.,13.):
        g.part('Side slot',(x,-.2,-2.203),(.553,34.486,.064),black,.023)
    for v in range(4):
        g.part('Milled witness',(-17.996,1.,-17.83-2.312*v),(.074,46.8,.716),oxide,.022)
def support():
    g=Group('cabinet')
    # Folded control-panel cassette. Vent slots and fasteners are kept inside its keep-out envelope.
    z=-36.8;h=C['Z']-36.8-2.
    g.part('Mounting panel',(-25.,0.,z-h/2.),(126.,188.,h),lining,2.093)
    g.part('Top skin',(-25.,0.,z-.941),(125.6,187.68,1.888),coated,.663)
    g.part('Top fold',(-25.,0.,z-2.348),(125.99,187.98,.479),oxide,.194)
    for sx in (-1,1):
        for y in (-84.,83.):
            x=31.881 if sx>0 else -81.3
            g.disc('Recess',(x,y,z+.029),3.654,.107,black,.035)
            fast(g,x,y,z+.914,2.644,y*.108,1)
    for i0 in range(17):
        g.part('Front cooling slot',(37.953,i0*8.73-69.,z-h*.503),(.154,2.398,h*.639),oxide,.073)
        g.part('Air',(38.032,i0*8.73-69.,z-h*.503),(.035,1.787,h*.568),black,.009)
    for j in (-1,1):
        y=93.999*j
        g.part('Tray hem',(-25.,y,z-6.),(112.,.138,.614),oxide,.063)
        g.part('Back panel seam',(-25.,y,z-h+3.),(111.,.136,.448),oxide,.063)
        g.part('Asset decal',(-25.,y+.067*j,z-h*.532),(56.,.147,h*.587),strip,.058)
        g.mark('X2    /    PATCH     01',(-25.,y+.15*j,z-h*.531),4.716,stamp,(pi*.5,0,pi if j>0 else 0.))
    g.part('DIN base',(-18.44,0.,z+.503),(25.118,121.94,1.013),rail,.113)
    for j in (-1,1):
        g.part('DIN bend',(-18.44+12.55*j,0.,z+3.776),(1.059,121.94,7.51),rail,.316)
        g.part('Flange',(-18.44+14.93*j,0.,z+6.963),(5.26,121.94,1.064),rail,.145)
        for y in (-52.9,52.9):
            g.part('Web opening',(-18.43,y,z+1.026),(6.461,12.123,.044),oxide,.015)
    for side in (-1,1):
        y=side*54.
        fast(g,-18.44,y,z+3.398,3.911,y*.76,1)
        p=Group('cabinet',(-18.44,-C['pos']*C['pitch']+side*(6.5*C['pitch']+4.),0.))
        p.part('End stop',(0.,0.,-16.06),(42.69,7.984,26.22),wall,.814)
        for j in (-1,1):
            p.part('End bracket',(17.36*j,0.,-8.411),(7.99,7.977,13.836),pa,.335)
            p.part('Dovetail relief',(17.36*j,0.,-1.482),(3.7,5.147,.108),clearance,.016)
            p.part('Lock boss',(17.36*j,0.,-1.391),(1.144,4.892,.195),wall,.069)
        p.part('Clamp shoulder',(0.,0.,-2.879),(23.874,7.75,2.454),pa,.27)
        p.part('Index bracket',(-1.331,0.,.02),(12.739,5.703,8.20),clearance,.491)
        p.part('Index top',(-1.331,0.,4.295),(12.739,5.643,1.018),face,.176)
        p.mark('X2',(-1.221,0.,4.8085),5.44,stamp,(0,0,pi),True)
        for j in (-1,1):
            p.disc('Tie boss',(8.617*j,0.,-1.502),2.071,.469,oxide,.125)
            fast(p,8.617*j,0.,-1.022,1.464,j*1.17)
            for i in range(4):p.part('Web rib',(0.,side*4.,-12.28-i*3.446),(39.484,.329,.833),pa,.099)
    for i in range(6):
        y=-58.91+21.823*i
        g.part('Punch',(24.152,y,z+.013),(13.839,3.279,.058),clearance,.024)
        g.part('Slot',(24.568,y,z+.061),(12.952,2.623,.041),oxide,.016)
        for j in (-1,1):g.disc('Oblong tool',(24.55+j*6.467,y,z+.045),1.317,.093,oxide,.021)
def raceway(g,L,H,W,lid=True):
    h=-36.8
    g.part('Trunk foot',(0.,0.,h+1.),(W-.64,L,1.94),clip,.36)
    n=int(L//6)
    for j in (-1.,1.):
        x=(W*.5-1.18)*j
        g.part('Slotted base',(x,0.,h+5.36),(1.23,L-.23,10.37),clip,.289)
        for k in range(n):
            y=(k-(n-1)*.5)*(L/n)
            g.part('Cable entry finger',(x,y,h+(H+7.35)*.5),(1.22,3.238,H-10.94),sidewall,.226)
            g.part('Lid retaining tab',(x-.586*j,y,h+H-2.634),(2.29,3.227,1.718),clip,.13)
    if lid:
        g.part('Snap-on cable cover',(0.,0.,h+H-.738),(W,L,1.476),sidewall,.407)
        for j in (-1,1):
            g.part('Return',((W*.5-.511)*j,0,h+H-1.974),(.966,L,3.734),sidewall,.191)
            g.part('Draw mark',((W*.5-2.24)*j,0,h+H+.023),(.451,L-.471,.076),clip,.031)
    else:
        for i in range(5):
            p=[];x=i*2.798-5.758
            for k in range(6):
                y=L*(k/5.-.5)*.977
                p.append((x+.831*math.sin(1.35*k+i),y,h+6.+1.788*i+2.411*math.cos(.68*k+i*.87)))
            g.bead('Insulated feeder',p,1.281,[stamp,bluewire,red,stamp,bluewire][i])
        for y in (-L*.352,L*.342):
            g.part('Trunking bridge',(0.,y,h+H-2.031),(W-.438,6.163,1.452),sidewall,.373)
def cabinet():
    support()
    for i in range(-6,7):terminal(i)
    raceway(Group('cabinet',(-55.96,0.,0.)),179.98,29.38,20.29,False)
    raceway(Group('cabinet',( -4.73,79.119,0.),(0.,0.,pi/2)),74.4,26.16,19.8)
    g=Group('cabinet')
    g.part('Slotted lid',(-77.38,0.,-22.018),(18.521,186.939,29.88),clip,.586)
    g.part('Trunk cover',(-77.38,0.,-7.69),(18.616,186.91,1.53),sidewall,.374)
    for i in (-1,1):
        g.part('Cable rail',(-77.38+7.67*i,0.,-6.943),(.444,186.247,.163),clip,.06)
    g.part('Marker',(-77.33,0,-6.814),(11.27,138.,.243),face,.091)
    g.mark('X2     /     CONTROL    WIRING',(-77.33,0.,-6.678),6.843,stamp,(0.,0.,pi*.5),True)
    g.part('Identifier band',(-77.38,-61.81,-6.677),(11.159,13.68,.112),green,.05)
    g.mark('02',(-77.38,-61.81,-6.614),5.314,face,(0,0,pi/2),True)
    g.part('Circuit band',(-5.26,79.39,-10.514),(59.414,10.808,.227),strip,.072)
    g.mark('PT   2.5     /    X2',(-5.26,79.39,-10.382),5.58,stamp,(0,0,pi),True)
    box(I,'Grounded bench mat',(417.5,-2.,1.),(612.91,851.8,1.998),matt,.93)
    edge=plain('Mat seam',(.087,.147,.132),.72,.08)
    for y in (379.,-389.):
        box(I,'Edge seam',(419.,y,2.009),(534.,1.24,.021),edge)
        box(I,'Edge seam',(419.,y+4.,2.009),(534.,.669,.021),edge)
        for j in range(10):
            x=206.+j*46.
            box(I,'Assembly datum',(x,y-5.,2.011),(.47,6.7,.026),edge)
def grain(m):
    nt=m.node_tree;sys0=nt.nodes.get('Principled BSDF');base=sys0.inputs['Base Color']
    old=base.links[0].from_socket if base.links else None
    mix=nt.nodes.new('ShaderNodeMixRGB');mix.blend_type='MULTIPLY';mix.inputs[0].default_value=.39
    if old:nt.links.new(old,mix.inputs[1])
    else:mix.inputs[1].default_value=base.default_value
    n=nt.nodes.new('ShaderNodeTexNoise')
    n.inputs['Scale'].default_value=.072 if m==matt else .647
    n.inputs['Detail'].default_value=7.;n.inputs['Roughness'].default_value=.71
    nt.links.new(nt.nodes.new('ShaderNodeTexCoord').outputs['Object'],n.inputs['Vector'])
    nt.links.new(n.outputs['Fac'],mix.inputs[2]);nt.links.new(mix.outputs[0],base)
def lighting():
    s.view_settings.exposure=.36
    for n,f in [('Wall wash',.63),('Work light',.61),('ESD lamp',.814),('Side lamp',.474),('Cool strip',.471)]:
        b.data.lights[n].energy*=f
    light('Linear task source',(529.,44.,326.),cfg['C'],288000,296,41,(.99,.96,.934))
    light('Cabinet wall bounce',(593.,-117.,292.),(738.,-147.,186.),35800,203,88,(.924,.964,1.))
    light('Shallow Fresnel glint',(367.,241.,99.),cfg['C'],19300,88,16,(.921,.96,1.))
