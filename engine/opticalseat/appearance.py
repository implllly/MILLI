"""Onboard optical-cell renderer. Geometry in mm. Rigid objects follow measured poses."""
import math
import numpy as np
def create(G):
    globals().update({k:v for k,v in G.items()if not k.startswith('_')and k not in globals()})
    global C,iron,stainless,smoke,bluegrey,anod,carbon,inkmetal,softskin,hard,paper,satin,white,groove,brass,contact,opal,navy,blank,sleeved,goldline,rimshade
    C=cfg['part']
    iron=paint('Optical table stainless',(.29,.322,.348),.412,.754,21,(.86,.059,.51),.0091,True)
    stainless=turned('Faint helical grind',(.458,.481,.514),.251,.91,5.8)
    smoke=turned('Black anodized housing',(.037,.042,.048),.329,.651,3.9)
    sleeved=turned('Black oxide thread',(.068,.073,.08),.316,.681,8.2)
    rimshade=plain('Shadow in tapping',(.014,.015,.018),.68,.13)
    anod=paint('CNC fixture charcoal',(.061,.072,.083),.39,.692,17,(.029,.39,.49),.0082,True)
    carbon=paint('Black flocked light trap',(.009,.011,.013),.8,.051,15,depth=.022)
    inkmetal=paint('Black chromium',(.031,.034,.039),.281,.904,19,(.441,.08,.052),.004,True)
    softskin=paint('Clean nitrile caps',(.119,.171,.224),.496,.039,12,(1.,.541,.816),.0045)
    hard=paint('Unfilled polyether',(.372,.235,.104),.372,.052,12,(.342,.099,.037),.0047,True)
    paper=plain('Matte engraving',(.65,.68,.67),.511,.193)
    satin=paint('Fine ground aluminium',(.353,.382,.409),.284,.872,12,(.046,.57,.371),.0081,True)
    white=paint('Porous alumina',(.682,.671,.615),.409,.095,25,depth=.0081)
    groove=plain('Bore fondo',(.004,.005,.006),.717,.018)
    brass=turned('Unlacquered brass',(.526,.302,.101),.342,.794,7.31)
    contact=plain('Polymer button',(.418,.333,.244),.343,.063)
    navy=paint('Grip matte graphite blue',(.039,.071,.102),.339,.74,18,(.412,.077,.12),.0036,True)
    blank=paint('PTFE seats',(.731,.738,.703),.442,.057,19,depth=.0052)
    bluegrey=paint('Powder slate',(.091,.123,.143),.657,.11,7,depth=.019,wear=True)
    opal=plain('Reticle glass',(.49,.535,.525),.35,.094)
    signal=opal.node_tree.nodes['Principled BSDF']
    signal.inputs['Emission Color'].default_value=(.685,.802,.831,1.)
    signal.inputs['Emission Strength'].default_value=.603
    goldline=paint('Amber infill',(.762,.432,.101),.42,.164,13,depth=.004)
    bench();holder();cassette(0);cassette(1);optic();retainer();tools();details()
def update(x):pass
def lighting():
    s.view_settings.exposure=.495
    light('Rectangular task light',(390.,219.,369.),cfg['C'],334000.,182.,85.,(.812,.929,1.))
    light('Asymmetric softbox',(306.,-269.,208.),cfg['C'],307000.,203.,92.,(1.,.93,.82))
    light('Slit reflection',(527.,-31.,275.),cfg['C'],199000.,37.,273.,(.693,.82,1.))
    light('Hairlight',(517.,96.,167.),cfg['C'],134000.,13.,151.,(.97,.931,.924))
def spot(g,x,y,z,r,angle=.37):
    disk(g,'Counterbore dark lip',(x,y),r*1.173,z,z+.021,groove,.004)
    disk(g,'Turned socket barrel',(x,y),r,z+.004,z+.169,inkmetal,.055)
    g.disc('Driving hex',(x,y,z+.17),.487*r,.025,groove,.004,n=6,r=(0.,0.,angle))
    g.disc('Hex machine surface',(x,y,z+.186),.37*r,.01,smoke,.001,n=6,r=(0.,0.,angle))
def polyloop(vs,faces,rings,close=False):
    for j in range(len(rings)-1+int(close)):
        a,b=rings[j],rings[(j+1)%len(rings)]
        for i,u in enumerate(a):
            n=(i+1)%len(a);faces.append((u,a[n],b[n],b[i]))
def perforations():
    # Chamfer and thread relief inside the optical table taps. Decorative small holes on a solid backing.
    vs=[];fs=[];mids=[];N=24
    for u in range(-13,14):
        for v in range(-17,18):
            x=400.+25.*u;y=25.*v
            theta=[math.tau*i/N for i in range(N)]
            D=[(cos(t),sin(t))for t in theta]
            layers=[(0.,18.),(3.31,18.),(2.586,17.32),(2.58,16.992),(2.93,16.688),(2.58,16.37),(2.58,13.28)]
            a=[]
            for j,(r,z)in enumerate(layers):
                loop=[]
                for i,(h,k)in enumerate(D):
                    g=r if j else 12.5/max(abs(h),abs(k))
                    loop.append(len(vs));vs.append((x+g*h,y+g*k,z))
                if j:
                    for i in range(N):
                        k=(i+1)%N
                        fs.append((a[i],a[k],loop[k],loop[i]));mids.append([0,0,1,2,2,2,3][j])
                a=loop
    o=mesh('M6 tap matrix',vs,fs,iron)
    for k in (satin,anod,rimshade):o.data.materials.append(k)
    o.data.polygons.foreach_set('material_index',np.asarray(mids,np.int32))
def bench():
    g=Group(None)
    g.part('Black granite base',(422.,0.,-11.),(952.,1260.,22.),carbon,2.)
    g.part('Lower skin',(415.,0.,6.48),(690.,890.,12.96),bluegrey,1.42)
    g.part('Shadowed core',(415.,0.,13.08),(690.,890.,.22),groove,.051)
    perforations()
    # Back optical baffles. The work surface fills the foreground.
    g.part('Darkroom screen',(781.,0.,365.),(16.,1826.,796.),carbon,2.)
    for i in range(-2,3):
        g.part('Screen cassette',(765.,292.1*i,327.),(18.,291.1,700.),bluegrey,1.8)
        for z in (42.,275.):
            g.disc('Flush cabinet button',(755.81,292.1*i+117.,z),3.65,.94,inkmetal,.12,n=30,r=(0.,pi/2,0.))
    for y in (-620.,620.):
        g.part('Blackout wing',(278.,y,309.),(1010.,12.,714.),carbon,1.2)
    g.part('Dark room rail',(744.,0.,52.),(26.,1190.,56.),anod,1.1)
    for z in (37.,61.):
        g.part('Cable slot',(730.9,0.,z),(.3,1186.,4.),groove,.1)
    for y in (-175.,175.):
        g.part('Cover end piece',(740.,y,64.),(35.,8.,91.),smoke,1.2)
        for z in (34.,78.):g.disc('Bolt',(722.1,y,z),2.27,1.61,satin,.2,n=20,r=(0.,pi/2,0.))
    plate=Group('barrel')
    h=18.-C['Z']
    plate.part('Dovetail test rail',(0.,0.,h+5.86),(264.,61.,11.72),anod,.72)
    for sign in (-1,1):
        plate.part('Alignment rail',(0.,sign*27.69,h+11.721),(260.,1.23,.047),inkmetal,.016)
        for j in (-1,1):
            for x in (52.,73.,122.):
                spot(plate,x*j,sign*19.66,h+11.726,3.2,(x*.133)%1.)
    for i in range(-25,26):
        w=.132;L=2.62 if i%5==0 else 1.22
        plate.part('Alignment scale',(i*5.,29.66-L*.5,h+11.759),(w,L,.019),paper,.001)
    for side,word in ((1,'PCX    100'),(-1,'SM1    40')):
        plate.mark(word,(side*49.6,4.22,h+11.769),3.33,paper,(0.,0.,pi))
        plate.mark('EDGE ONLY'if side==1 else 'RETAINER',(side*49.6,-2.22,h+11.769),2.64,paper,(0.,0.,pi))
def cut(g,title,profile,m,left,right,n=56):
    # Lathe an angular sector, including the two cut faces of the interrupted thread.
    vs=[];fs=[];w=len(profile)
    for i in range(n+1):
        phi=left+(right-left)*i/n
        vs.extend([(r*cos(phi),r*sin(phi),z)for r,z in profile])
    for i in range(n):
        for j in range(w):
            a=w*i+j;c=w*i+(j+1)%w
            fs.append((a,a+w,c+w,c))
    fs.extend((list(range(w)),list(reversed([w*n+j for j in range(w)]))))
    return g.bring(mesh(title,vs,fs,m))
def ridges(g,male):
    # Same sector count, angular limits, start, crest and both flanks as the compiled teeth.
    n=C['slices'];p=C['pitch'];d=math.tau/n
    if male:
        if C['no_ridge']:return
        z=C['start'];r=C['outer'];b=C['core']-.006;q=C['male']
        first=0;last=math.floor(n*(C['width']-2*z)/p)
    else:
        if C['no_thread']:return
        z=C['end'];r=C['hole'];b=C['root']+.006;q=C['female']
        first=-math.floor(n*(z-C['depth'])/p);last=0
    h=q+abs(r-b)*math.tan(math.radians(C['flank']))
    cross=[(r,-q),(r,q),(b,h),(b,-h)]
    if not male:cross.reverse()
    vs=[];fs=[];adj=[]
    for i in range(first,last):
        if not male and abs(cos(d*(i+.5)))<sin(math.radians(C['window'])):continue
        k=len(vs)
        for j in (i,i+1):
            for R,t in cross:vs.append((R*cos(j*d),R*sin(j*d),z+p*j/n+t))
        for j in range(4):
            a=k+j;v=k+(j+1)%4;fs.append((a,a+4,v+4,v))
        if not adj or adj[-1]!=i-1:
            if adj:fs.append(tuple(k-1-j for j in range(4)))
            fs.append(tuple(k+j for j in range(4)))
        adj.append(i)
    if adj:fs.append(tuple(len(vs)-1-j for j in range(4)))
    g.bring(mesh('40 TPI thread',vs,fs,sleeved))
def holder():
    g=Group('barrel');h=18.-C['Z']
    disk(g,'Base shoe',(0.,0.),27.99,h+11.72,h+19.52,smoke,.39)
    for i in range(4):
        t=math.radians(45.+90.*i)
        spot(g,23.6*cos(t),23.6*sin(t),h+19.52,2.268,.62*t)
    disk(g,'Mount',(0.,0.),18.4,h+19.52,-21.3,smoke,.26)
    disk(g,'Axial scale ground',(0.,0.),18.412,-31.41,-28.3,anod,.026,ri=18.2)
    for i in range(90):
        phi=i*math.tau/90.;l=1.54 if i%5 else 2.69
        g.part('Graduation',(18.416*cos(phi),18.416*sin(phi),-28.51-l*.5),(.018,.113,l),paper,.003,r=(0.,0.,phi))
    lathe(g,'Objective barrel',[(18.4,-21.3),(18.4,-12.03),(16.,-3.8),(11.61,-3.8),(11.61,-21.3)],smoke,160,.021)
    for i in range(70):
        t=i*math.tau/70.
        g.part('Flute',(18.35*cos(t),18.35*sin(t),-16.831),(.21,.262,7.09),smoke,.077,r=(0.,0.,t))
    for j in range(7):disk(g,'Bore baffle',(0.,0.),11.66,-19.4+j*1.91,-19.13+j*1.91,carbon,.025,ri=11.43)
    disk(g,'Transmission mask',(0.,0.),11.63,-21.32,-21.17,opal,.04)
    for i in range(1,6):disk(g,'Reticle circle',(0.,0.),1.94*i,-21.16,-21.151,inkmetal,.001,ri=1.94*i-.075,n=96)
    for j in (0,1):
        g.part('Reticle',(0.,0.,-21.14-j*.006),(20.76,.042,.007),inkmetal,.001,r=(0.,0.,j*pi*.5))
        for i in range(-8,9):
            L=.37 if i%2 else .69
            g.part('Reticle subdivision',(j*i,(1-j)*i,-21.12),(.036,L,.008),inkmetal,.001,r=(0.,0.,(1-j)*pi*.5))
    disk(g,'Optical ledge',(0.,0.),C['wall'],-3.8,-.151,smoke,.064,ri=11.54,n=144)
    for i in range(3):
        a=math.radians(8.+120.*i);x=12.09*cos(a);y=12.09*sin(a)
        disk(g,'Pad socket',(x,y),.428,-.196,-.128,brass,.019)
        sphere(g,(x,y,-.31),.31,blank)
    a=C['housing'];r=C['wall'];t=C['high'];w=C['root']
    alpha=math.radians(90.-C['window'])
    for k in (0.,pi):
        cut(g,'Cell wall',[(a,-.14),(r,-.14),(r,t-.165),(r-.151,t),(w+.132,t),(w,t-.162),
                  (w,1.277),(a+.19,1.277),(a,1.07)],smoke,k-alpha,k+alpha,110)
        for j in range(-9,10):
            phi=k+j*pi/25.
            d=.371 if j%5 else 1.17
            g.part('Angle witness',((15.62-d*.5)*cos(phi),(15.62-d*.5)*sin(phi),t+.009),
                         (d,.097,.017),paper if j else goldline,.006,r=(0.,0.,phi))
    ridges(g,False)
def cassette(j):
    t='carrier'if j else'tripod';g=Group(t);loc=C['parked']if j else C['stage']
    z=18.-C['Z']-loc[2]
    disk(g,'Feeder shoe',(0.,0.),23.,z+11.72,z+17.72,anod,.31)
    for sgn in (-1,1):spot(g,sgn*18.44,0.,z+17.72,2.691)
    disk(g,'Ground tube',(0.,0.),13.55,z+17.72,-9.1,stainless,.164)
    disk(g,'Saddle collar',(0.,0.),13.612,-18.,-10.51,navy,.107,ri=13.33)
    disk(g,'Adapter ring',(0.,0.),13.571,-20.2,-19.,inkmetal,.078,ri=13.35)
    disk(g,'Cassette',(0.,0.),17.23,-9.1,-3.61,satin if j else navy,.134)
    disk(g,'Shadow trap',(0.,0.),14.45,-3.65,-3.57,smoke if j else iron,.02)
    disk(g,'Fiducial ground',(0.,0.),9.59,-3.58,-3.545,opal if j else paper,.015)
    for r in (8.15,8.59):
        disk(g,'Centring lines',(0.,0.),r,-3.543,-3.532,inkmetal,.001,ri=r-.059,n=80)
    for i in range(3):
        a=math.radians(8.+120*i);x=12.11*cos(a);y=12.11*sin(a)
        disk(g,'Concentric bushed seat',(x,y),.793,-3.6,-3.35,brass,.046)
        disk(g,'Pilot',(x,y),.302,-3.45,-.302,stainless if j else blank,.036)
        sphere(g,(x,y,-.302),.302,contact if j else blank)
    # The printed mask below each feed helps reveal refraction, but contains no state.
    for i in range(-5,6):
        g.part('Stripe',(i*.953,3.09,-3.521),(.451,2.26,.014),smoke,.002,r=(0.,0.,0.))
    g.mark('40 TPI'if j else 'PCX',(0.,-1.03,-3.51),2.9,inkmetal,(0.,0.,pi))
    g.mark('02'if j else '01',(0.,-4.51,-3.51),2.11,inkmetal,(0.,0.,pi))
def optic():
    # Watertight substrate. Normals on the polished sphere are radial; edges are separately roughened.
    R=C['curve'];a=C['radius'];e=C['edge'];q=C['bevel']
    h=e+R-math.sqrt(R*R-a*a)
    glass=plain('N-BK7 broadband',(.962,.99,.988),.006,0.)
    nt=glass.node_tree;bs=nt.nodes['Principled BSDF']
    bs.inputs['IOR'].default_value=1.5168
    bs.inputs['Transmission Weight'].default_value=1.
    bs.inputs['Coat Weight'].default_value=.046
    bs.inputs['Coat Roughness'].default_value=.014
    bs.inputs['Coat IOR'].default_value=1.38
    bs.inputs['Coat Tint'].default_value=(.761,.849,.986,1.)
    edge=glass.copy();fsb=edge.node_tree.nodes['Principled BSDF']
    fsb.inputs['Roughness'].default_value=.276
    fsb.inputs['Base Color'].default_value=(.651,.741,.696,1.)
    fsb.inputs['Transmission Weight'].default_value=.639
    fsb.inputs['Coat Weight'].default_value=0.
    vs=[];idx=[];fs=[];n=256
    z=lambda r:h-R+math.sqrt(R*R-r*r)
    profile=[(a-q,0.),(a,q),(a,e-q)]+[(r,z(r))for r in np.linspace(a-q,.093,64)]
    for r,t in profile:
        ids=[]
        for i in range(n):
            phi=2.*pi*i/n
            ids.append(len(vs));vs.append((r*cos(phi),r*sin(phi),t))
        idx.append(ids)
    polyloop(vs,fs,idx)
    fs.append(tuple(reversed(idx[0])))
    tip=len(vs);vs.append((0.,0.,h))
    for i,v in enumerate(idx[-1]):fs.append((v,idx[-1][(i+1)%n],tip))
    o=mesh('Polished plano convex',vs,fs,glass);o.data.materials.append(edge)
    for p in o.data.polygons:
        if p.index<3*n:p.material_index=1
        if 3*n<=p.index and p.index!=(len(idx)-1)*n:p.use_smooth=True
    Group('lens').bring(o)
def retainer():
    g=Group('collar');r=C['internal'];t=C['fillet'];h=C['width'];q=C['core']
    lathe(g,'Retaining shoulder',[(r,t),(r+t,0.),(q-.11,0.),(q,.11),(q,h-.083),(q-.083,h),(r+.10,h),(r,h-.10)],
          smoke,n=224,roll=.009)
    ridges(g,True)
    disk(g,'Witness edge',(0.,0.),r+.209,h-.005,h+.006,sleeved,.003,ri=r+.15,n=192)
    for i in range(2):
        phi=pi*i
        g.part('Clamp phase witness',((r+.64)*cos(phi),(r+.64)*sin(phi),h+.01),(.738,.114,.012),goldline,.003,r=(0.,0.,phi))
    if 'pad_radius'in C:
        for i in range(6):
            phi=math.radians(C['phase']+60.*i)
            x=C['pad_axis']*cos(phi);y=C['pad_axis']*sin(phi)
            disk(g,'Captive ferrule rim',(x,y),.316,h-.018,h+.016,satin,.009,ri=.217,n=34)
            disk(g,'Plug',(x,y),.212,h-.01,h+.017,anod,.007,n=30)
            disk(g,'Plunger socket',(x,y),.325,-.033,.012,inkmetal,.011,ri=.271,n=44)
            sphere(Group('pin'+str(i)),(0.,0.,0.),C['pad_radius'],contact)
def tools():
    for q in cfg['solid']:
        p=q['part'];k=q['n'];g=Group(p)
        drive=p.startswith('chuck')
        if q['kind']=='mesh':
            o=mesh('Watchmaker shank',q['v'],q['f'],satin if drive else navy)
            bevel(o,.104,3);link(o,p,Matrix(q['coord']))
        elif q['kind']=='box':
            p0=Matrix(q['coord']).translation
            g.part('PEEK insert',p0,np.asarray(q['half'])*2.,hard if drive else blank,.071)
        elif q['kind']=='sphere':
            sphere(g,Matrix(q['coord']).translation,q['half'][0],softskin,n=32,l=15)
        else:raise ValueError(k)
    for j,label in enumerate(('edge','chuck')):
        u=C['right']if j else C['left']
        theta=math.radians(C['rtheta']if j else C['ltheta'])
        axis=np.array([sin(theta),0.,cos(theta)])
        for i in range(2):
            sign=(C['rsign']if j else C['lsign'])*(1-2*i)
            g=Group(label+str(i))
            for h in (7.53,10.48):
                p=np.array(u)+axis*h+[0.,1.54*sign,0.]
                g.part('Jaw socket',p,(7.17,3.161,3.43),smoke if j else anod,.32,r=(0.,theta,0.))
            for k in (-1,1):
                p=np.array(u)+axis*9.+[k*1.91*cos(theta),3.26*sign,-k*1.91*sin(theta)]
                g.disc('Microcap',p,1.077,.414,inkmetal,.113,r=(pi*.5,0.,0.))
                g.disc('Micro socket',p+[0.,.21*sign,0.],.566,.069,groove,.015,n=6,r=(pi*.5,0.,0.))
def details():
    # Permanent table accessories outside the manipulation volume.
    g=Group(None)
    coat=paint('Etched serial strip',(.657,.662,.637),.483,.24,19,(.227,.54,.094),.009)
    anodized=paint('Black satin panel',(.028,.034,.039),.69,.23,7,depth=.017)
    offgray=paint('Reflection shield',(.167,.189,.208),.62,.43,9,(.173,.248,.027),.023)
    red=plain('Cinnabar lock stripe',(.408,.058,.017),.414,.158)
    # Flush clamp backgrounds attached along the T rail.
    plate=Group('barrel')
    h=18.-C['Z']
    plate.part('Legend',(0.,30.518,h+5.9),(84.,.195,8.51),smoke,.095)
    p=Group('barrel',(0.,30.63,h+5.9),(pi*.5,0.,pi))
    p.mark('OPTICS     /     25.4      MOUNT',(0.,0.,.06),3.42,paper)
    for y in (-40.,40.):
        p.disc('Nameplate rivet',(y,0.,.12),.74,.195,stainless,.025,n=24)
    for k0 in (-1,1):
        for k1 in (-1,1):
            x=k0*96.-4.
            y=k1*51.+1.
            # Only low-profile pieces around the base. Never alter the camera.
            plate.part('Shear clamp',(x,y,h+3.33),(16.,35.,6.66),anod,1.05)
            plate.part('Step shim',(x,y+k1*10.,h+7.05),(13.55,13.,1.01),satin,.203)
            plate.part('Strap clamp',(x,y-k1*7.2,h+10.69),(13.19,31.16,6.562),smoke,.619)
            plate.part('Foot',(x,y-k1*21.91,h+12.74),(11.24,5.27,2.04),smoke,.312)
            plate.part('Slot',(x,y,h+13.98),(7.11,10.21,.102),groove,.04)
            disk(plate,'Belleville washer',(x,y),5.49,h+13.971,h+14.86,satin,.105)
            disk(plate,'M6 mounting bolt',(x,y),4.67,h+14.7,h+18.66,inkmetal,.352)
            plate.disc('Deep hex',(x,y,h+18.672),2.703,.055,groove,.015,n=6,r=(0.,0.,k1+k0*.21))
            plate.disc('Machined well',(x,y,h+18.707),2.073,.029,anod,.004,n=6,r=(0.,0.,k1+k0*.21))
    for j in (-1,1):
        for k in (-1,1):
            x=399.+k*25.;y=j*140.
            # Repeatable registration lines in the breadboard top. Printed flat, not camera annotations.
            g.part('Registration divider',(x,y,18.016),(.231,7.1,.031),smoke,.006)
            g.part('Registration divider',(x,y,18.019),(7.1,.231,.031),smoke,.006)
    g.part('Bridge',(746.1,0.,171.),(20.,446.,93.),anodized,2.1)
    g.part('Panel inlet',(733.1,0.,171.),(8.,430.,78.),smoke,1.75)
    g.part('Panel face',(728.,0.,171.),(4.,422.,74.),offgray,.78)
    screen=Group(None,(725.91,0.,171.),(pi/2.,0.,-pi/2.))
    for s0 in (-1,1):
        for v in (-1,1):spot(screen,s0*201.1,v*28.16,0.,2.34,s0*.133)
    screen.part('Printed insert',(-82.,0.,.166),(184.,47.,.32),anodized,.11)
    screen.mark('TRANSMISSION    /    ALIGNMENT',(-82.,5.,.352),8.3,paper)
    screen.mark('OPTICAL  ASSEMBLY     •     1   INCH',(-82.,-7.74,.355),5.44,coat)
    for i in range(4):
        x=45.+i*39.
        disk(screen,'Switch seat',(x,4.),12.36,.01,.61,inkmetal,.08)
        disk(screen,'Pilot bezel',(x,4.),10.71,.43,1.15,satin,.12)
        disk(screen,'Indicator back',(x,4.),8.53,.91,1.57,smoke,.24)
        disk(screen,'Indicator',(x,4.),6.29,1.51,3.01,red if i==3 else bluegrey,.53)
        screen.mark(('A','B','C','D')[i],(x,-16.62,.31),5.8,inkmetal)
    for j in range(2):
        y=242.+j*38.
        # Fixed cable glands entering the enclosed service plinth.
        g.disc('Feedthrough',(737.,y,148.),9.31,37.,inkmetal,.41,n=40,r=(0.,pi/2,0.))
        g.disc('Cable nut',(728.,y,148.),11.49,6.71,satin,.39,n=6,r=(0.,pi/2,0.))
        g.disc('Grommet',(717.,y,148.),6.3,12.71,smoke,.39,n=32,r=(0.,pi/2,0.))
        g.bead('Grounding cable',[(714.,y,148.),(687.,y,148.),(671.-j*12.,y+16.,133.),
            (665.-j*12.,y+43.,77.),(667.-j*12.,y+73.,37.),(693.,y+94.,24.),(761.,y+119.,24.)],3.28,carbon)
    for h0 in (126.,132.):
        g.part('Light seal',(741.,-318.,h0),(30.,181.,2.6),inkmetal,.371)
    for y in (-370.,360.):
        g.part('Vertical guide',(747.,y,251.),(25.,29.,505.),anod,1.2)
        for j in (-1.,1.):g.part('Slot',(734.21,y+j*6.4,251.),(.711,3.57,490.),groove,.041)
    # Broad, low-frequency variation in roughness and subtle machining colours.
    for mat,freq,factor in ((iron,.011,.37),(navy,.053,.221),(satin,.067,.297),(bluegrey,.034,.224),(smoke,.285,.262)):
        nt=mat.node_tree;nodes=nt.nodes;wire=nt.links.new
        r=nodes.new('ShaderNodeTexNoise');r.inputs['Scale'].default_value=freq
        r.inputs['Detail'].default_value=6.;r.inputs['Roughness'].default_value=.68
        wire(nodes.new('ShaderNodeTexCoord').outputs['Object'],r.inputs['Vector'])
        m=nodes.new('ShaderNodeMixRGB');m.blend_type='MULTIPLY';m.inputs[0].default_value=factor
        base=nodes['Principled BSDF'].inputs['Base Color']
        if base.links:wire(base.links[0].from_socket,m.inputs[1])
        else:m.inputs[1].default_value=base.default_value
        wire(r.outputs['Fac'],m.inputs[2]);wire(m.outputs[0],base)
