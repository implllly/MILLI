"""Mechanical panel for the calibrated RGB pipeline. Everything uses millimetres in the live body frame."""
import math
def create(G):
    globals().update({k:v for k,v in G.items()if not k.startswith('_')})
    global C,cell,rinse,letter,deep,zinc,backing,contact,slide,led,window,leaf,armature,bootpad,clip,weather,seal,alloy2,relief,rim,ivory,liner,sapphire,amber2,black2,fog,white2,railtrim,rib,soft
    C=cfg['part']
    cell=paint('Grey PA6 with glass load',(.424,.42,.397),.448,.025,22,(1.,.55,.86),.0057)
    rinse=paint('Blue grey rear barrier',(.295,.32,.326),.426,.079,14,depth=.0073)
    letter=plain('Carbon transfer print',(.042,.043,.042),.622,.049)
    deep=plain('Socket recess',(.004,.0045,.005),.672,.048)
    zinc=paint('Zinc coated strip steel',(.479,.484,.479),.318,.829,9,(1.,.063,1.),.0092,True)
    backing=paint('Galvannealed backing',(.372,.386,.383),.417,.681,5.7,(.46,.14,1.),.012,True)
    contact=paint('Nickel plate',(.525,.536,.54),.245,.925,18,(.114,.221,.98),.0028)
    slide=paint('Yellow orange PA latch',(.884,.213,.013),.379,.031,17,depth=.006)
    led=plain('Unlit yellow PMMA',(.912,.608,.009),.185,.118)
    window=paint('Relay encapsulation',(.641,.675,.688),.348,.014,17,depth=.0034)
    leaf=paint('Beryllium bronze',(.51,.278,.084),.283,.749,12,(1.,.1,.17),.0054)
    armature=paint('Powder-coated ferrule',(.054,.061,.062),.362,.67,19,depth=.002)
    bootpad=paint('Bonded polyurethane pad',(.027,.034,.035),.583,.021,17,depth=.019)
    clip=paint('Pawl mould',(.371,.377,.37),.417,.018,20,depth=.0056)
    weather=paint('Grey insulated trunking',(.256,.29,.305),.43,.05,13,(1.,.6,1.),.012)
    seal=paint('Teal insulator',(.007,.235,.191),.378,.022,22,depth=.005)
    alloy2=paint('Satin turned fastener',(.286,.307,.315),.292,.916,8,(.172,.318,.97),.007)
    relief=plain('Plastic shadow',(.112,.123,.125),.53,.044)
    rim=paint('Bead blasted steel',(.34,.376,.39),.416,.861,18,(.1,.27,.37),.0052,True)
    ivory=paint('Blank marking strip',(.793,.778,.698),.596,.018,24,depth=.0031)
    liner=paint('Grey ESD nitrile',(.036,.052,.054),.68,.018,17,depth=.008)
    sapphire=paint('Powder blue ferrule',(.013,.165,.425),.396,.024,14,depth=.006)
    amber2=paint('Vinyl number band',(.884,.549,.028),.425,.016,14,depth=.003)
    black2=paint('Equipment wire PVC',(.013,.017,.017),.43,.012,6,depth=.008)
    fog=paint('Satin polycarbonate',(.481,.482,.453),.345,.066,28,depth=.0047)
    white2=paint('Grey white ID tubing',(.664,.657,.621),.537,.029,15,depth=.003)
    railtrim=paint('Graphite anodize',(.076,.096,.102),.353,.60,13,(1.,.18,.8),.005,True)
    rib=paint('Conductive acetal',(.074,.081,.086),.521,.056,15,depth=.004)
    soft=paint('Faded green ESD surface',(.037,.086,.077),.723,.021,9,(1.,.82,.56),.022,True)
    stand();controls()
    module(Group('base_relay'),5,True)
    for i in range(4):
        module(Group('fixture',(0.,-C['space']-3.1-6.25*i,0.)),4-i,False)
    for i in range(3):
        terminal(Group('fixture',(0.,C['space']+i*6.34+3.105,0.)),i+1)
    rail();trough();bench()
def update(req):return
class Group:
    def __init__(self,parent,offset=(0,0,0),euler=(0,0,0)):
        self.parent=parent;self.matrix=transform(offset,euler)
    def bring(self,o,at=(0.,0.,0.),r=(0.,0.,0.)):
        return link(o,self.parent,self.matrix@transform(at,r))
    def part(self,name,at,size,m,w=0.,r=(0.,0.,0.)):
        return self.bring(block(name,[d*.5 for d in size],m,w),at,r)
    def disc(self,name,at,ro,L,m,w=0.,ri=0.,n=48,r=(0,0,0)):
        return self.bring(wheel(name,ro,L*.5,m,w,ri,n),at,r)
    def mark(self,label,xyz,size,m=None,r=(0.,0.,0.),heavy=False):
        m=letter if m is None else m
        o=tag(I,label,(0,0,0),size,m,'axial',heavy)
        return self.bring(o,xyz,r)
    def bead(self,name,path,d,m,angular=False):
        return self.bring(curve(I,name,path,d,m,angular))
    def form(self,name,points,y,h,m,w=0.,holes=None):
        # Closed extruded XZ profile with outward normals. Holes are cut before dressing the edges.
        pts=list(points)
        if sum(x*v-u*z for (x,z),(u,v)in zip(pts,pts[1:]+pts[:1]))<0:pts.reverse()
        n=len(pts)
        verts=[(x,b,z)for b in (y,h)for x,z in pts]
        faces=[tuple(range(n)),tuple(reversed(range(n,n*2)))]
        for j in range(n):
            k=(j+1)%n;faces.append((j,j+n,k+n,k))
        o=mesh(name,verts,faces,m)
        if holes:
            for k,(x0,z0)in enumerate(holes):
                die=wheel('Terminal cutter',2.12,2.56,deep,n=40)
                die.location=(x0,0.,z0-.7)
                cut(o,die)
        if w:bevel(o,w,3)
        return self.bring(o)
def fast(g,x,y,z,r,orientation,kind=0):
    # Recess, washer and a slotted combi-drive screw.
    a=orientation
    g.disc('Cold head',(x,y,z-.28*r),r,.58*r,contact,.095*r,n=44)
    g.disc('Socket shadow',(x,y,z+.015*r),.489*r,.021*r,letter,n=12)
    for j in range(2):
        angle=a+j*pi/2.
        g.part('Slotted screw',(x,y,z+(.026+.005*j)*r),((1.783 if not j else .968)*r,.255*r,.025*r),deep,.016,(0.,0.,angle))
    if kind:g.disc('Lock washer',(x,y,z-.61*r),r*1.21,.165*r,alloy2,.04*r,ri=.80*r)
def controls():
    # Only the pad, backer and foot are rigidly attached to live moving bodies.
    for rec in cfg['solids']:
        n=rec['n'];p=rec['part'];at=Matrix(rec['coord'])
        if p.startswith('strip'):
            o=block(n,rec['half'],bootpad if n.startswith('grip')else armature,.167)
            link(o,p,at)
        elif p=='shoe' or n in ('keel','toe'):
            o=mesh(n,rec['v'],rec['f'],clip if p=='shoe'else cell)
            bevel(o,.061,3);link(o,p,at)
def markings(g,y,part):
    # On the negative Y face the original print faces the bottom edge of the mounting foot.
    neg=(pi/2,pi,0.)
    for z,t in [(6.74,'PLC   /   24 DC   /   21'),(10.1,'K%02d   ONE CHANGEOVER'%part),(14.1,'COIL   24 V    DC'),(17.05,'RELAY   6.2 mm'),(20.5,'INTERFACE MODULE')]:
        g.mark(t,(-.4,-y-.014,z),2.39 if z<11 else 1.95,letter,neg)
    for x,z,k in [(-33.8,7.8,'NC  12'),(-26.5,28.5,'NO  14'),(-19.6,49.2,'COM  11'),(26.6,49.2,'A2 -'),(33.3,28.5,'A1 +')]:
        sign=1 if x>0 else -1
        g.mark(k,(x,-y-.017,z),1.99,letter,neg)
        o=x-3.91*sign
        g.bead('Terminal symbol',[(x+2.91*sign,-y-.035,z-1.82),(o,-y-.035,z-1.82),(o,-y-.035,z-4.36)],.082,letter,True)
        g.disc('Terminal mark',(x+2.96*sign,-y-.039,z-1.82),.57,.026,letter,ri=.398,n=20,r=(pi/2,0,0))
    for z in [28.,31.42]:
        g.mark('LOT    47  08   /  %02d'%part if z<30 else 'DISCONNECTED',(-2.,-y-.016,z),1.87,letter,neg)
    g.mark('K%02d'%part,(-4.,y+.016,33.),6.62,relief,(pi/2,0,pi))
    for u in (-8.16,10.83):
        g.disc('Mould relief',(u,y+.008,12.75),1.03,.022,rinse,ri=.843,n=20,r=(pi/2.,0,0))
def diode(r=1.393,n=36,m=12):
    # Explicit triangles. UV sphere operators may generate alternative diagonals on process restart.
    verts=[(0.,0.,r)];faces=[]
    for k in range(1,m):
        a=math.pi*k/m
        for i in range(n):
            t=2.*math.pi*i/n
            verts.append((r*math.sin(a)*math.cos(t),r*math.sin(a)*math.sin(t),r*math.cos(a)))
    south=len(verts);verts.append((0.,0.,-r))
    for i in range(n):
        j=(i+1)%n
        faces.append((0,i+1,j+1))
        for k in range(m-2):
            u,v=k*n+1+i,k*n+1+j
            faces.extend(((u,u+n,v+n),(u,v+n,v)))
        faces.append((south,south-n+j,south-n+i))
    obj=mesh('Indicator off',verts,faces,led)
    for poly in obj.data.polygons:poly.use_smooth=True
    return obj
def module(g,index,live=False):
    y=C['width']*.5 if live else 3.1
    # The side silhouette was read at the terminal, ejector and mould landmarks.
    from .outline import BASE_SECTION,LEVER
    profile=BASE_SECTION
    holes=[(x,z)for x,z,t in cfg['terminals']]
    g.form('Unpowered base K%02d'%index,profile,-y,y,cell,.145,holes)
    # Shuttered screw wells and the stepped jumper cutouts.
    for j,(x,z,t) in enumerate(cfg['terminals']):
        g.disc('Cavity',(x,0.,z-2.79),2.093,.68,deep,.008,n=40)
        g.disc('Mould draft',(x,0.,z-.99),2.114,1.82,rinse,.032,1.936,n=40)
        g.disc('Lead-in',(x,0.,z-.069),2.236,.15,fog,.024,2.104,n=40)
        fast(g,x,0.,z-1.24,1.832,.84*index+j*1.17)
        side=1 if x>0 else -1
        g.mark(t,(x+side*3.021,0.,z+.022),1.768 if len(t)>2 else 2.032,letter,(0,0,pi/2))
        level=z-5.71
        outer=(-39.,-32.15,-25.6,32.82,39.74)[j]
        g.part('Side wire port',(outer+.01*side,0.,level),(.04,3.68,4.41),relief,.012)
        g.part('Wire throat',(outer+.036*side,0.,level),(.04,3.005,3.45),deep,.01)
        g.part('Clamp face',(outer+.06*side,0.,level+.714),(.02,2.69,.687),alloy2)
    for i,(a,z)in enumerate([(-26.28,17.31),(-19.81,38.39),(26.38,38.33),(33.62,17.91)]):
        g.part('Insert slot',(a,0,z),(7.88,4.46,1.595),relief,.296)
        g.part('Busbar',(a,0,z+.088),(6.49,4.83,.972),contact,.132)
        g.part('Jumper port',(a,0,z+.15),(4.18,4.95,.801),deep,.154)
        for r in (-1.,1.):g.part('Clamp spring',(a+r*1.192,0.,z+.235),(.216,5.01,.544),leaf,.041)
    # Relay insert, small terminal bridge and the permanent orange release mechanism.
    g.part('Relay skirt',(2.17,0.,65.01),(25.696,2*y-.845,.65),letter,.105)
    g.part('Relay shell',(2.225,0.,72.75),(25.812,2*y-.238,15.35),window,.338)
    for x in [-6.,10.16]:
        g.part('Catch recess',(x,0.,65.34),(1.21,2*y-.173,.46),fog,.072)
    g.form('Release teeth',LEVER,-y+.036,y-.036,slide,.181)
    for sign in (-1,1):
        g.disc('Axle',( -12.83,sign*(y-.011),63.23),1.071,.082,deep,.017,n=36,r=(pi/2,0.,0.))
        g.disc('Retaining pin',(-12.83,sign*(y+.014),63.23),.91,.088,slide,.045,n=36,r=(pi/2,0.,0.))
    g.part('Status',(20.98,0.,79.42),(11.56,2*y-.068,2.18),cell,.223)
    g.disc('Dark indicator socket',(22.48,0.,80.527),1.53,.11,relief,w=.038)
    g.mark('24 V',(18.24,0.,80.538),1.97,letter,(0.,0.,pi/2))
    for i in (0,1):
        g.part('DC symbol',(16.307+i*.358,0.,80.540),(.143,2.922,.022),letter)
    if cfg.get('profile')=='mould-2':
        obj=diode()
    else:
        b.ops.mesh.primitive_uv_sphere_add(segments=36,ring_count=12,radius=1.393)
        obj=b.context.object;obj.name='Indicator off'
        apply(obj,led)
        for poly in obj.data.polygons:poly.use_smooth=True
    g.bring(obj,(22.48,0.,80.25))
    # Engraved, unique cross references on the installed devices and the incoming part.
    g.part('Inspection white strip',(1.93,0.,80.488),(17.46,4.76,.112),ivory,.049)
    g.mark('-K%02d'%index,(1.93,0.,80.557),4.166,letter,(0.,0.,pi),True)
    for a in (-9.01,12.77):
        g.part('Mould line',(a,0.,80.432),(.147,4.925,.019),fog)
    if live or index in (1,4):markings(g,y,index)
    if not live:
        g.form('Rear clip',[(-20.42,.25),(-17.84,.25),(-17.84,-1.09),(-15.57,-1.8),(-16.6,-3.15),(-20.42,-3.15)],-2.83,2.83,cell,.1)
        g.form('Pull recess',[(18.21,6.32),(19.82,6.32),(20.94,-4.74),(37.46,-4.74),(36.9,4.),(38.45,4.),
            (40.11,-4.6),(38.66,-5.99),(19.57,-5.99),(18.37,-4.8)],-2.82,2.82,clip,.12)
        g.form('Catch',[(16.3,-1.36),(19.8,-.71),(19.83,-4.52),(18.86,-4.56)],-2.77,2.77,clip,.063)
def rail():
    g=Group('fixture')
    # One unbroken drawn profile including the bends. The cross section is an open hat.
    sections=dict(cfg['rail_profile'])
    s0=sections['web']
    a=[s0[1]]+[sections['Rb%02d'%j][2]for j in range(12)]+[sections['Rwall'][2]]
    z=[s0[2]]+[sections['Rb%02d'%j][1]for j in range(12)]+[sections['Rwall'][3]]
    a+=[sections['Rb%02d'%j][0]for j in reversed(range(12,24))]
    z+=[sections['Rb%02d'%j][3]for j in reversed(range(12,24))]
    side=a+sections['Rlip'][4:0:-1]+z[::-1]
    mirror=lambda u:[(-x,h)for x,h in u[::-1]]
    half=C['span']/2.
    g.form('Rolled NS35 steel',a+sections['Rlip'][4:0:-1]+z[::-1]+mirror(z[::-1])+mirror(sections['Rlip'][4:0:-1])+mirror(a),-half,half,zinc,.013)
    for side in (-1,1):
        y=side*(half-7.5)
        fast(g,0.,y,-C['rise']+C['steel']+2.4,3.962,.48+side,1)
    g.mark('NS 35  /  7.5     Zn     EN',(-8.16,0.,-C['rise']+C['steel']+.017),2.188,relief,(0.,0.,-pi/2))
    y=C['bay']
    # A datum marked on the mounting plate and a stamped index in the channel.
    for side in (-1.,1.):
        for j in range(-3,4):
            length=5.2 if j==0 else 2.56
            g.part('Scribed index',(5.4*side,y+j*6.25,-C['rise']+C['steel']+.023),(length,.24,.019),letter)
        g.part('Datum',(side*31.26,y,-C['rise']+.073),(21.3,.453,.089),letter)
        g.part('Locator body',(side*45.3,y,-C['rise']+.392),(14.,23.,.856),relief,.34)
        g.part('Locator print',(side*45.3,y,-C['rise']+.921),(12.77,21.75,.244),ivory,.06)
        g.mark('-K05',(side*45.3,y,-C['rise']+1.05),5.352,letter,(0.,0.,pi/2*side),True)
        g.part('Service mark',(side*39.47,y,-C['rise']+1.05),(.714,21.,.055),slide)
def terminal(g,index):
    # Separate terminal row with marker strip, release buttons and two recessed entries.
    y=3.03
    prof=[(-25.4,1.1),(-25.4,21.),(-21.1,24.6),(-20.11,31.),(-12.42,31.),(-9.82,35.02),(-4.5,35.02),
          (-4.5,33.48),(4.5,33.48),(4.5,35.02),(9.82,35.02),(12.42,31.),(20.11,31.),(21.1,24.6),(25.4,21.),(25.4,1.1),
          (19.44,-2.9),(18.53,-2.9),(18.53,0.),(-18.53,0.),(-18.53,-2.9),(-19.44,-2.9)]
    m=rinse if index!=3 else sapphire
    g.form('Through terminal',prof,-y,y,m,.212,[(-16.18,31.),(16.18,31.)])
    for side in (-1,1):
        x=side*16.18
        g.disc('Screw well',(x,0,29.23),2.083,2.6,armature,.113,1.64,n=32)
        g.disc('Clamp',(x,0,28.43),1.86,.81,deep,n=24)
        g.part('Push button',(side*7.26,0.,35.18),(4.15,4.7,.61),slide,.228)
        g.part('Screwdriver slot',(side*7.26,0.,35.49),(.84,3.26,.036),relief,.015)
        g.part('Latch',(side*20.62,0.,-2.71),(8.27,4.63,1.32),m,.12)
    g.part('Marker holder',(0,0,35.03),(8.64,5.61,2.64),cell,.27)
    g.part('Terminal marker',(0,0,36.64),(7.9,5.92,.779),ivory,.11)
    g.mark(str(20+index),(0.,0.,37.04),4.39,letter,(0,0,pi))
def stand():
    g=Group('fixture')
    for t in cfg['solids']:
        if t['part']!='fixture':continue
        n=t['n'];M=Matrix(t['coord'])
        if n=='panel':mat=backing;w=.68
        elif n.startswith('foot'):mat=railtrim;w=.92
        elif n.startswith('nest'):
            mat=rib;w=.257
            if n=='nest_flat':mat=railtrim;w=1.5
            if n.startswith('nest_land'):mat=bootpad;w=.09
            if n.startswith('nest_fence'):mat=fog;w=.27
            if n.startswith('nest_end'):mat=alloy2
        else:continue
        link(block(n,t['half'],mat,w),'fixture',M)
    for i,side in enumerate((-1.,1.)):
        r=Group('fixture',(0.,83.*side,0.))
        r.part('End bracket',(0.,0.,11.54),(45.85,9.92,22.97),rinse,.82)
        r.part('Bridge clamp',(0.,0.,25.04),(32.25,9.74,6.1),cell,.447)
        r.part('Hex recess',(0.,0.,28.124),(9.73,8.38,.203),relief,.092)
        fast(r,0.,0.,28.794,3.28,.42*side,0)
        for x in (-17.,17.):
            r.part('Foot clamp',(x,0,-1.3),(6.59,9.,2.39),rinse,.322)
            r.part('End bar',(x,0.,24.466),(3.78,8.02,3.92),weather,.292)
            for j in range(4):r.part('Bracket facet',(x*.61,5.06*side,7.87+j*3.21),(20.,.24,1.2),cell,.071)
    x,y,z=C['source'];h=-C['rise']
    for j in range(4):
        a=x+36.43*(1-2*(j//2));k=y+18.72*(1-2*(j%2))
        g.disc('Feed socket',(a,k,h+.031),3.77,.117,deep,.034)
        fast(g,a,k,h+.62,2.74,j*.85)
    g.part('Tray reference',(x,y+18.21,h+.194),(41.93,10.6,.397),rim,.181)
    g.part('Tray tape',(x,y+18.21,h+.481),(40.75,9.24,.188),ivory,.082)
    g.mark('K  /  6.2    IN',(x,y+18.21,h+.586),4.734,letter,(0,0,pi),True)
    for side in (-1,1):
        g.part('Inset channel',(x+side*17.,y-19.,h+.062),(17.,1.67,.093),deep,.035)
        g.part('Chamfer',(x+side*17.,y-19.3,h+.112),(16.52,.792,.065),rinse)
    g.mark('05',(x,y-18.83,h+.02),6.93,silk,(0,0,pi))
def trough():
    h=-C['rise']
    for side in (-1,1):
        g=Group('fixture',(69.525*side,0,0))
        g.part('Cable trough',(0.,0.,h+1.06),(22.35,238.,2.12),weather,.3)
        for sgn in (-1.,1.):
            g.part('Slotted wall base',(sgn*10.31,0.,h+4.7),(1.62,238.,8.4),weather,.19)
            for j in range(30):
                ty=-115.+7.93*j
                g.part('PVC finger',(10.32*sgn,ty,11.723),(1.614,4.824,23.63),weather,.306)
                g.part('Closure catch',(sgn*10.12,ty,23.57),(1.938,5.474,2.68),weather,.282)
            g.part('Duct lip',(10.226*sgn,0.,24.36),(1.79,237.87,2.71),weather,.19)
        if side==1:
            g.part('Flush duct lid',(0.,0.,25.14),(22.734,238.,1.53),rinse,.52)
            for k in (-74.,69.):
                g.part('Lid designation',(0,k,25.946),(11.,39.,.139),ivory,.054)
                g.mark('X3  /  OUT' if k>0 else 'K1  /  CTRL',(0.,k,26.023),4.87,letter,(0.,0.,-pi/2))
        else:
            # The routing channel is outside the open assembly bay. Existing wires
            # are disconnected and retained entirely within the keep-out envelope.
            colors=(black2,sapphire,black2,liner,sapphire,black2,black2,white2,sapphire)
            for k,mat in enumerate(colors):
                step=(k%3-1)*4.43
                offset=(k//3)*4.09+5.1
                points=[(step+1.28*sin(.042*v+.95*k),v,offset+1.381*math.sin(k+v*.043))for v in [-116.,-84.,-45.,-12.,17.,48.,88.,116.]]
                g.bead('Existing harness',points,1.43,mat)
                for i in (-1.,1.):
                    x,y,z=points[-1 if i>0 else 0]
                    g.disc('Ferrule insulation',(x,y,z),1.748,4.,white2,w=.14,n=18,r=(pi/2,0.,0.))
                    g.disc('Insulated tip',(x,y+i*2.,z),1.03,.21,deep,n=16,r=(pi/2,0.,0.))
            for t in (-72.,5.,69.):
                g.part('Lacing band',(0.,t,18.209),(17.,2.79,1.137),blackstrap,.532)
                g.part('End keeper',(6.81,t,18.98),(3.62,3.35,2.38),black2,.32)
        for v in (-79.,79.):fast(g,0.,v,h+3.13,3.21,v/24.,1)
def bench():
    # Worn ESD surface and backing-plate mounting hardware.
    box(I,'Discharge mat',(404.,0.,1.),(584.,877.,2.),soft,1.)
    edge=plain('Mat edge line',(.127,.188,.159),.72,.06)
    for i,t in enumerate((-.5,.5)):
        y=t*676.
        for k in range(2):box(I,'Edge seam',(404.,y+k*3.,2.01),(533.,.56,.018),edge)
        for j in range(9):
            x=240.+j*43.
            box(I,'Assembly datum',(x,y-6.,2.01),(.32,5.,.016),edge)
    g=Group('fixture')
    h=-C['rise']
    for j in range(4):
        x,y=67.*(1-2*(j//2)),124.1*(1-2*(j%2))
        g.disc('Corner hole',(x,y,h+.012),2.84,.044,deep)
        fast(g,x,y,h+.954,2.49,j*.75,1)
    for side in (-1,1):
        for i in range(3):
            x=side*(25.+i*8.75)
            for sign in (-1.,1.):
                g.disc('Punch rim',(x,sign*119.,h+.014),2.26,.075,rim,.03,ri=1.96)
                g.disc('Slot shadow',(x,sign*119.,h+.01),1.946,.035,armature)
        g.part('Service label',(0.,side*116.8,h+.22),(32.3,14.125,.352),ivory,.143)
        g.mark('TB-08' if side>0 else 'R2',(0.,side*116.8,h+.417),7.21,letter,(0,0,pi if side<0 else 0.))
