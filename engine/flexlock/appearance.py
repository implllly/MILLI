"""AC-One flex-cable rework pallet. CPU Cycles. Optical trim on solved mechanical bodies only."""
def create(G):
    globals().update({k:v for k,v in G.items()if not k.startswith('_')})
    global Cfg,mask,edgecore,traces,ceramic,latch,tin,alumina,rubber,anod,frame,ssgold,blackbraid,steel,peel,mat,plating,pvc,palegray,laser,foil,cyanpet,inlay,sidewall,boots
    Cfg=cfg['part']
    mask=paint('Petrol solder mask',(.015,.117,.085),.351,.147,31,(.86,.94,1.),.002)
    traces=paint('Copper under resist',(.027,.163,.107),.285,.252,31,(.65,.94,1.),.0012)
    edgecore=paint('FR4 laminate',(.319,.293,.151),.522,.04,11,depth=.007)
    ceramic=paint('Ivory LCP',(.715,.689,.59),.294,.049,24,depth=.0022)
    latch=paint('Charcoal actuator',(.019,.013,.011),.257,.016,27,depth=.0021)
    tin=paint('Lead free solder',(.544,.557,.568),.248,.885,18,(.41,.63,1.),.003)
    plating=paint('Hard gold contact',(.774,.443,.115),.223,.928,22,(.12,1.,.26),.0019)
    alumina=paint('Tool collar',(.447,.414,.349),.41,.055,19,depth=.004)
    rubber=paint('Static safe silicone',(.063,.069,.072),.675,.012,17,depth=.0065)
    anod=paint('Bead blasted tool alloy',(.094,.115,.126),.413,.71,11,(.27,1.,1.),.008,True)
    frame=paint('Clear anodized tooling plate',(.408,.435,.466),.301,.735,16,(.073,.24,.89),.005,True)
    ssgold=paint('Rolled brass',(.385,.226,.095),.368,.781,13,depth=.004)
    blackbraid=paint('Graphite oxide',(.036,.039,.043),.442,.372,17,depth=.0068)
    steel=paint('Stainless steel comb',(.391,.419,.462),.294,.911,18,(.105,.68,1.),.0026)
    peel=plain('Ivory translucent coverlay',(.67,.661,.529),.34,.018)
    peel.node_tree.nodes['Principled BSDF'].inputs['Transmission Weight'].default_value=.235
    mat=paint('Grounded ESD bench liner',(.064,.132,.145),.763,.025,7,depth=.055)
    foil=paint('Traces through white PET',(.457,.425,.335),.38,.12,17,(.15,.74,.63),.0012)
    pvc=paint('Laminate cream',(.709,.704,.635),.381,.016,38,depth=.001)
    palegray=plain('Screen print',(.689,.725,.691),.46,.055)
    laser=plain('Laser etching',(.283,.308,.309),.402,.26)
    cyanpet=paint('Blue PET reinforcement',(.015,.097,.41),.297,.015,12,(.34,.88,.66),.0019)
    inlay=plain('Machine shadow',(.005,.007,.009),.47,.06)
    sidewall=paint('Graphite acetal',(.038,.046,.052),.574,.026,17,depth=.008)
    boots=paint('Orange ESD handle',(.423,.104,.022),.437,.031,10,depth=.008)
    box(I,'ESD bench liner',(404.,0.,1.),(584.,877.,2.),mat,1.31)
    for item in cfg['solids']:skin(item)
    board();ribbon();fine();attachments();table_marks();workbench()
def skin(t):
    n=t['n'];h=t['half'];p=t['part'];a=t['kind'];M=Matrix(t['coord'])
    if n in ('pcb','driver','header','port')or n.startswith(('bypass','screw')):return
    if p=='dock':
        T=R@M;p=None;u=ceramic;bvl=.044
        if n.startswith('stand'):u=ssgold;bvl=.14
        if n.startswith(('tail','ankle')):u=tin;bvl=.033
        if n=='pallet':u=frame;bvl=.99
        if n=='feeding':u=anod;bvl=.53
        if n in ('ledge','lip','deck'):u=sidewall;bvl=.087
        if n.startswith('fence'):u=alumina;bvl=.106
    elif p=='lever':
        T=M;u=latch;bvl=.043 if n!='cam'else .008
    elif p=='spatula':
        T=M;u=steel;bvl=.103
        if n in ('spine','brace'):u=anod;bvl=.21
        if n.startswith(('stem','bottom')):u=steel;bvl=.038
        if n=='edge':u=alumina;bvl=.006
        if n=='socket_handle':u=blackbraid;bvl=.77
    else:
        T=M;u=anod;bvl=.124
        if n.startswith(('stalk','nose')):u=steel;bvl=.084
        if n.startswith('pad'):u=rubber;bvl=.041
    if a=='box':o=block(n,h,u,min(bvl,min(h)*.51))
    elif a=='cylinder':o=wheel(n,h[0],h[1],u,bvl,n=48)
    elif a=='capsule':
        o=wheel(n,h[0],h[1],u,0,n=36)
        for sg in (-1,1):
            b.ops.mesh.primitive_uv_sphere_add(segments=24,ring_count=12,radius=h[0])
            link(apply(b.context.object,u),p,T@transform((0.,0.,h[1]*sg)))
    elif a=='mesh':o=bevel(mesh(n,t['v'],t['f'],u),bvl,3)
    else:raise ValueError(n)
    link(o,p,T)
def dyn(bod,n,x,d,m,w=.01,r=(0.,0.,0.)):
    return link(block(n,[v*.5 for v in d],m,w),bod,transform(x,r))
def button(parent,n,x,r,h,m,w=.015,rot=(0.,0.,0.),count=32):
    return link(wheel(n,r,h*.5,m,w,n=count),parent,transform(x,rot))
def head_at(p,x,y,r,base,z=0.,angle=0.):
    cylinder(p,'Steel washer',(x,y,z+.123),r*1.17,.246,steel,w=.06,k=48)
    cylinder(p,'Satin screw',(x,y,z+.87),r,1.29,base,w=.245,k=48)
    cylinder(p,'Bit lead',(x,y,z+1.521),r*.51,.025,shadow_metal(),w=.007,k=6)
    cylinder(p,'Bits',(x,y,z+1.536),r*.42,.016,inlay,w=.006,k=6)
def shadow_metal():return blackbraid
def board():
    box(R,'Glass weave',(15.10,0.,-.8),(39.8,48.,1.54),edgecore,.17)
    box(R,'Resist',(15.10,0.,-.032),(39.8,48.,.064),mask,.031)
    box(R,'Resist back',(15.10,0.,-1.574),(39.8,48.,.052),mask,.024)
    for x in (.12,30.):
        for y in (-19.6,19.6):
            cylinder(R,'Exposed stand land',(x,y,.009),3.01,.018,plating,w=.002,k=48)
            head_at(R,x,y,2.3,steel)
    def trace(path,w=.065):
        for (x,y),(u,v)in zip(path,path[1:]):
            L=math.hypot(u-x,v-y)
            box(R,'Buried track',((x+u)*.5,(y+v)*.5,.005),(L+w*.5,w,.010),traces,.004,(0.,0.,math.atan2(v-y,u-x)))
    def via(x,y):
        cylinder(R,'Via rim',(x,y,.011),.21,.021,traces,w=.005,k=16)
        cylinder(R,'Hole',(x,y,.0225),.103,.005,inlay,k=16)
    for i in range(12):
        y=-2.75+.5*i;v=1.27*y
        box(R,'SMT pad',(5.05,y,.030),(1.32,.313,.060),plating,.021)
        box(R,'Solder meniscus',(5.29,y,.089),(.61,.317,.172),tin,.071)
        x=7.2+.13*min(i,11-i)
        trace([(5.57,y),(x,y),(x+abs(v-y),v),(11.54,v)],.128)
        if i in(1,5,9):via(9.7,v)
    for sign in (-1,1):
        box(R,'Hold down land',(1.05,sign*4.65,.021),(2.53,1.22,.043),plating,.02)
        box(R,'Hold down joint',(1.05,sign*4.90,.107),(2.14,.66,.17),tin,.08)
    for side in (-1,1):
        for sel in (0,1):
            for j in range(12):
                x=side*5.23;y=.685*(j-5.5)
                if sel:x,y=y,x
                x+=16.75
                def leg(n,lev,d1,d2,d3,material,w):
                    size=[d1,d2,d3]if not sel else [d2,d1,d3]
                    box(R,n,(x,y,lev),size,material,w)
                leg('Lead land',.026,1.34,.36,.052,plating,.023)
                leg('IC foot',.108,1.15,.299,.165,tin,.066)
                leg('Shoulder',.357,.297,.261,.438,steel,.045)
                tx=x if sel else x-side*.27;ty=y-side*.27 if sel else y
                box(R,'Gull wing',(tx,ty,.526),(.266,.79,.115)if sel else (.79,.266,.115),tin,.037)
    box(R,'Controller',(16.75,0.,.709),(9.5,9.5,1.102),ins,.176)
    cylinder(R,'Pin one',(13.,-3.7,1.264),.39,.016,shade,w=.007)
    for n,x,size in [('IMX   CTRL',15.76,1.12),('BRIDGE',17.05,.804),('U1  2638',18.17,.734)]:
        tag(R,n,(x,.0,1.269),size,laser,'top')
    for i in range(6):
        for j in (0,1):
            x=11.47+2.54*i;y=14.27+j*2.54
            box(R,'Header insulator',(x,y,1.24),(2.51,2.51,2.48),ins,.27)
            box(R,'Header pin',(x,y,5.13),(.635,.635,6.04),plating,.088)
            v=8.22+i*.32
            trace([(x,y),(x,v),(x+1,v-1),(x+1,6.5)])
            via(x+1,6.5)
    for i in range(4):
        y=-10.+i*2.3
        for k in(-1,1):
            box(R,'Bypass terminal',(7.09+k*.69,y,.358),(.38,.72,.716),tin,.072)
            trace([(7.09+k*.69,y),(7.09+k*.69,y-.79),(7.59+k*.69,y-1.29)])
            via(7.59+k*.69,y-1.29)
        box(R,'Ceramic cap',(7.09,y,.405),(1.17,.705,.727),ssgold,.082)
    box(R,'Connector shroud',(31.85,-7.,1.745),(9.68,9.57,3.41),shell,.29)
    for i in (-1,1):
        box(R,'Retention window',(31.6,-7.+i*2.46,3.459),(2.05,1.14,.021),shade,.01)
        box(R,'Crimp',(31.52,-7.+i*2.46,3.479),(1.76,.85,.047),steel,.016)
    for k in range(8):
        y=-10.5+k
        box(R,'Back contact',(26.94,y,.238),(1.38,.39,.436),tin,.063)
        trace([(26.8,y),(25.59,y),(23.1,y+2.49),(22.311,y+2.49)])
    for i in range(4):
        y=8.+i*2.3
        cylinder(R,'Test point',(2.35,y,.023),.66,.046,plating,w=.014)
        trace([(2.35,y),(4.+i*.65,y),(5.20+i*.65,y-1.2)])
        via(5.20+i*.65,y-1.2)
    for n,x,y,sz in [('J1',.93,-6.8,1.22),('12',4.98,4.35,.91),('1',5.0,-4.28,.91),
              ('FLEX   I/O',.02,10.71,1.03),('U1',16.7,-6.98,1.07),('C4',4.75,-10.,.97),
              ('J2',9.1,15.41,1.02),('GND',7.97,18.7,.91),('5V',7.85,12.62,.97),
              ('SENSOR BRIDGE   /   REV C',22.76,-15.7,1.13),('DATA',31.,.06,1.22),('PB    12-F',10.,-18.24,1.18)]:
        tag(R,n,(x,y,.022),sz,palegray,'top')
    for x,y in [(3.,-14.1),(31.8,10.2)]:
        cylinder(R,'Fiducial annulus',(x,y,.012),1.25,.023,mask,w=.01)
        cylinder(R,'Fiducial',(x,y,.032),.585,.035,plating,w=.016)
def ribbon():
    c=Cfg;w=c['width'];v=c['reinforced'];h=c['thickness'];fr=c['exposed']
    # White insulation over the plated conductors. A blue stiffener identifies the back.
    dyn('ribbon','Reinforcement',(-v*.5,0,h*.5-.094),(v,w,.188),cyanpet,.029)
    rho=h-.188-c['plate'];z=-h*.5+c['plate']
    dyn('ribbon','Polyester adhesive',(-v*.5,0,z+rho*.5),(v,w,rho),pvc,.009)
    dyn('ribbon','Film',(-(v+fr)*.5,0,-h*.5+c['plate']*.5),(v-fr,w,c['plate']),peel,.005)
    for i in range(12):
        y=i*.5-2.75
        dyn('ribbon','Plated conductor',(-fr*.5,y,-h*.5+c['plate']*.5),(fr,.3,c['plate']),plating,.009)
    dyn('ribbon','Insertion line',(-3.39,0,h*.5+.003),(.142,w,.006),palegray,.001)
    for i in range(3):dyn('ribbon','Witness mark',(-4.12-i*.174,-2.6,h*.5+.003),(.14,.19+i*.23,.006),palegray,.001)
    # Full tail profile is regenerated from deformed segment boundaries. No cosmetic path animation.
    global membranes
    membranes=[]
    def skin_item(n,y,span,z,thick,material):
        pts=[(0,dy,dz)for dy,dz in [(y-span*.5,z-thick*.5),(y-span*.5,z+thick*.5),(y+span*.5,z+thick*.5),(y+span*.5,z-thick*.5)]]
        sides=[(0,3,2,1)]
        for j in range(c['beams']):
            for t in range(4):
                ll=j*4+t;rr=j*4+(t+1)%4
                sides.append((ll,rr,rr+4,ll+4))
        sides.append(tuple(c['beams']*4+i for i in range(4)))
        o=mesh(n,pts*(c['beams']+1),sides,material)
        membranes.append((o,[Vector(q)for q in pts]))
    skin_item('Tail jacket',0,w,-.022,.101,pvc)
    for i in range(12):skin_item('Parallel laminated copper',i*.5-2.75,.292,.044,.031,foil)
    skin_item('Top film',0,w,.066,.013,peel)
def update(req):
    pts=req['transforms'];c=Cfg;L=c['segment']
    links=[Matrix(pts['pet%02d'%i])for i in range(c['beams'])]
    for o,quad in membranes:
        for j in range(len(links)+1):
            for k,q in enumerate(quad):
                right=links[j]@q if j<len(links)else None
                left=links[j-1]@(q-Vector((L,0,0)))if j else None
                p=(left+right)*.5 if 0<j<len(links)else left if right is None else right
                o.data.vertices[j*4+k].co=p
        o.data.update()
def fine():
    for i in range(12):
        y=-2.75+i*.5
        if i==Cfg['missing']:continue
        bodyname='spring%02d'%i
        button(bodyname,'Plated crown',(0.,0.,0.),.137,.162,plating,.038,(pi*.5,0.,0.))
        dyn(bodyname,'Spring root',(.413,0,-.101),(.949,.197,.076),plating,.026,(0,.235,0))
        dyn('lever','Mould rib',(-1.35,y,.494),(.914,.146,.043),latch,.021,(0,.17,0))
        box(R,'Contact window',(3.908,y,1.999),(.994,.211,.007),inlay,.003)
        box(R,'Tin glint',(4.18,y,2.004),(.45,.13,.008),tin,.002)
    for j in (-1,1):
        button('lever','Pin end',(0.,4.185*j,.0),.195,.08,tin,.016,(pi*.5,0.,0.))
        box(R,'Ground clip',(2.865,4.*j,2.013),(.245,.414,.045),tin,.014)
    for x in (-.768,-.593,-.418,-.243):
        dyn('lever','Thumb surface',(x-2.0,.0,.654),(.068,5.92,.031),latch,.014)
    for y in (-2.17,2.17):
        cylinder(R,'Pin mould mark',(3.025,y,2.004),.191,.013,ceramic,w=.006)
def attachments():
    c=Cfg
    for i,v in enumerate((-1,1)):
        name='tweezer%d'%i
        for z in (c['hl']-6.04,c['hl']-1.67):
            button(name,'Clamp bolt',(-c['spread'],c['side']-v*3.66,z),1.175,.32,steel,.084,(pi/2,0.,0.))
            button(name,'Hex tooling',(-c['spread'],c['side']-v*3.842,z),.62,.06,inlay,.018,(pi/2,0.,0.),6)
        for z in (2.48,c['hl']-10.):
            button(name,'Dowelling',(.0,-v*2.966,z),.686,.104,blackbraid,.037,(pi/2,0,0))
        button('spatula','Fork pin',(.0,6.638*v,6.1),.597,.143,blackbraid,.037,(pi/2,0.,0.))
        button('spatula','Fork bushing',(.0,6.709*v,6.1),.436,.054,steel,.016,(pi/2,0.,0.))
    for z in (c['hr']+4.,c['hr']+10.):
        dyn('spatula','Grip collar',(c['back'],c['other'],z),(8.3,8.25,1.87),boots,.49)
    if c['other']:
        for v in (.126,.81):
            button('spatula','Frame seat',(c['back']*v,c['other']*v,c['hr']-5.47),1.72,.152,steel,.062)
            button('spatula','Frame hex',(c['back']*v,c['other']*v,c['hr']-5.39),.99,.032,blackbraid,.009,count=6)
        for y in (-5.45,5.45):
            button('spatula','Edge seat',(0,y,c['hr']-5.38),.812,.326,steel,.047)
            button('spatula','Seat',(0,y,c['hr']-5.211),.411,.029,blackbraid,.014,count=6)
def table_marks():
    c=Cfg
    a=10.-c['Z']
    for x in (-81.,-35.,3.,44.):
        for y in (-34.,34.):
            cylinder(R,'Shoulder seat',(x,y,a+.012),3.664,.024,anod,w=.009,k=48)
            head_at(R,x,y,2.61,steel,a+.019)
    for x in (-69.,-51.,-12.,11.,28.):
        for y in (-33.,33.):
            cylinder(R,'Attachment bore',(x,y,a+.006),1.93,.014,inlay,w=.004,k=32)
            cylinder(R,'Shoulder chamfer',(x,y,a+.029),2.39,.045,steel,ri=1.88,w=.019,k=32)
    tag(R,'JIG    06',(-73.,-21.,a+.01),2.81,blackbraid,'top')
    tag(R,'0.50   /   12',(-63.,-21.,a+.01),2.11,anod,'top')
    tag(R,'ORIENT     1',(-33.,25.,a+.01),2.27,blackbraid,'top')
    for j in range(2):
        y=1 if j else -1
        box(R,'Table strip',(-48.,y*12.,c['table']-3.897),(61.8,1.94,.256),steel,.105)
        for x in (-78.,-47.,-23.8):
            cylinder(R,'Index pin',(x,10.*y,c['table']-3.864),1.1,.28,steel,w=.11)
    for i in range(21):
        x=c['root']-13.-i*2
        box(R,'Pitch graduation',(x,-6.43,c['table']+.005),(.091,1.46 if i%5==0 else .68,.01),laser,.002)
    tag(R,'FLEX    IN',(-76.41,5.68,c['table']+.012),1.74,laser,'axial')
def workbench():
    # Independent world-registered bench marks, distant from the assembly and identical across resets.
    muted=plain('Worn printing',(.112,.188,.198),.74,.032)
    ivory=plain('Pale marks on rubber',(.45,.502,.45),.651,.04)
    # Low-frequency colour variation complements the sub-mm stipple of the dissipative rubber.
    nt=mat.node_tree;shader=nt.nodes.get('Principled BSDF');u=shader.inputs['Base Color']
    old=u.links[0].from_socket if u.links else None
    tex=nt.nodes.new('ShaderNodeTexNoise');tex.inputs['Scale'].default_value=.049;tex.inputs['Detail'].default_value=8.
    tex.inputs['Roughness'].default_value=.691
    nt.links.new(nt.nodes.new('ShaderNodeTexCoord').outputs['Object'],tex.inputs['Vector'])
    m=nt.nodes.new('ShaderNodeMixRGB');m.blend_type='MULTIPLY';m.inputs[0].default_value=.325
    if old:nt.links.new(old,m.inputs[1])
    else:m.inputs[1].default_value=u.default_value
    nt.links.new(tex.outputs['Fac'],m.inputs[2]);nt.links.new(m.outputs[0],u)
    for k in range(17):
        x=176.+25*k
        box(I,'Mat calibration line',(x,0.,2.006),(.145,626.,.012),muted)
    for k in range(25):
        y=-300.+25*k
        box(I,'Mat calibration line',(376.,y,2.006),(400.,.145,.012),muted)
    for x in (251.,351.,451.,551.):
        for y in range(-300,301,100):
            box(I,'Cross line',(x,y,2.014),(.236,5.33,.015),ivory)
            box(I,'Cross line',(x,y,2.014),(5.33,.236,.015),ivory)
    for i in range(161):
        height=5.1 if not i%10 else 3.48 if not i%2 else 1.82
        y=-200.+2.5*i
        box(I,'Mat graduation',(217.+height*.5,y,2.014),(height,.225,.014),ivory)
        if i%10==0:tag(I,str(round(i*2.5)),(211.,y,2.027),3.48,ivory,'top')
    for x,name,size in [(531.,'STATIC DISSIPATIVE',5.68),(522.,'ASSEMBLY   /   ESD',3.76)]:
        tag(I,name,(x,-163.,2.027),size,ivory,'top')
    for name in ('jaw','base'):
        material=globals()[name];bs=material.node_tree.nodes.get('Principled BSDF')
        bs.inputs['Specular IOR Level'].default_value=.43
    light('Tweezer reflected bar',(341.,185.,146.),cfg['C'],65600,29,228,(1.,.925,.794))
    light('Front bounce',(80.,-50.,137.),cfg['C'],57900,233,116,(.99,.97,.92))
