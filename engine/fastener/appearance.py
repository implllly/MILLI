"""Geometry for the existing half-threaded coupon. Millimetres, right-handed helix.
Both male and female teeth come directly from the contact solids of this exact simulator.
The original hexagonal test head is retained, including its six flat faces and 2.56 mm keyway.
"""
def create(G):
    globals().update({k:v for k,v in G.items()if not k.startswith('_')})
    global alloy_grain,holder,head,steel,tool,shine,coat,dark
    alloy_grain=paint('Milled alloy',(.386,.415,.446),.29,.883,26,(.027,.86,.085),.009,True)
    holder=paint('Hard anodised AL6061',(.054,.104,.139),.376,.862,11,(.14,.97,.091),.009,True)
    head=paint('Socket fastener',(.227,.234,.234),.278,.928,25,(.17,.25,.81),.005,True)
    steel=paint('Rolled flank',(.30,.288,.269),.222,.92,32,(.52,.1,.08),.002,True)
    tool=paint('Tempered tool steel',(.172,.182,.196),.256,.938,14,(.032,.97,.75),.006,True)
    shine=paint('Honed lead',(.332,.328,.318),.223,.955,26,(.55,.33,.08),.002)
    coat=paint('Linear slide',(.099,.111,.126),.402,.83,9,(.094,.92,.257),.007,True)
    dark=plain('Etched detail',(.041,.046,.049),.55,.451)
    g=cfg['kit']
    bench(g);tap(g);holder_block(g);bolt(g);driver(g)
def holder_block(g):
    # A 4.4 mm square pocket in the 22 mm feed rest. No false floor at the mouth.
    for h in (-1.,1.):
        box(Q,'Feed jaw',(h*6.6,0,-9.),(8.8,22.,18.),holder,.127)
        box(Q,'Feed insert',(0,h*6.6,-9.),(4.4,8.8,18.),holder,.082)
    box(Q,'Pedestal',(0.,0.,-29.),(22.,22.,22.),coat,.39)
    tag(Q,'M3',(0.,-7.,.01),2.24,ink,'axial')
    for n in g['key']['boxes']:
        link(block(n['name'],n['size'],coat if 'post'in n['name']or 'rack_0'in n['name']or'rack_1'in n['name']else holder,.028 if 'post'in n['name']else .018),None,Matrix(n['transform']))
    for a in [(-6.,0.),(6.,0.)]:
        u,v=a
        cylinder(Q,'Dowel',(u,v,-.025),1.2,.072,ss,w=.02,k=64)
    # End marks designate the cradle direction and do not alter its top heights.
    for row in g['key']['boxes']:
        if row['name']=='rack_base':tag(Matrix(row['transform']),'2.5 HEX',(0,-5.2,2.006),1.89,silk,'axial')
def tap(g):
    # Square annulus with a true aperture and the 50 micrometre inset at the guide.
    n=128
    vs=[];faces=[];crown=1.5+g['clearance']
    for radius,z in [(25.,-16.),(25.,0.),(3.598,0.),(3.598,-.05),(crown,-.05),(crown,-6.),(1.54,-6.),(1.54,-16.)]:
        for i in range(n):
            t=2.*pi*i/n;c,sn=math.cos(t),math.sin(t)
            r=radius/max(abs(c),abs(sn)) if radius==25. else radius
            vs.append((c*r,sn*r,z))
    for k in range(8):
        for i in range(n):
            j=(i+1)%n;u=(k+1)%8
            faces.append((k*n+i,k*n+j,u*n+j,u*n+i))
    o=mesh('Guide and tap seat',vs,faces,alloy_grain)
    bevel(o,.017,3);link(o,None,R)
    for h in (-1.,1.):
        for j in (-1.,1.):fasten(R,(15.3*h,15.3*j,.006),2.7,h*j*.532)
    cylinder(R,'Load column',(0,0,-28.),25.,24.,coat,w=.43,k=128)
    link(mesh('Internal lead incl runouts',*g['internal'],plate),None,R)
    for z in [-25.,-35.]:
        cylinder(R,'Turn marks',(0,0,z),25.005,.093,shade,k=128)
    for j in range(4):
        t=j*pi*.5
        box(R,'Axis mark',(math.cos(t)*8.6,math.sin(t)*8.6,.003),(6.2,.081,.008),dark,0.,(0.,0.,t))
    tag(R,'M3  ×  0.5',(0.,17.05,.01),2.95,dark,'axial')
    tag(R,'06     /     12',(0.,-17.1,.01),1.79,dark,'axial')
    for i in range(-9,10):
        for h in [-1,1]:
            k=2.3 if i%5==0 else 1.18
            box(R,'Index',(h*(23.35-k*.5),2.*i,.004),(k,.075,.009),dark)
def driver(g):
    key=g['key']['steel'];rows=[]
    for n in ['key_chamfer','key_short']+[f'bend{i}'for i in range(9)]+['key_long']:
        r=key[n];assert len(r)==12
        if not rows:rows.append(r[:6])
        rows.append(r[6:])
    vs=sum(rows,[])
    faces=[tuple(range(5,-1,-1)),tuple(range(len(vs)-6,len(vs)))]
    for k in range(len(rows)-1):
        for i in range(6):
            a=k*6+i;b=k*6+(i+1)%6
            faces.append((a,b,b+6,a+6))
    ob=mesh('AF2.50 steel L key',vs,faces,tool)
    bevel(ob,.018,3);link(ob,'L_key',I)
def bolt(g):
    verts=[];faces=[]
    for across,z in [(6.,-2.2),(6.,2.2),(2.56,2.2),(2.56,.20)]:
        for i in range(6):
            r=across/math.sqrt(3.)
            verts.append((r*math.cos(i*pi/3),r*math.sin(i*pi/3),z))
    for k in range(3):
        for i in range(6):
            a=k*6+i;b=k*6+(i+1)%6
            faces.append((a,b,b+6,a+6))
    faces.extend([tuple(range(5,-1,-1)),tuple(range(18,24))])
    ob=mesh('Hex socket test fastener',verts,faces,head)
    bevel(ob,.035,3);link(ob,'screw',I)
    link(wheel('M3 root',g['core'],6.,steel,.023,0.,96),'screw',transform((0.,0.,-8.2)))
    link(mesh('23 external turns',*g['external'],shine),'screw',I)
def fasten(p,v,r,a):
    # Flush insert at the surface of the test fixture. It is outside the moving part path.
    T=p@transform(v,(0.,0.,a))
    cylinder(T,'Turned rim',(0.,0.,0.),r,.012,ss,k=48)
    cylinder(T,'Sunk rim',(0.,0.,.013),r*.928,.016,ins,k=48)
    cylinder(T,'Ground screw',(0.,0.,.028),r*.842,.019,chrome,k=48)
    cylinder(T,'Broached face',(0.,0.,.041),r*.755,.025,base,k=48)
    cylinder(T,'Inside chamfer',(0.,0.,.057),r*.46,.017,chrome,k=6)
    cylinder(T,'Drive',(0.,0.,.069),r*.405,.01,etch,k=6)
def bench(g):
    slate=paint('Ground steel tooling plate',(.108,.126,.144),.446,.81,30,(.017,.89,.024),.0058,True)
    # The top stays flush with the desk and the tool block. Every unused port is capped.
    center=transform((382.,-54.,0.))
    box(center,'Retainer',(0.,0.,.003),(330.,241.,.006),ins,.002)
    box(center,'Metrology plate',(0.,0.,.009),(328.,239.,.010),slate,.003)
    dural=paint('Turned steel inserts',(.181,.209,.22),.342,.896,32,(1.,1.,.09),.006,True)
    origin=Vector(cfg['C']);feed=Vector(cfg['P'])
    for i in range(-6,7):
        for j in range(-4,5):
            x=25.*i;y=25.*j;xx=382.+x;yy=-54.+y
            if abs(xx-origin.x)<30 and abs(yy-origin.y)<30:continue
            if abs(xx-feed.x)<16 and abs(yy-feed.y)<16:continue
            if abs(xx-344.)<28. and abs(yy+20.)<13.:continue
            if abs(i)==6 and abs(j)==4:fasten(center,(x,y,.024),5.43,1.7*i*j);continue
            T=center@transform((x,y,.029),(0.,0.,.319*i-j*.429))
            cylinder(T,'Machined rim',(0.,0.,.0),3.28,.024,ins,k=48)
            cylinder(T,'Ground lead',(0.,0.,.017),2.97,.014,ss,k=48)
            cylinder(T,'Flush M6',(0.,0.,.026),2.61,.014,dural,k=48)
            cylinder(T,'Hex rim',(0.,0.,.035),1.78,.01,oxide,k=6)
            cylinder(T,'Hex centre',(0.,0.,.047),1.42,.016,ins,k=6)
    for i in range(-5,6):
        tag(center,str(10+i),(25.*i,-111.,.025),3.1,ink,'axial')
        for j in range(1,5):
            box(center,'Pitch',(25.*i+5*j,-116.14,.025),(.091,2.35,.006),silk)
    for i in range(-3,4):
        tag(center,chr(68+i),(-158,25.*i,.025),3.24,ink,'axial')
    tag(center,'M6     /     25     mm',(112.,111.5,.028),3.48,ink,'axial')
    # Long practical reflections bring out the steel texture.
    light('Grazing extrusion',(479.,-148.,83.),cfg['C'],51000,152.,12.,(.98,.895,.754))
    light('Inspection strip',(307.,26.,134.),cfg['C'],65000,88.,33.,(.74,.915,1.))
