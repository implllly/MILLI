"""A front-access laboratory acquisition instrument and keyed Series A host.
The receptacle uses Molex 67643 from the KiCad STEP archive. This is a custom bench enclosure.
"""
def create(G):
    globals().update({k:v for k,v in G.items()if not k.startswith('_')})
    global bright,pbt,ivory,graphite,painted,seal,emboss,printblack,bluecoat,mask,red,neck,paper,tip
    bright=paint('Brushed nickel',(.52,.521,.464),.246,.938,26,(.042,.81,.9),.0018)
    graphite=paint('Grit blast',(.023,.031,.043),.512,.53,9,(.2,.7,.2),.01,True)
    painted=paint('Powder coated zinc',(.407,.425,.426),.474,.33,13,depth=.012)
    seal=paint('EPDM',(.011,.012,.015),.608,.017,14,depth=.01)
    ivory=paint('Natural nylon',(.756,.726,.635),.437,.022,23,depth=.003)
    pbt=paint('Charcoal insulator',(.009,.009,.008),.45,.046,18,depth=.002)
    emboss=plain('Cable embossing',(.035,.039,.041),.493,.014)
    printblack=plain('Screen print',(.012,.016,.016),.67)
    bluecoat=paint('Machined anodized aluminium',(.026,.056,.083),.404,.80,11,(.025,.58,.16),.016,True)
    mask=paint('Grounded elastomer',(.063,.077,.087),.63,.018,8,depth=.028)
    red=plain('Output band',(.43,.027,.019),.46)
    neck=paint('Conductive moulding',(.012,.013,.015),.488,.034,11,depth=.006)
    paper=paint('UL foil',(.607,.61,.564),.526,.24,8,depth=.007)
    tip=plain('Pin contact',(.788,.423,.145),.207,.92)
    box(I,'ESD floor',(404,0,1.),(584,877,2.),mask,1.1)
    panelwork();source();receptacle();plug()
def receptacle():
    import bmesh
    g=np.load('experiments/h235/usbA67643.npz')
    vs=(g['v']-[3.5,-12.99,4.11])@np.array([[0,-1,0],[1,0,0],[0,0,1.]])
    for i in range(1,11):
        ids,tri=np.unique(g['f'][g['id']==i].ravel(),return_inverse=True)
        col=bright if i==1 else pbt if i==2 else chrome if i<7 else gold
        o=mesh('67643 part %02d'%i,vs[ids].tolist(),tri.reshape(-1,3).tolist(),col)
        u=bmesh.new();u.from_mesh(o.data)
        for f in u.faces:f.smooth=True
        for edge in u.edges:edge.smooth=edge.calc_face_angle(0)<.57
        u.to_mesh(o.data);u.free();link(o,None,R)
def plug():
    def use(o):graph.setdefault('cable',[]).append((o,o.matrix_world.copy()))
    for sgn in (-1.,1.):
        v=2.0925*sgn
        # Pierced sheet. Corners meet the rolled side at y=+-5.36, z=+-1.61.
        for y,L in ((-5.055,.61),(0.,4.5),(5.055,.61)):
            use(box(I,'Lock rail',(-6.,y,v),(12.,L,.315),bright,.022))
        for y in (-3.50,3.50):
            for a,b0 in [(-12.,-7.16),(-5.16,0.)]:
                use(box(I,'Punched sheet',(.5*(a+b0),y,v),(b0-a,2.5,.315),bright,.021))
            if sgn==1.:
                use(box(I,'Shadow of locking window',(-6.16,y,-.203),(1.985,2.29,.06),ins,.012))
        use(box(I,'Folded edge',(-6.,sgn*5.8425,0.),(12.,.315,3.22),bright,.025))
        for side in (-1.,1.):
            pts=[];quads=[]
            for j,t in enumerate(np.linspace(0,math.pi/2.,21)):
                for x,r in [(-12.,.64),(0.,.64),(0.,.325),(-12.,.325)]:
                    pts.append((x,side*(5.36+r*cos(t)),sgn*(1.61+r*sin(t))))
                if j:
                    for k in range(4):
                        lo=4*(j-1);hi=4*j
                        quads.append((lo+k,hi+k,hi+(k+1)%4,lo+(k+1)%4))
            if side*sgn<0:quads=[tuple(reversed(x))for x in quads]
            o=mesh('Formed corner',pts,quads,bright)
            link(o,'cable',I)
    use(box(I,'Plug insulator',(-6.19,0.,-1.03),(11.62,10.94,1.58),ivory,.103))
    for y in [-3.5,-1.,1.,3.5]:
        x=-1.24 if abs(y)>2. else -2.24
        use(box(I,'Terminal',((x-9.5)*.5,y,-.20),(x+9.5,1.,.081),tip,.03))
    for side in (-1.,1.):
        use(box(I,'Forming line',(-6.,side*.048,-2.25),(11.82,.071,.019),shade,.008))
        use(box(I,'Grasp moulding',(-20.,7.166*side,0.),(13.58,.17,5.14),seal,.071))
    use(box(I,'Overmould',(-20.,0.,0.),(16.,14.5,7.5),neck,1.02))
    use(box(I,'Parting line',(-20.,0.,0.),(16.02,14.53,.058),emboss,.024))
    use(box(I,'Raised field',(-20.3,0.,3.714),(13.4,10.9,.154),boot,.073))
    use(cylinder(I,'Strain relief',(-31.62,0.,0.),3.045,9.71,seal,AX,.37))
    for j in range(6):
        use(cylinder(I,'Boot rib',(-27.91-j*1.385,0.,0.),3.156-j*.091,.83,neck,AX,.176))
    for j in range(4):
        for h in (-1.,1.):
            use(box(I,'Rib',(-15.4-2.87*j,h*5.72,3.59),(.66,1.46,.41),neck,.124))
    for p in [[(-24.,0,3.821),(-16.,0,3.821)],
              [(-22.2,0.,3.821),(-20.3,-1.57,3.821),(-18.,-1.57,3.821)],
              [(-21.4,0.,3.821),(-19.7,1.5,3.821),(-17.9,1.5,3.821)],
              [(-16.92,-.61,3.821),(-16.,0.,3.821),(-16.92,.61,3.821)]]:
        use(curve(I,'Embossed trident',p,.131,emboss,True))
    for x,y,r in [(-24.,0.,.56),(-18.,-1.57,.33)]:use(cylinder(I,'Dot',(x,y,3.852),r,.127,emboss,w=.05))
    use(box(I,'Dot',(-17.9,1.5,3.859),(.673,.67,.129),emboss,.053))
    # flex() belongs to the shared electronics module. Both ends of this line use the current physical state.
    g=curve(R,'PVC lead',[(i,0.,0.)for i in range(cfg['points'])],2.05,seal)
    flex.__globals__['lead']=g
def source():
    box(Q,'Feeder base',(-22.,0.,-43.5),(60,56,5),plate,1.07)
    box(Q,'Insulating plinth',(-20.,0.,-29.),(36.,28.,24.),bluecoat,1.35)
    box(Q,'Guide block',(-20.,0.,-10.375),(15.1,10.,13.25),ins,.58)
    for h in (-1.,1.):
        box(Q,'Retention horn',(-32.65,h*4.56,-8.7),(3.7,2.32,16.6),shade,.49)
        for j in (1,-1):
            torx(Q,(-22.+h*23.,j*20.5,-41.),2.21,True,h*.56+j)
        cylinder(Q,'Locating dowel',(-8.,h*8.,-16.985),1.76,.084,chrome,w=.03)
        cylinder(Q,'Dowel drive',(-8.,h*8.,-16.934),.836,.022,base,w=.01,k=6)
        box(Q,'Parting stripe',(-20.,h*14.01,-37.3),(34.95,.038,.4),plate,.018)
    tag(Q,'UP',(-5.85,0.,-16.96),2.56,laserink(),'top')
    tag(Q,'JIG  /  A-2',(-23.,-21.4,-40.97),2.4,printblack,'top')
def laserink():return silk
def bnc(y,textlabel,col):
    t=loc(R,(-.65,y,-20.))
    cylinder(t,'Gasket',(-.51,0.,0.),6.43,1.02,seal,AX,.18)
    cylinder(t,'Jam nut',(-2.25,0.,0.),6.38,2.68,chrome,AX,.18,0,6)
    cylinder(t,'Colour collar',(-3.72,0.,0.),5.81,.75,col,AX,.16)
    cylinder(t,'Bayonet',(-7.15,0.,0.),4.79,10.94,steelgrey(),AX,.17,3.91,64)
    cylinder(t,'Internal plug',(-7.44,0.,0.),3.92,9.16,ivory,AX,.17,1.39)
    cylinder(t,'Pin',(-10.,0.,0.),1.38,4.1,brass,AX,.08,.64)
    cylinder(t,'Bore',(-10.,0.,0.),.64,.28,shadowmat(),AX)
    for h in (-1.,1.):
        cylinder(t,'Lug',(-9.12,0,h*4.78),1.028,1.78,chrome,w=.11)
    tag(t,textlabel,(-.13,0.,9.34),1.975,silk,'front')
def shadowmat():return smoke
def steelgrey():return shell
def panelwork():
    # Port datum x=0. Below the connector, two separate grounded panel couplers.
    box(R,'Shell',(74.47,-43.5,-17.4),(116.9,172.5,45.0),painted,2.24)
    for y in (-43.5-85.,-43.5+85.):
        box(R,'Return flange',(8.49,y,-17.4),(15.1,2.,45.4),painted,.44)
    box(R,'Terminal PCB',(10.,0.,-4.91),(16.,24.,1.6),ins,.14)
    box(R,'Top folded sheet',(67.,-43.5,5.34),(130.8,171.5,1.67),painted,.74)
    for y in (-43.5-85.,-43.5+85.):box(R,'Wire splice gap',(3.0,y,-17.4),(.7,2.94,46.3),seal,.32)
    for low,high,z1,z2 in ((-130.,-8.25,-41.,6.2),(8.25,43.,-41.,6.2),(-8.25,8.25,-41.,-3.88),(-8.25,8.25,3.88,6.2)):
        box(R,'Panel cutout',(.04,.5*(low+high),.5*(z1+z2)),(1.38,high-low,z2-z1),graphite,.16)
    for h in (-1.,1.):
        y=-43.5+h*85.17
        box(R,'Corner moulding',(5.47,y,-17.40),(12.21,2.23,46.53),seal,.81)
        box(R,'Back protector',(128.64,y,-17.40),(8.2,2.23,45.96),seal,.92)
        for x in (19.6,117.4):
            box(R,'Elastomer isolator',(x,-43.5+h*70.,-43.21),(14,12.,5.58),seal,1.6)
            torx(R,(x,-43.5+h*76.8,5.56),2.73,True,h*.2+x*.3)
        box(R,'Cover seam',(69.,-43.5+h*84.67,6.134),(116.43,.44,.117),oxide,.05)
        for x in (40.,76.,107.):
            t=loc(R,(x,-43.5+h*86.21,-16.),(0,0,-h*pi/2));torx(t,(0,0,0),2.19,False,1.43)
    for x in [44.5,73.,101.5]:
        for y in np.arange(-112.,26.,4.):
            box(R,'Pressed vent',(x,y,6.167),(18.,1.56,.18),shade,.088)
            box(R,'Louver',(x,y-.27,6.245),(17.57,1.138,.126),ins,.067)
            box(R,'Vent lip',(x,y+.73,6.244),(17.63,.49,.29),painted,.14)
    box(R,'Brushed top trim',(13.59,-43.5,6.151),(21.5,159.61,.085),plate,.04)
    tag(R,'DAQ   02',(12.6,16.,6.218),5.08,printblack,'top',True)
    tag(R,'SIGNAL   ACQUISITION',(6.75,15.,6.218),2.25,printblack,'top')
    box(R,'Edge accent',(23.87,-43.5,6.213),(1.04,155.87,.053),teal,.023)
    box(R,'Library ID',(12.9,-93.,6.218),(14.4,43.,.089),paper,.039)
    tag(R,'INSTRUMENT    /    0618',(9.,-93.,6.277),2.01,printblack,'top')
    for i in range(59):
        box(R,'Asset marking',(15.1,-93.+.557*(i-29),6.285),(5.23,[.14,.29,.11,.41,.24][(7*i*i+i)%5],.026),printblack,.011)
    # Dark, unpowered display. No synthetic measurements.
    box(R,'Screen bezel',(-.677,-84.,-15.07),(.74,74.,34.2),seal,.353)
    box(R,'LCD aperture',(-1.043,-84.,-15.07),(.176,69.,28.5),ins,.086)
    lcd=plain('Screen filter',(.012,.032,.038),.184,.4)
    box(R,'Idle LCD',(-1.136,-84.,-15.07),(.073,65.7,25.8),lcd,.035)
    tag(R,'DATA  ACQUISITION',(-.73,-68.,-36.45),2.273,silk,'front')
    for j,label in enumerate(['Run','Save','Menu']):
        yy=-107.+j*14.7
        if j>1:continue
        box(R,'Flat key',(-.84,yy,-36.63),(.78,12.8,5.02),bluecoat,.31)
        tag(R,label.upper(),(-1.26,yy,-36.63),1.78,ink,'front')
    # Ribbed optical encoder.
    cylinder(R,'Dial seat',(-1.09,-27.,-18.),11.22,.99,plate,AX,.38)
    cylinder(R,'Encoder',(-7.48,-27.,-18.),10.61,13.63,shade,AX,.94)
    cylinder(R,'Front cap',(-14.24,-27.,-18.),8.46,.79,graphite,AX,.37)
    for i in range(62):
        a=2.*pi*i/62
        box(R,'Knurl',(-8.03,-27.+10.72*cos(a),-18.+10.72*sin(a)),(10.38,.64,.54),seal,.21,(a,0.,0.))
    box(R,'Pointer',(-14.672,-31.11,-12.63),(.053,.891,2.89),silk,.025,(.59,0.,0.))
    tag(R,'LEVEL',(-.704,-27.,-3.11),2.27,silk)
    tag(R,'PUSH  /  SELECT',(-.704,-27.,-34.1),1.95,ink)
    bnc(21.,'CH 1',red);bnc(34.5,'CH 2',ink)
    tag(R,'50   OHM',(-.741,27.813,-32.556),2.05,ink)
    tag(R,'USB  HOST',(-.726,0.,-7.31),2.32,silk)
    for h in (-1.,1.):
        box(R,'Interface outline',(-.707,h*9.21,-.47),(.042,.276,10.56),ink,.018)
    for z in [4.81,-5.76]:
        box(R,'Interface outline',(-.707,0.,z),(.043,18.69,.28),ink,.018)
    for j,y in enumerate([1.,-7.]):
        cylinder(R,'LED',(-.757,y,-20.),1.56,.37,seal,AX,.115)
        cylinder(R,'Lens',(-.90,y,-20.),1.12,.23,teal if j==0 else amber,AX,.10)
        tag(R,'ON' if j==0 else 'ERR',(-.71,y,-24.2),1.59,ink)
