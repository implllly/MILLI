"""Cycles appearance model for the programming header cell. Dimensions are mm."""
def create(G):
    globals().update({k:v for k,v in G.items()if not k.startswith('_')})
    global file,board,D,T,mask,flat,steel,core,pbt,pcbgreen,tan,trace,copper,tin,felt,epoxy,ring,shadow,ceramic,ox,grip,lightmetal,opal,bodycoat,laser
    file=Path('experiments/tht')
    D=json.loads((file/'board.json').read_text())
    board=R@transform([-D['center'][0],-D['center'][1],0])
    steel=paint('Folded shield',(.405,.436,.45),.234,.94,14,(.28,1.,.053),.005)
    tin=paint('Tinned copper',(.565,.534,.494),.248,.87,8,(.5,1,.27),.003)
    pbt=paint('Insulation',(.010,.012,.014),.45,.016,24,depth=.0036)
    shadow=plain('Wire bore',(.0009,.0015,.002),.64,.06)
    bodycoat=paint('Satin oxide',(.046,.047,.051),.49,.29,33,depth=.0018)
    laser=plain('Pale silver legend',(.29,.305,.30),.56,.06)
    epoxy=paint('Mould compound',(.020,.022,.023),.54,.05,21,depth=.004)
    core=paint('Fibreglass edge',(.264,.232,.103),.53,.05,10,depth=.013)
    copper=paint('Copper barrel',(.42,.22,.094),.33,.76,9,depth=.004)
    ring=paint('ENIG finish',(.732,.441,.176),.24,.87,6,depth=.002)
    tan=plain('Ceramic dielectric',(.325,.190,.081),.38)
    felt=paint('Antistatic rubber',(.042,.119,.109),.716,.005,9,depth=.036)
    ox=paint('Grey hard anodising',(.094,.104,.128),.453,.71,6,(.109,.8,.86),.018,True)
    grip=paint('Conductive polyurethane',(.048,.054,.055),.591,.09,30,depth=.005)
    lightmetal=paint('Tool steel',(.355,.368,.373),.317,.902,11,(.12,.6,1.),.012,True)
    ceramic=plain('Resin white',(.78,.743,.648),.374)
    opal=plain('Clear lens',(.56,.515,.22),.193)
    opal.node_tree.nodes['Principled BSDF'].inputs['Transmission Weight'].default_value=.4
    box(I,'ESD mat',(404,0,1.),(584,877,2.),felt,1.5)
    fixture();laminate();components();adapter()
    header('header',I,cfg['part'])
def output(o,parent,t):
    if parent is not None:link(o,parent,t)
    else:o.matrix_world=t
    return o
def fixture():
    box(R,'Granite reference',(-31,0,-28),(102,86,6),ox,1.28)
    box(R,'Jig',(-31,0,-22.5),(93,76,5),plate,1.05)
    for x in [-71.,9.]:
        for y in (-31.,31.):torx(R,(x,y,-20.02),2.79,True,.413*x+y*.2)
    box(R,'Backup',(-5.85,0,-10.8),(3.68,8.,18.4),ins,.21)
    for j,p in enumerate(D['mounts']):
        t=loc(board,[*p['xy'],0.])
        cylinder(t,'Spacer',(0,0,-10.80),2.80,18.40,brass,w=.12,ri=1.11,k=6)
        cylinder(t,'Reduced shank',(0,0,-.98),1.39,1.76,steel,w=.03)
        if j!=0:torx(t,[0.,0.,.001],2.11,True,j*1.237)
        else:cylinder(t,'Pilot',(0,0,-.146),1.41,.24,chrome,w=.08)
    # Different physical sections of the single component feeder.
    box(Q,'Feeder foot',(0,0,-29),(47,41,4),plate,1.15)
    box(Q,'Carrier base',(0,0,-23.5),(26,28,7),ox,.95)
    box(Q,'Delrin insert',(0,0,-12.2),(14,22,15.6),shade,.41)
    for h in (-1,1):
        box(Q,'Shelf',(h*2.33,0,-2.2),(.96,8.24,4.4),ceramic,.114)
        box(Q,'Shoulder',(h*3.56,0,-1.88),(1.4,8.24,5.04),ceramic,.17)
        box(Q,'Index stripe',(h*3.56,0,.644),(.38,7.3,.018),teal,.008)
        cylinder(Q,'Retainer',(0.,h*7.53,-4.38),1.80,.09,steel,w=.023)
        cylinder(Q,'Keyway',(0.,h*7.53,-4.321),.87,.034,black,k=6)
        for k in (-1,1):torx(Q,[h*18.5,k*15.3,-27],2.21,True,.61*h+k)
    tag(R,'AT-328    /    ICT   06',(0,-34.47,-19.965),1.65,base,'axial')
    for i in range(7):
        box(R,'ID tick',(-13+i*.56,-34.5,-19.982),(.18 if i%3 else .39,2.19,.021),base,.004)
    tag(Q,'2x3   P2.54',(0,-17.,-26.975),1.84,base,'axial')
def maskmaterial(layer):
    m=plain('Masked copper L'+layer,(.012,.082,.13),.34,.126)
    nt=m.node_tree;bs=nt.nodes['Principled BSDF']
    bs.inputs['Coat Weight'].default_value=.29;bs.inputs['Coat Roughness'].default_value=.22
    def load(tag):
        o=nt.nodes.new('ShaderNodeTexImage')
        o.image=b.data.images.load(str(file/(tag+layer+'.png')),check_existing=True);return o
    colour=load('coat');height=load('relief');height.image.colorspace_settings.name='Non-Color'
    nt.links.new(colour.outputs[0],bs.inputs['Base Color'])
    bump=nt.nodes.new('ShaderNodeBump');bump.inputs['Distance'].default_value=.035;bump.inputs['Strength'].default_value=.81
    nt.links.new(height.outputs['Color'],bump.inputs['Height']);nt.links.new(bump.outputs[0],bs.inputs['Normal'])
    return m
def laminate():
    a=np.load(file/'surface.npz')
    v,t,ends,names=(a[k]for k in ('verts','tris','ends','ids'))
    for layer,z,faces in [('1',0.,t),('16',-1.6,t[:,::-1])]:
        o=mesh('Solder mask L'+layer,[(x,y,z)for x,y in v],faces.tolist(),maskmaterial(layer))
        uv=o.data.uv_layers.new()
        for k,c in enumerate(o.data.loops):uv.data[k].uv=(v[c.vertex_index]/[68.58,53.34]).tolist()
        link(o,None,board)
    vs=[(x,y,z)for z in (-1.6,0.)for x,y in v];n=len(v)
    by={};start=0
    for last,kind in zip(ends,names):
        fs=by.setdefault('rim'if kind in ('outline','mount')else'barrel',[])
        for j in range(start,last):
            k=j+1 if j+1<last else start
            fs.append((j,k,k+n,j+n))
        start=int(last)
    for name,fs in by.items():link(mesh(name,vs,fs,core if name=='rim'else ring),None,board)
    for p in D['via']+D['drills']:
        x,y=p['xy'];d=p['hole'];r=d*.5;w=p.get('diameter',d+.35)*.5
        if p['name']=='X1':continue
        # Metallic annuli use the exact same centre and inner radius as the through-holes.
        n=8 if p.get('shape','')=='octagon'else 32
        if n==8:
            outline=[];fs=[]
            for i in range(64):
                t=2*pi*i/64;extent=w/max(abs(cos(t)),abs(sin(t)),abs(cos(t+pi/4)),abs(sin(t+pi/4)))
                for rho,z in [(extent,.0005),(extent,.035),(r,.035),(r,-.03)]:
                    outline.append((x+rho*cos(t),y+rho*sin(t),z))
                for h in range(3):
                    u=4*i+h;l=4*((i+1)%64)+h;fs.append((u,l,l+1,u+1))
            link(mesh('Plated octagonal land',outline,fs,ring if p['name'] in ('ICSP','JP2')else tin),None,board)
        else:cylinder(board,'Via',(x,y,.013),w,.029,tin,w=.004,ri=r,k=24)
        if p['name']!='via':
            cylinder(board,'Bottom land',(x,y,-1.614),w,.032,ring if p['name'] in ('ICSP','JP2')else tin,ri=r,k=32)
    for k in D['lands']:
        if not k['top']:continue
        x,y=k['xy'];dx,dy=k['dim']
        box(board,'Reflow pad',(x,y,.034),(dx,dy,.075),tin if k['name']not in('FD1','FD2','FD3')else ring,.033,(0,0,math.radians(k['angle'])))
    for k in D['legend']:
        xy=k['xy'];size=k['z'];v=k['text']
        if v=='UNO':v='R3  /  328P';size=1.575
        if v=='[#=PWM]':v='[~=PWM]'
        if v=='#':v='~'
        if k['angle']==180 and xy[0]>26.:continue
        p=loc(board,[*xy,.024],(0.,0.,math.radians(k['angle'])))
        # Left baseline in source coordinates.
        o=tag(p,v,(0.,0.,0.),size*1.235,silk,'axial')
        o.data.align_x='LEFT';o.data.align_y='TOP_BASELINE';o.data.offset=.007
    tag(board,'MISO',(60.28,31.75,.024),.92,ink,'axial')
    tag(board,'ICSP',(61.34,25.39,.022),.89,ink,'axial')
    tag(board,'AVR',(45.15,39.19,.021),3.47,silk,'axial',True)
def lead(parent,p,x,y,c,bottom=False,drift=0.):
    w=c['width']/2
    def ring4(u,z,dx):return [(x+i*u+dx,y+j*u,z)for i,j in [(-1,-1),(1,-1),(1,1),(-1,1)]]
    levels=[(w,0.,0.),(w,-2.16,drift*2.16/2.54),(.145,-2.54,drift)]if bottom else [(w,2.54,0.),(w,8.002,0.),(.145,8.382,0.)]
    vs=sum([ring4(*k)for k in levels],[]);fs=[(3,2,1,0),(8,9,10,11)]
    for j in (0,4):
        for i in range(4):fs.append((i+j,j+(i+1)%4,j+4+(i+1)%4,i+j+4))
    if bottom:fs=[tuple(reversed(f))for f in fs]
    o=mesh('Cold formed terminal',vs,fs,tin);bevel(o,.013,2)
    output(o,parent,p)
def header(parent,P,c):
    for j,xy in enumerate(D['offsets']):
        x,y=xy;t=loc(P,(x,y,1.27));u=1.27;v=.84
        o=[(-v,-u),(v,-u),(u,-v),(u,v),(v,u),(-v,u),(-u,v),(-u,-v)]
        shape=[(*q,z)for z in (-u,u)for q in o]
        faces=[tuple(range(7,-1,-1)),tuple(range(8,16))]+[(i,(i+1)%8,(i+1)%8+8,i+8)for i in range(8)]
        a=mesh('Moulded spacer',shape,faces,pbt);bevel(a,.054,3);output(a,parent,t)
        a=block('Die mark',(.424,.424,.023),shadow,.018);output(a,parent,loc(P,(x,y,2.541)))
        if c['miss']==j+1:continue
        for bottom in (False,True):
            scale=c['pitch']/2.54
            lead(parent,P,x*scale,y*scale,c,bottom,c['bend_mm']if c['bend']==j+1 else 0.)
def adapter():
    for i,h in enumerate([1.,-1.]):
        p='blade%d'%i
        for n,pos,d,mat in [('Tip mount',[0,h*1.77,-2.39],[7.60,2.22,2.46],ox),
                          ('Tool steel',[0,h*1.08,-8.42],[4.,1.24,9.7],lightmetal),
                          ('Friction pad',[0,h*.23,-13.],[3.9,.46,1.98],grip),
                          ('Support',[0,h*1.08,-13.57],[3.9,1.24,.84],lightmetal)]:
            output(block(n,np.array(d)*.5,mat,.065),p,transform(pos))
        for k in (-1.,1.):
            output(wheel('Button screw',.635,.156,chrome,.065,n=16),p,transform((k*2.8,h*2.91,-2.44),(pi/2,0.,0.)))
            output(wheel('Hex',.26,.025,black,.007,n=6),p,transform((k*2.8,h*3.054,-2.44),(pi/2,0.,0.)))
def dip(p):
    box(p,'Socket bridge',(0,0,.92),(35.58,9.9,1.68),pbt,.25)
    for h in (-1,1):
        box(p,'Contact comb',(0,h*3.81,2.24),(35.5,2.59,3.63),pbt,.21)
        for x in np.arange(14)*2.54-16.51:
            t=loc(p,(x,h*3.81,0))
            box(t,'Seat',(0.,0.,4.06),(1.5,1.68,.04),shadow,.025)
            box(t,'Foot',(0.,0.,4.55),(.54,.31,1.49),tin,.058)
            box(t,'Shoulder',(0.,h*-.28,5.59),(1.23,.84,.44),tin,.086)
            box(t,'Knee',(0.,0.,5.25),(1.14,.28,.75),tin,.086)
            box(t,'Pin',(0.,0.,-.83),(.5,.34,3.6),tin,.052)
    box(p,'28-pin package',(0.,0.,6.605),(34.9,6.56,3.45),epoxy,.45)
    for x in (-13.95,13.95):cylinder(p,'Ejector',(x,0.,8.333),1.16,.012,bodycoat,w=.004)
    cylinder(p,'Index',(-15.81,-1.74,8.346),.46,.031,shadow,w=.005)
    tag(p,'ATMEL    ATMEGA328P-PU',(.10,.72,8.358),1.48,laser,'axial')
    tag(p,'8-BIT   AVR    16 MHz',(-2.7,-.98,8.358),1.08,laser,'axial')
def rail(p,n):
    L=n*2.54
    box(p,'Shield header',(0.,0.,3.97),(L-.04,2.54,7.9),pbt,.16)
    for j in (-1.,1.):
        box(p,'Socket lip',(0.,j*.949,8.15),(L-.035,.627,.7),pbt,.077)
    for j in range(n+1):
        x=j*2.54-L*.5
        box(p,'Socket lip',(x+(.32 if j==0 else -.32 if j==n else 0.),0.,8.15),(.64 if j in (0,n)else 1.246,1.33,.7),pbt,.085)
    for x in (np.arange(n)-(n-1)/2.)*2.54:
        box(p,'Throat',(x,0.,7.948),(1.34,1.36,.083),shadow,.026)
        box(p,'Liner',(x,.37,7.982),(.73,.19,.06),brass,.018)
        box(p,'Tinned tail',(x,0.,-1.4),(.60,.46,2.89),tin,.046)
def plug_B(p):
    x,y,z=-.66,0.,5.525
    box(p,'Receptacle',(x,0.,z),(15.95,11.8,10.92),steel,.51)
    box(p,'Aperture',(-8.636,0.,z),(.33,9.24,8.96),pbt,.095)
    box(p,'Inner',(-8.855,0.,z),(.12,7.96,6.56),shadow,.054)
    box(p,'Tongue',(-8.974,0.,z),(.17,5.73,3.16),ceramic,.10)
    for x in (-4.2,-1.5,1.2):
        for k in (-1,1):box(p,'Tab',(x,k*3.86,10.994),(1.47,1.5,.074),bodycoat,.062)
    box(p,'Parting seam',(-.66,0,10.992),(14.8,.139,.024),bodycoat,.016)
    for h in (-1.,1.):box(p,'Lanced spring',(-3.91,h*1.86,11.036),(5,1.72,.124),tin,.084)
def components():
    for obj in D['elements']:
        if not obj['top']:continue
        k=obj['name'];ref=obj['ref'];a=math.radians(obj['angle'])
        if k in ('ICSP','JP2','GROUND','RESET-EN','FD1','FD2','FD3'):continue
        p=loc(board,(*obj['xy'],0.),(0.,0.,a));p0=loc(board,(*obj['xy'],0.))
        if k=='ZU4':dip(p)
        elif ref.startswith('1X'):rail(p,int(ref[2:]))
        elif k=='ICSP1':header(None,p0@transform(a=(0,0,math.pi/2)),dict(bend=0,width=.635,miss=0,pitch=2.54))
        elif k=='X2':plug_B(p0)
        elif k=='X1':
            box(p0,'DC power housing',(-.12,-.05,5.46),(12.5,9.1,10.89),pbt,.47)
            cylinder(p0,'Bezel',(-6.58,-.05,5.79),4.48,1.77,pbt,AX,.17,2.98)
            cylinder(p0,'Coax',(-6.57,-.05,5.79),2.99,1.74,steel,AX,.11,2.75)
            cylinder(p0,'Bore',(-6.45,-.05,5.79),2.69,.12,shadow,AX)
            cylinder(p0,'Centre pin',(-6.84,-.05,5.79),1.00,.84,tin,AX,.27)
            box(p0,'Seam',(-3.23,0.,10.67),(1.06,8.61,.81),pbt,.11)
        elif ref=='PANASONIC_D':
            box(p,'Capacitor stake',(0,0,.55),(6.62,6.62,1.),pbt,.31)
            cylinder(p,'Case',(0,0,3.09),3.1,4.63,ss,w=.24,k=64)
            cylinder(p,'Rim',(0,0,5.34),2.95,.15,tin,w=.068)
            box(p,'Polarity',(1.8,0.,5.422),(1.12,3.7,.015),ins,.014)
            for z in (-1.,1.):tag(p,'47' if z==1. else '25V',(-.45,z*.73,5.441),1.20,oxide,'axial')
        elif ref=='MLF32':
            box(p,'32-pin VQFN',(0,0,.54),(4.98,4.98,.96),epoxy,.123)
            for j in range(4):
                t=loc(p,[0,0,0],(0,0,pi*.5*j))
                for x in np.arange(8)*.5-1.75:box(t,'SMT lead',(x,2.47,.102),(.25,.59,.18),tin,.054)
            cylinder(p,'Pin 1',(-1.79,-1.79,1.024),.27,.018,bodycoat)
            tag(p,'MEGA',(0,.48,1.053),.97,laser,'axial')
            tag(p,'16U2',(0,-.56,1.053),.90,laser,'axial')
        elif k=='RESET':
            box(p,'Switch moulding',(0,0,1.16),(6.,6.,2.25),pbt,.31)
            box(p,'Steel lid',(0,0,2.36),(6.23,6.25,.38),tin,.125)
            for h in (-1.,1.):
                for l in (-1.,1.):
                    cylinder(p,'Heat stake',(2.38*h,2.38*l,2.59),.40,.17,pbt,w=.071)
            cylinder(p,'Plunger seat',(0.,0.,2.65),2.12,.29,ins,w=.12)
            red=plain('Switch red',(.49,.026,.009),.43)
            cylinder(p,'Reset',(0.,0.,3.21),1.62,1.08,red,w=.16)
        elif k in ('U1','U2','U5','T1'):
            big=k=='U1';qs=3 if k in ('U1','U2')else 4 if k=='U5'else 2
            h,l,w,step=(1.54,6.49,3.61,2.30) if big else (1.10,3.,2.58,.64) if k=='U5'else (.98,2.89,1.52,.95)
            box(p,'SOT',(0,0,.5*h+.11),(l,w,h),epoxy,.185)
            if big:box(p,'Thermal tab',(0.,2.57,.145),(3.23,1.83,.26),tin,.10)
            for j in (-1.,1.):
                if big and j>0:continue
                for x in (np.arange(qs)-.5*(qs-1))*step:
                    box(p,'SMT foot',(x,j*(w*.5+.4),.201),(.53 if big else .28,1.06,.21),tin,.09)
                    box(p,'Riser',(x,j*(w*.5+.014),.394),(.53 if big else .28,.26,.54),tin,.067)
            tag(p,'1117-5.0' if big else k,(0.,0.,h+.134),1.24 if big else .69,laser,'axial')
        elif k in ('Y1','Y2'):
            w=2.48 if k=='Y1'else 1.28
            box(p,'Resonator substrate',(0,0,.194),(3.21,w,.31),ins,.081)
            box(p,'Case',(0,0,.57),(3.16,w-.03,.61),tin,.19)
            tag(p,'16.0',(0,0,.89),.71,base,'axial')
        elif ref=='MINIMELF':
            cylinder(p,'Glass mould',(0,0,.892),.832,3.48,oxide,AX,.061)
            for h in (-1.,1.):cylinder(p,'Terminal',(h*1.483,0.,.892),.846,.501,tin,AX,.059)
            cylinder(p,'Band',(.831,0,.892),.84,.23,laser,AX,.011)
        elif ref=='CAY16':
            box(p,'Resistor array',(0.,0.,.35),(3.18,1.58,.60),pbt,.112)
            for x in (-1.20,-.40,.40,1.20):
                for h in (-1.,1.):box(p,'Castellation',(x,h*.751,.327),(.365,.34,.58),tin,.059)
            tag(p,'103',(0.,0.,.67),.82,laser,'axial')
        else:
            l,w,h=(4.56,3.1,1.08) if k in ('D1','F1')else (2.,1.26,.94)if '0805'in ref else(1.6,.82,.78)
            led='LED'in ref;col=ceramic if led else tan if k.startswith('C')or k=='F1' else ins
            box(p,'Passives',(0,0,.5*h+.063),(l,w,h),col,min(.094,h*.16))
            for v in (-1.,1.):box(p,'Tin plating',(v*l*.409,0.,h*.5+.058),(.211*l,w+.04,h+.026),tin,.08)
            if led:box(p,'Indicator lens',(0.,0.,h+.143),(1.21,.994,.32),opal,.148)
