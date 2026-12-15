"""Machine service station in mm. Only calibrated AC-One cameras enter this worker.
All functional parts follow the same compiled bodies as the contact model.
"""
import math
def create(G):
    globals().update({k:v for k,v in G.items()if not k.startswith('_')})
    global C,Group,lacquer,slate,casting,blu,brite,shaft,polish,over,black,sponge,burn,bronze,stamp,transit,steel,zinc,rubber,oil,brass,red,night,anod,target,bead
    C=cfg['part']
    lacquer=paint('Slate grey enamel',(.154,.191,.205),.411,.21,11,depth=.014,wear=True)
    slate=paint('Machined tooling plate',(.182,.210,.225),.354,.783,13,(.831,.078,.09),.012,True)
    casting=paint('Phosphated grey casting',(.067,.079,.083),.528,.504,6.87,depth=.042,wear=True)
    blu=paint('Hard anodized cobalt',(.026,.108,.174),.365,.698,21,(.833,.125,.65),.0055,True)
    brite=turned('Lapped bearing end face',(.556,.554,.539),.232,.946,2.13)
    shaft=turned('Centerless ground shaft',(.449,.471,.485),.282,.957,4.4)
    steel=paint('Tool steel',(.374,.379,.384),.254,.897,14,(.5,.1,.58),.0043,True)
    zinc=paint('Rubbed zinc',(.494,.490,.464),.318,.867,17,(.109,.62,.59),.0061,True)
    polish=plain('Bearing ball',(.615,.623,.628),.094,.984)
    over=paint('C75 phosphate',(.045,.048,.051),.425,.756,13,(.44,.988,.657),.0051,True)
    black=paint('Oxidized steel',(.036,.038,.042),.366,.727,13,(1.,.83,.914),.0057,True)
    sponge=paint('Moulded grip',(.027,.024,.021),.58,.013,17,(.987,.8,.71),.0096)
    burn=paint('Gunmetal black',(.041,.049,.05),.312,.88,16,(1.,.088,.43),.004,True)
    bronze=paint('Stamped cage',(.428,.347,.257),.279,.913,11,(.536,.372,.575),.004,True)
    stamp=plain('Etched steel',(.081,.09,.092),.537,.639)
    transit=paint('Machined acetal nest',(.089,.115,.126),.44,.016,17,(.7,.13,.46),.0081,True)
    rubber=paint('Worktop nitrile grey',(.051,.063,.067),.656,.036,12,(.992,.911,1.),.061,True)
    oil=paint('Polished slide way',(.287,.31,.32),.23,.952,21,(.81,.016,.47),.0045)
    brass=paint('Oilite insert',(.424,.222,.072),.347,.891,12,(.087,.334,.702),.004,True)
    red=paint('Inspection lacquer dot',(.421,.043,.015),.379,.067,23,depth=.004)
    night=plain('Bore darkness',(.0041,.0045,.0051),.751,.17)
    anod=paint('Hard black anodized slide',(.065,.08,.086),.379,.731,19,(.067,.76,.51),.0047,True)
    target=plain('Aluminium etch',(.767,.716,.58),.455,.444)
    bead=paint('Parkerized plate',(.12,.131,.138),.483,.553,10,(.76,.78,.704),.019,True)
    # Faint differences in the finish stay fixed in material coordinates in every view.
    for mat0,scale0,depth in [(rubber,.042,.32),(casting,.24,.23),(slate,.711,.19),(anod,.88,.21),(lacquer,.062,.18)]:
        nt=mat0.node_tree;bs=nt.nodes['Principled BSDF']
        multiply=nt.nodes.new('ShaderNodeMixRGB');multiply.blend_type='MULTIPLY';multiply.inputs[0].default_value=depth
        tex=nt.nodes.new('ShaderNodeTexNoise');tex.inputs['Scale'].default_value=scale0;tex.inputs['Detail'].default_value=6.
        tex.inputs['Roughness'].default_value=.715
        body=bs.inputs['Base Color']
        if body.links:nt.links.new(body.links[0].from_socket,multiply.inputs[1])
        else:multiply.inputs[1].default_value=body.default_value
        nt.links.new(nt.nodes.new('ShaderNodeTexCoord').outputs['Object'],tex.inputs['Vector'])
        nt.links.new(tex.outputs['Fac'],multiply.inputs[2]);nt.links.new(multiply.outputs[0],body)
    from railmount import appearance as tools
    for n in ('transform','link','block','wheel','tag','curve','mesh','bevel','pi','I'):setattr(tools,n,globals()[n])
    tools.letter,tools.contact,tools.deep,tools.alloy2,tools.led=stamp,steel,night,black,steel
    Group=tools.Group
    worktop()
    backboard()
    spindle()
    bearing()
    carriers()
    ring()
    tooling()
def turned(name,color,rough,metallic,amount):
    mat=paint(name,color,rough,metallic,18,(.45,.48,.75),.0018,False)
    nt=mat.node_tree;bs=nt.nodes['Principled BSDF'];base=bs.inputs['Roughness'].links[0].from_socket
    coords=nt.nodes.new('ShaderNodeTexCoord');w=nt.nodes.new('ShaderNodeTexWave')
    w.wave_type='RINGS';w.rings_direction='Z';w.inputs['Scale'].default_value=amount
    w.inputs['Distortion'].default_value=.36;w.inputs['Detail'].default_value=3.
    nt.links.new(coords.outputs['Object'],w.inputs['Vector'])
    a=nt.nodes.new('ShaderNodeMapRange')
    a.inputs['To Min'].default_value=-.063;a.inputs['To Max'].default_value=.093
    nt.links.new(w.outputs['Fac'],a.inputs['Value'])
    b0=nt.nodes.new('ShaderNodeMath');b0.operation='ADD'
    nt.links.new(base,b0.inputs[0]);nt.links.new(a.outputs['Result'],b0.inputs[1])
    nt.links.new(b0.outputs[0],bs.inputs['Roughness'])
    return mat
def disk(g,title,xy,r,base,top,m,break0=.08,ri=0,n=80):
    assert top>base and r>ri and break0>=0
    return g.disc(title,(*xy,(top+base)/2.),r,top-base,m,break0,ri,n)
def lathe(g,name,p,m,n=160,roll=0.):
    # Closed profile, starts at top outer edge and travels toward the bore.
    vs=[];fs=[]
    for r,z in p:
        vs.extend((r*cos(2*pi*k/n),r*sin(2*pi*k/n),z) for k in range(n))
    for j in range(len(p)):
        lo=j*n;hi=((j+1)%len(p))*n
        for k in range(n):
            v=(k+1)%n
            fs.append((lo+k,lo+v,hi+v,hi+k))
    o=mesh(name,vs,fs,m)
    if roll:bevel(o,roll,3)
    return g.bring(o)
def sphere(g,xyz,r,mat,n=40,l=22):
    vs=[(0.,0.,-r)]+[(r*cos(pi*v/l-pi/2)*cos(2*pi*k/n),r*cos(pi*v/l-pi/2)*sin(2*pi*k/n),r*sin(pi*v/l-pi/2)) for v in range(1,l)for k in range(n)]+[(0.,0.,r)]
    fs=[(0,1+(k+1)%n,k+1)for k in range(n)]
    for j in range(l-2):
        a=j*n+1;b=a+n
        for k in range(n):
            h=(k+1)%n;fs.append((a+k,a+h,b+h,b+k))
    fs.extend((len(vs)-1,1+(l-2)*n+k,1+(l-2)*n+(k+1)%n)for k in range(n))
    o=mesh('Hardened ball',vs,fs,mat)
    for f in o.data.polygons:f.use_smooth=True
    return g.bring(o,xyz)
def head(g,x,y,z,r,a=0.,dark=False):
    # Recessed socket cap and chamfered blackened hex socket.
    g.disc('Counterbore',(x,y,z-r*.112),r*1.152,r*.189,night,.018,n=48)
    g.disc('Inside counterbore',(x,y,z-r*.078),r*1.087,r*.124,steel if dark else burn,.027,n=48)
    g.disc('Cheese head',(x,y,z-r*.154),r,r*.308,black if dark else zinc,.083*r,n=48)
    for j,m in enumerate((oil,night)):
        g.disc('Socket',(x,y,z+.001+.006*j),r*(.565-j*.061),.006,m,.0013,n=6,r=(0,0,a))
def bearing():
    o=Group('bearing');i=Group('bush')
    half=C['width_b']/2.;r=C['radius_b'];R=C['outside'];e=C['relief']
    # Both raceways have a concave seat for the ball, visible through the open cage.
    xi=13.58;xo=18.56
    track=15.987;cut=3.292
    d=math.acos((track-xi)/cut)
    inner=[(xi-.17,half),(r+e,half),(r,half-e),(r,-half+e),(r+e,-half),(xi-.17,-half),(xi,-half+.17)]
    inner+=[(track-cut*cos(a),cut*sin(a))for a in np.linspace(-d,d,24)]
    inner+=[(xi,half-.17)]
    lathe(i,'Honed inner race',inner,brite,192,.035)
    d=math.acos((xo-track)/cut)
    outer=[(R-e,half),(xo+.16,half),(xo,half-.16),(xo,half-.641),(xo+.124,half-.763),(xo+.124,half-1.12),(xo,half-1.25)]
    outer+=[(track+cut*cos(a),cut*sin(a))for a in np.linspace(d,-d,26)]
    outer+=[(xo,-half+.16),(xo+.16,-half),(R-e,-half),(R,-half+e),(R,half-e)]
    lathe(o,'Lapped outer race',outer,brite,208,.038)
    for l,radius in enumerate((10.96,12.978,19.05,20.007)):
        g=i if l<2 else o
        disk(g,'Fine annular tool line',(0,0),radius,half+.00045,half+.0022,shaft,0.,radius-.024,192)
    # A stamped two-piece retainer carries rivets between the exposed polished balls.
    n=9
    for k in range(n):
        t=k*2*pi/n;u=t+pi/n
        x,y=track*cos(u),track*sin(u)
        sphere(o,(track*cos(t),track*sin(t),0),3.175,polish,40,26)
        disk(o,'Cage clinch',(x,y),.663,-.952,.952,bronze,.107,n=28)
        disk(o,'Cage head',(x,y),.435,.94,1.014,steel,.057,n=32)
    for sign in (-1,1):
        rings=432;vs=[];fs=[]
        for j in range(rings):
            th=2*pi*j/rings
            d=((th+pi/n)%(2*pi/n)-pi/n)
            h=.504+2.924*math.sqrt(max(0.,1.-(math.sin(d)*track/3.568)**2))
            for r0,H in [(track+1.247,h),(track-1.247,h),(track-1.247,h-.212),(track+1.247,h-.212)]:
                vs.append((r0*cos(th),r0*sin(th),H*sign))
        for j in range(rings):
            a=4*j;b=4*((j+1)%rings)
            for k in range(4):
                v=(k+1)%4;f=(a+k,b+k,b+v,a+v);fs.append(f if sign>0 else f[::-1])
        cage=mesh('Pressed steel retainer',vs,fs,bronze);bevel(cage,.049,2);o.bring(cage)
    for txt,theta,spacing in [('6 0 0 4',pi/2.,.061),('C N',.297,.064),('B 0 4',-pi/2,.059)]:
        for j,k in enumerate(txt):
            t=theta-(j-.5*(len(txt)-1))*spacing
            if k!=' ':o.mark(k,(19.556*cos(t),19.556*sin(t),half+.0067),1.224,stamp,(0.,0.,t-pi/2),True)
def ring():
    global clip
    shell=cfg['skin']
    vs=[(x,y,s*C['t']*.5)for s in (-1.,1.)for x,y in shell['xy']]
    clip=mesh('Stamped circlip',vs,shell['faces'],over)
    bevel(clip,.048,3);link(clip,'crown',I)
def update(req):
    # A mechanical hinge has one common centre. Blend only the two coincident edge vertices along
    # each section seam. All other vertices are in their own rigid frames, including both hole bores.
    geom=cfg['skin'];tr=req['transforms']
    inv=Matrix(tr['crown']).inverted()
    mats={n:inv@Matrix(tr[n])for n in set(name for names in geom['names']for name in names)}
    count=len(geom['xy'])
    for j,((x,y),members)in enumerate(zip(geom['xy'],geom['names'])):
        for i in range(2):
            v=Vector((x,y,(i-.5)*C['t']))
            pos=sum((mats[name]@v for name in members),Vector((0.,0.,0.)))/len(members)
            clip.data.vertices[j+i*count].co=pos
    clip.data.update()
def worktop():
    box(I,'Workbench top',(389.,11.5,-11.),(921.,1267.,22.),lacquer,3.3)
    box(I,'Nitrile tool mat',(409.5,-.5,.998),(623.,853.,2.),rubber,.82)
    # A lapped fixture slab with narrow stop blocks, flush threaded holes and inspection marks.
    Z=C['Z']
    g=Group('spindle')
    g.part('Lower machined slab',(0,-3.,11.-Z),(146.,122.,17.996),slate,1.27)
    g.part('Slab machining line',(0,-3.,8.76-Z),(146.01,122.01,.395),burn,.086)
    for s0 in (-1,1):
        y=s0*47.
        g.part('Parallel fence',(0,y,25.5-Z),(135.995,18.,10.99),casting,.77)
        g.part('Flat way',(0,y,30.99-Z),(134.64,16.62,.023),oil,.005)
        g.part('Stop way',(0,y-s0*6.7,31.006-Z),(131.11,1.11,.023),steel,.008)
        for i in (-1,1):
            head(g,i*58.,y,31.022-Z,4.31,1.43*s0+.63*i,True)
            for x in (27.,42.):
                disk(g,'Threaded socket',(x*i,y),2.795,30.961-Z,31.021-Z,night,.013,n=44)
                disk(g,'Edge of socket',(x*i,y),3.157,31.023-Z,31.052-Z,zinc,.008,2.642,48)
                disk(g,'First thread',(x*i,y),2.46,31.023-Z,31.029-Z,slate,.002,2.182,44)
        if s0>0:
            g.part('Identification plate',(0,y,31.066-Z),(37.6,7.892,.108),slate,.038)
            g.mark('A - 20    /    6004',(0,y,31.13-Z),3.23,target,(0,0,pi),True)
        else:
            # Graduation lines in the face, without changing what the gripper can touch.
            for i in range(-20,21):
                w=4.55 if i%10==0 else 3.4 if i%5==0 else 2.06
                g.part('Etched ruler',(i,y-6.04+w*.5,31.021-Z),(.116,w,.015),target)
            for j in (-20,-10,0,10,20):
                g.mark(str(abs(j)),(j,y+1.65,31.027-Z),2.67,target,(0,0,pi))
    for u in (-1,1):
        for i in range(-2,3):
            x=u*58.06;y=i*13.5
            disk(g,'Slab pocket',(x,y),3.827,19.941-Z,20.009-Z,night,.022,n=36)
            disk(g,'Milled counterbore',(x,y),4.096,19.985-Z,20.025-Z,zinc,.011,3.415,48)
            disk(g,'Inside thread',(x,y),3.197,19.989-Z,20.015-Z,anod,.008,2.742,48)
    for s0 in (-1.,1.):
        for v in (-1.,1.):
            head(g,s0*45.,v*30.,20.073-Z,3.2,.48*s0+.833*v)
    for j in (-1,1):
        g.part('Fence joint',(j*71.169,-2.961,19.993-Z),(.304,116.6,.021),burn)
def spindle():
    g=Group('spindle');Z=C['Z'];L=-.5*C['axial']-C['seat']-12.
    h=C['axial']*.5;ro=C['shaft'];M=h+C['extension'];groove=C['groove']
    disk(g,'Mounting flange',(0,0),36.,20.-Z,30.-Z,casting,.62,n=144)
    disk(g,'Ground flange',(0,0),35.49,29.986-Z,30.017-Z,slate,.01,26.,136)
    for j in range(6):
        a=j*pi/3.;x,y=31.56*cos(a),31.56*sin(a)
        disk(g,'Spring washer',(x,y),3.556,30.-Z,30.652-Z,black,.107,n=50)
        disk(g,'Flange screw',(x,y),3.543,30.615-Z,34.423-Z,burn,.221,n=48)
        head(g,x,y,34.88-Z,3.124,.142+j*1.739,True)
        if j==1:g.part('Witness mark',(x+2.81,y,34.911-Z),(1.067,.53,.042),red,.018)
    disk(g,'Spindle housing',(0,0),25.87,30.-Z,L-12.,anod,.61,n=128)
    for a in (1.8,2.36,6.64):
        disk(g,'Turning relief',(0,0),25.893,L-12.-a-.194,L-12.-a,steel,.037,25.77,144)
    disk(g,'Labyrinth seal',(0,0),24.696,L-12.08,L-11.98,black,.039,17.2)
    disk(g,'Seal land',(0,0),22.09,L-12.021,L-11.947,steel,.026,20.81,104)
    disk(g,'Shoulder base',(0,0),17.05,L-12.,L-6.7,shaft,.228,n=140)
    disk(g,'Spindle shoulder',(0,0),12.94,L-6.86,L-.045,shaft,.11,n=164)
    for j in range(3):
        a=math.tau*j/3.+.1771
        x,y=11.731*cos(a),11.731*sin(a)
        if C['round_supports']:sphere(g,(x,y,L-.81),.81,steel,20,10)
        else:disk(g,'Seat pad',(x,y),.81,L-.1,L,steel,.01)
    disk(g,'Journal',(0,0),ro,L-.104,-h,shaft,.025,n=184)
    disk(g,'Retaining channel',(0,0),groove,-h,h,oil,.022,n=176)
    if C['lips']:
        r=C['chamfer']
        profile=[(ro-r,M),(.049,M),(.049,h),(ro-.021,h),(ro,h+.021),(ro,M-r)]
        lathe(g,'Shaft end and lead',profile,shaft,192,.012)
        disk(g,'Shaft face centre',(0.,0.),.086,M-.017,M+.001,shaft,.0,n=24)
        for l,d,m0 in [(1.927,.083,zinc),(1.847,.18,slate),(1.699,.43,burn),(1.296,1.29,night),(7.835,.037,steel)]:
            disk(g,'Centre mark',(0.,0.),l,M+.001,M+.0047+.00009*(2.-l),m0,0.,max(.0,l-d),96)
        g.mark('20',(0.,4.796,M+.0064),1.715,stamp,(0,0,pi))
def carriers():
    for small in (False,True):
        g=Group('ring_tray'if small else'pickup');xx,yy,zz=C['shelf'if small else'cradle'];floor=2.-C['Z']-zz
        stop=-8. if small else -18.6
        a,d=(42.,50.)if small else(58.,66.)
        m0=blu if small else anod
        g.part('Tooling block',(0,0,(floor+stop)*.5),(a,d,stop-floor),m0,1.43)
        g.part('Machined joint',(0,0,stop-7.73),(a+.008,d+.008,.421),black,.104)
        for sx in (-1.,1.):
            for sy in (-1.,1.):head(g,sx*(a*.5-5.2),sy*(d*.5-5.21),stop+.016,2.635,.916*sy+.129*sx,True)
        r=16.27 if small else 23.44
        hi=-4.14 if small else -8.818
        disk(g,'Support nest',(0,0),r,stop,hi,transit if not small else oil,.543,n=132)
        disk(g,'Lapped tray',(0,0),r-.47,hi-.037,hi+.005,steel if small else anod,.011,n=132)
        disk(g,'Nest recess',(0,0),r-.939,hi-.007,hi+.012,anod if small else black,.007,n=132)
        disk(g,'Rest ledge',(0,0),r-1.269,hi+.001,hi+.021,brite if small else slate,.009,ri=r-6.4,n=156)
        disk(g,'Base relief',(0,0),r*.361,hi-.025,hi+.018,casting,.014,n=88)
        head(g,0.,0.,hi+.083,3.052,-.72)
        g.mark('R20' if small else '6004',(0.,d*.5-3.05,stop+.037),3.114,target,(0,0,pi),True)
        for j in range(3):
            theta=[0.,2.063,-2.063][j]if small else j*math.tau/3.+.035
            length=10.23 if small else 19.77
            x,y=length*cos(theta),length*sin(theta)
            l=-.5*C['t']if small else -.5*C['width_b']
            r=.784 if small else .76
            disk(g,'Locating bush',(x,y),1.305,hi+.012,hi+.039,zinc,.009,n=24)
            if C['round_supports']:
                sphere(g,(x,y,l-r),r,steel,24,12)
                l-=r
            disk(g,'Three-point support',(x,y),r,hi,l,steel,.014,n=32)
        if small:
            for side in (-1.,1.):
                a=side*2.62
                disk(g,'Eye clearance',(-10.936,a),1.05,hi+.023,hi+.031,night,.002,n=36)
def tooling():
    for rec in cfg['solids']:
        n=rec['n'];p=rec['part']
        if p not in ('adapter0','adapter1','expander','pinp','pinm','follower0','follower1','reducer'):continue
        T=Matrix(rec['coord']);kind=rec['kind'];x,y,z=rec['half']
        if kind=='mesh':
            pad=n.startswith('pad')
            o=mesh(n,rec['v'],rec['f'],sponge if pad else anod);bevel(o,.123 if pad else .262,3)
        elif kind=='box':
            m=black if n.startswith('carrier')else slate if n=='guide' else oil if n.startswith('stem')else burn
            if p=='reducer':m=burn if n=='gearcase'else black if n=='tie'or n.startswith('stop')else anod
            if p.startswith('follower'):m=slate
            o=block(n,[x,y,z],m,.172 if n.startswith('flat')else .474 if n=='gearcase'else .24)
        elif kind=='cylinder':
            o=wheel(n,x,y,steel,.074,n=44)
        elif kind=='capsule':
            if n=='rack_post1':
                o=wheel(n,x,y+.35,black,.546,n=64)
                for j in (-1,1):
                    ring=wheel('Knurled ferrule',x+.015,1.446,anod,.093,n=64)
                    link(ring,p,T@transform((0,0,j*(y-2.1))))
            else:o=wheel(n,x,y+1.914,anod,.373,n=32)
        else:raise ValueError(kind)
        link(o,p,T)
    for j in (0,1):
        g=Group('adapter%d'%j);s0=1 if j else -1
        for x in (-5.903,5.903):
            for h in (-2.56,2.53):
                t=Group(g.parent,(x,2.272*s0,h),(-s0*pi*.5,0.,0.))
                head(t,0.,0.,0.,1.163,.558+j*1.92,False)
        # Vertical attachment to each stock finger.
        t=Group(g.parent,(5.2,2.182*s0,15.335),(-s0*pi*.5,0.,0.))
        for x in (-3.7,3.7):head(t,x,0.,0.,1.44,-.86+j)
    if C.get('enclosure'):
        g=Group('reducer')
        for s0 in (-1.,1.):
            for x in (-27.83,-11.97):
                head(g,x,s0*24.812,24.896,1.611,.494*s0*x)
            for j in range(11):
                g.part('Calibrated rack ticks',(-20.211,s0*(5.6+j*1.752),26.093),(.296,.11,.006),stamp)
            g.part('Case seam',(-8.792,s0*14.1,19.23),(.034,27.05,.316),night,.009)
            g.part('Honed guide',(-26.06,s0*23.337,26.072),(1.1,40.56,.014),oil,.004)
        g.part('Inspection label',(-14.296,0.,24.91),(7.795,28.632,.073),zinc,.022)
        g.mark('E X T    /    2 0',(-14.212,.5,24.978),2.844,stamp,(0,0,-pi*.5),True)
        for sign in (-1.,1.):
            head(g,-24.75,sign*41.306,26.114,1.835,.827*sign,True)
            for v in (-1.,1.):
                g.part('Track cut',(-24.2+v*3.76,sign*24.672,26.074),(.311,37.86,.013),stamp)
            for y in (17.,29.,35.):
                disk(g,'Tapping',(-21.628,sign*y),.582,26.071,26.082,night,.003,n=30)
        for j in (0,1):
            t=Group('follower%d'%j)
            for x in (-26.413,-20.745):
                head(t,x,(1-2*j)*2.213,29.43,1.09,.481)
            t.part('Guide line',(-18.04,(1-2*j)*2.25,32.507),(.498,3.514,.027),red,.01)
    g=Group('expander')
    for s0 in (-1.,1.):
        head(g,-12.82,s0*8.286,15.261,1.831,.646,True)
        for j in range(4):
            g.part('Index mark',(-9.625,s0*(4.49+j*1.644),15.239),(1.728,.217,.019),zinc)
    e=Group('expander',tuple(C['bracket']),(0,math.radians(C['rtheta']),0))
    e.disc('Driver base',(0,0,1.517),6.137,5.936,oil,.236,n=44)
    e.disc('Reduction collar',(0,0,-1.307),5.948,.437,brass,.043,n=44)
    for sign in (-1.,1.):
        l=Group('pinp'if sign==1 else 'pinm')
        # Pin and carrier keep the same live slide frames as their collision surfaces.
        head(l,-1.788,0.,4.679,1.05,.18*sign,True)
        l.part('Jaw inspection stripe',(-5.22,0.,11.222),(.635,3.282,.026),red,.018)
        l.part('Slide witness',(-6.17,0.,11.222),(.185,3.283,.025),zinc,.011)
def lighting():
    s.view_settings.exposure=.40
    for n,f in [('Wall wash',.63),('Work light',.69),('ESD lamp',.45),('Side lamp',.278),('Cool strip',.317)]:
        b.data.lights[n].energy*=f
    light('Measuring lamp',(534.,-53.,305.),cfg['C'],326000,286.,29.,(.987,.958,.91))
    light('Cool bank',(426.,208.,169.),cfg['C'],52300,224.,24.,(.867,.946,1.))
    light('Ground land reflection',(303.,-172.,89.),cfg['C'],19000,172.,17.,(.98,.974,.946))
    light('Guard reflection',(663.,117.,263.),(744.,-51.,180.),24500,257.,65.,(.96,.97,1.))
def backboard():
    """Rear enclosure. Flush to the wall, outside the reach of the work sequence."""
    # A slotted sheet in the machine's existing rear splash guard.
    railmat=paint('Blue steel louvre',(.094,.126,.141),.457,.41,9,(.88,.069,.73),.015,True)
    m=paint('Engraved aluminium tag',(.497,.532,.516),.448,.64,14,(1.,.148,.529),.007,True)
    for s0 in (-1,1):
        y=186.*s0
        box(I,'Rear panel',(768.4,y,279.),(4.3,366.,315.),railmat,1.36)
        for j in range(10):
            z=146.+j*30.3
            for k in (-1.,0.,1.):
                box(I,'Slot',(766.13,y+k*116.4,z),(.27,99.,5.36),night,.11)
                box(I,'Turned edge',(764.17,y+k*116.4,z-1.88),(4.,100.,2.3),slate,.27)
        for j in (-1.,1.):
            for k in (-1.,1.):torx(I,(765.78,y+j*172.,279.+145.*k),2.927,False,y*j*.013)
    # Passive depth gauges in clips at the back. No task state drives their appearance.
    for j in range(3):
        y=-195.+47.7*j;D=8.45+j*.885
        for z in (187.,260.):
            box(I,'Gauge bracket',(756.89,y,z),(16.4,34.6,14.6),black,1.43)
            for sgn in (-1.,1.):box(I,'Gauge bracket',(745.9,y+sgn*(D+2.16),z),(11.3,5.68,11.26),anod,.9)
        cylinder(I,'Double ended buffer',(745.3,y,224.),D,88.,black,w=.812,k=40)
        for edge in (-1.,1.):
            cylinder(I,'Shoulder ring',(745.3,y,224.+edge*41.2),D+.07,2.95,red if edge>0 else transit,w=.39,k=40)
            cylinder(I,'Pin gauge check length',(745.3,y,224.+edge*57.28),D*.762,26.86,shaft,w=.881,k=40)
        for k in (-29,-26,-23,25,28):
            cylinder(I,'Knurl seam',(745.3,y,224.+k),D+.082,.87,steel,w=.102,k=36)
    # Small patch of cabinet identification, with no task instructions or labels.
    box(I,'Inventory plate',(760.2,136.,218.),(7.,172.6,93.),black,1.36)
    box(I,'Foil',(756.44,136.,218.),(.94,168.,89.),m,.433)
    box(I,'Foil margin',(755.937,136.,245.96),(.083,166.,29.),anod,.028)
    tag(I,'SPINDLE SERVICE',(755.86,136.,245.8),11.37,target,'front',True)
    tag(I,'METROLOGY     /     B - 04',(755.86,136.,219.7),8.013,burn,'front')
    for k in (-1.,1.):
        for j in (-1.,1.):torx(I,(755.84,136.+78.8*k,218.+38.*j),1.962,False,2.89*k)
    for j in range(3):
        box(I,'Legend rule',(755.917,136.,187.03+10.32*j),(.055,135.,.544),black,.02)
    for j in range(2):
        tag(I,('ASSET      0 4   2 5','JIG          V - 2')[j],(755.85,158.,192.26+10.3*j),5.08,stamp,'front')
        for i in range(17):
            box(I,'Tool field',(755.91,101.+i*2.03,192.2+j*10.3),(.063,.63+.63*(i*i%3),6.45),black,.013)
