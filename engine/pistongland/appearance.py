"""Optical geometry for the hydraulic bench, native AC cameras, units mm.
The rubber surface is sampled from the live positions and material directors of the rod.
"""
import math
import numpy as np

def create(G):
    globals().update({k:v for k,v in G.items()if not k.startswith('_')})
    global C,tabletop,padmat,ground,bodymat,brushed,land,brz,recess,brassmat,nylon,silk,stamp,bolt,blued,glint,petalmat,black,deep,redlac,alumat
    C=cfg['part']
    tabletop=paint('Boiled grey laminate',(.286,.308,.3),.554,.082,7,(.91,.125,.851),.013,True)
    padmat=paint('Petrol anti slip nitrile',(.026,.088,.082),.644,.01,7,(.77,.52,.99),.057,True)
    ground=paint('Ground plate',(.338,.361,.355),.367,.826,18,(.062,.932,.31),.012,True)
    bodymat=paint('Cast iron phosphated',(.052,.065,.063),.49,.617,8,depth=.072,wear=True)
    brushed=paint('Brushed 304L',(.461,.48,.483),.304,.918,22,(.063,.784,.561),.008,True)
    land=turned('Hard chrome ground rod',(.567,.59,.612),.172,.941,2.42)
    brz=turned('Aluminium bronze pilot',(.601,.395,.17),.279,.89,3.11)
    brassmat=paint('Tumbled brass',(.56,.323,.125),.307,.869,19,(.62,.32,.45),.0091,True)
    recess=turned('Cut recess',(.284,.308,.325),.351,.858,1.93)
    nylon=paint('Natural acetal register',(.682,.673,.596),.406,.024,18,(.28,.22,.134),.005,True)
    silk=plain('White print',(.719,.723,.673),.486,.076)
    stamp=plain('Electrochemical etch',(.04,.047,.046),.512,.33)
    bolt=paint('Black socket head',(.045,.054,.057),.385,.8,17,(.25,.96,.331),.0058,True)
    blued=paint('Anodized gunmetal',(.091,.112,.117),.338,.803,13,(.34,.15,.63),.0048,True)
    glint=turned('Face turned aluminium',(.551,.57,.554),.254,.919,3.6)
    alumat=paint('Hard anodized platinum',(.198,.229,.223),.411,.804,16,(.092,.22,.31),.0042,True)
    petalmat=paint('Oil tinted PEEK',(.391,.252,.109),.396,.04,11,(.179,.782,.762),.0087,True)
    black=paint('Moulded black grip',(.016,.018,.02),.565,.045,13,depth=.016)
    deep=plain('In socket',(.0045,.005,.0053),.708,.073)
    redlac=paint('Vermilion enamel',(.403,.034,.014),.388,.063,8,depth=.003)
    for mat,freq,weight in [(padmat,.037,.331),(tabletop,.012,.21),(ground,.122,.194),(bodymat,.51,.275),
                           (alumat,.71,.177),(nylon,.44,.132),(land,1.47,.042),(brz,.611,.093)]:
        nodes=mat.node_tree.nodes;connect=mat.node_tree.links.new
        m0=nodes.new('ShaderNodeMixRGB');m0.blend_type='MULTIPLY';m0.inputs[0].default_value=weight
        r=nodes.new('ShaderNodeTexNoise');r.inputs['Scale'].default_value=freq
        r.inputs['Roughness'].default_value=.736;r.inputs['Detail'].default_value=5.
        bst=nodes['Principled BSDF'].inputs['Base Color']
        if bst.links:connect(bst.links[0].from_socket,m0.inputs[1])
        else:m0.inputs[1].default_value=bst.default_value
        connect(nodes.new('ShaderNodeTexCoord').outputs['Object'],r.inputs['Vector'])
        connect(r.outputs['Fac'],m0.inputs[2]);connect(m0.outputs[0],bst)
    furniture()
    jig()
    tooling()
    rubber()
def lighting():
    s.view_settings.exposure=.51
    light('Under shelf strip',(328.,214.,245.),cfg['C'],205000.,321.,39.,(.926,.972,1.))
    light('Small reflector',(195.,-118.,162.),cfg['C'],153000.,131.,128.,(1.,.927,.832))
    light('Vertical strip',(507.,-141.,262.),cfg['C'],194000.,38.,211.,(.992,.977,.943))

def cap(g,x,y,z,r,sh=None,angle=.19,relief=1.):
    if sh is None:sh=bolt
    disk(g,'Washer boundary',(x,y),r*1.234,z,z+.16*relief,deep,.024)
    disk(g,'Turned seat',(x,y),r*1.176,z+.09*relief,z+.346*relief,recess,.06)
    top=z+.98*r*relief
    disk(g,'Grade 10 socket head',(x,y),r,z+.298*relief,top,sh,.123)
    g.disc('Punched hex',(x,y,top+.017),r*.581,.04,deep,.004,n=6,r=(0,0,angle))
    g.disc('Engraved hex bottom',(x,y,top+.043),r*.457,.016,stamp,.004,n=6,r=(0,0,angle))
def furniture():
    g=Group(None)
    g.part('Worktop',(410.,0.,-13.),(984,1286,26),tabletop,1.6)
    g.part('Oil resistant bench sheet',(407.,0.,1.1),(616,862,2.2),padmat,.371)
    for i in (0.,3.08):
        for y in (-1,1):
            g.part('Compression line',(407.,y*(422.-i),2.207),(600.-2*i,.42,.027),black,.011)
            g.part('Compression line',(407.+y*(300.-i),0.,2.207),(.42,844.-i*2,.027),black,.011)
    # Rear service manifold sits outside the manipulation envelope. All valves are isolated.
    k=Group(None,(750.,-74.,246.),(pi/2,0.,-pi/2))
    k.part('Isolator manifold',(0,-49,6),(207,39,25),alumat,.592)
    k.part('Gauge bridge',(0.,32.,.221),(159.,26.,5.62),ground,.673)
    for w0 in (-71.,71.):cap(k,w0,32.,3.09,3.25,bolt,w0)
    k.part('Pressure crossover label',(0,-49,18.74),(73,15,.43),blued,.19)
    k.mark('HYDRAULIC  /  SERVICE',(0,-47.32,18.98),4.15,silk)
    k.mark('ISOLATE BEFORE REMOVAL',(0,-52.09,18.98),2.43,silk)
    for sign0 in (-1,1):
        cap(k,94.*sign0,-51.5,18.5,3.45)
        x=69.34*sign0
        for o,u,r,mat,n in [(18.4,21.,12.6,black,64),(20.,34.,12.,brassmat,6),(33.,40.,9.7,brassmat,56),
                            (39.6,41.,10.1,bolt,48),(41.,54.,10.2,brushed,6),(53.8,72.,9.2,brushed,48),(71.9,75.,8.,bolt,56)]:
            disk(k,'Crimp union',(x,-49.),r,o,u,mat,.258,n=n)
        for z in (56.,60.,64.,68.,70.):
            disk(k,'Ferrule roll',(x,-49.),9.32,z,z+.4,recess,.1)
        k.bead('Oil return',[(x,-49.,74.),(x,-49.,93.),(x+sign0*18.,-65.,120.),
                (x+sign0*119.,-94.,124.),(x+sign0*159.,-76.,77.),(x+sign0*156.,-33.,23.),(x+sign0*156.,-33.,-8.)],6.43,black)
        for z0,z1,r,m0,n0 in [(-3.,.55,14.4,black,48),(.34,5.,12.95,brassmat,6),(4.6,8.,10.81,brassmat,56),
                 (7.7,9.8,9.73,bolt,48),(9.43,21.,9.02,brushed,6),(20.5,24.5,7.46,bolt,48)]:
            disk(k,'Wall bulkhead',(x+sign0*156.,-33.),r,z0,z1,m0,.227,n=n0)
        d=Group(None,(750.,-74.-41.5*sign0,278.),(pi/2,0.,-pi/2))
        d.part('Bracket riser',(0.,-46.,9.),(10.,37.,16.),brassmat,.613)
        d.disc('Gauge male thread',(0.,-51.,9.),8.25,22.6,brassmat,.12,n=6,r=(pi/2,0.,0.))
        disk(d,'Gauge black case',(0,0),32.7,.01,24.71,black,1.5)
        disk(d,'Pressure scale',(0,0),30.57,24.25,25.,silk,.1)
        disk(d,'Crimp ring',(0,0),33.16,21.,27.73,brushed,.871,29.39)
        disk(d,'Inside bevel',(0,0),29.52,24.8,26.25,bolt,.235,28.94)
        for j in range(51):
            a=pi*(1.25-j*.03);cs=cos(a);sn=sin(a);m=3.78 if j%5==0 else 1.83
            d.part('Scale graduation',((26.79-m/2)*cs,(26.79-m/2)*sn,25.033),(m,.339 if j%5 else .597,.06),
                   stamp if j<46 else redlac,.015,(0,0,a))
            if j%5==0:d.mark(str(j//5*(4 if sign0<0 else 1)),(19.34*cs,19.34*sn,25.043),3.87,stamp)
        d.mark('MPa',(0,-12.,25.051),4.,stamp,heavy=True)
        d.mark('1.6',(0,-18.,25.051),2.14,stamp)
        d.part('Pointer',(-5.91,-5.91,25.679),(31.,.891,.664),bolt,.195,(0,0,pi*.25))
        disk(d,'Needle hub',(0,0),2.57,25.9,26.716,brz,.183)
def jig():
    g=Group('piston')
    h=2.2-C['Z'];floor=h+15.
    g.part('Hard jig plate',(47.,0.,h+7.5),(230.,116.,15),ground,.897)
    g.part('Ground stop',(54.,-46.7,h+19.9),(184.,9.67,9.8),blued,.358)
    for x in (-26.,51.,133.):cap(g,x,-46.7,h+24.8,2.66,brushed,.33+x,.53)
    for x in (-57.,151.):
        for y in (-46.,46.):cap(g,x,y,floor,4.315,bolt,y,.788)
    for x in (-46.,48.,142.):
        for y in (-29.,0.,29.):
            if (x,y)==(48.,0.):continue
            disk(g,'Drilled counterbore',(x,y),3.52,floor-.126,floor+.015,alumat,.035)
            disk(g,'Anchor thread',(x,y),2.472,floor+.011,floor+.031,deep,.008)
    g.mark('P 30    /    02',(0.,46.,floor+.047),4.74,stamp,(0.,0.,pi),True)
    g.mark('25 x 2.50     NBR',(96.,40.,floor+.038),4.99,stamp,(0.,0.,pi),True)
    g.part('Job tag',(55.,58.09,h+7.79),(72.,.275,10.8),bolt,.081)
    g.mark('SEAL   /   TOOLING     06-3',(55.,58.24,h+7.79),4.8,silk,(pi/2,0.,pi),True)
    for x in (22.,88.):g.disc('Drive rivet',(x,58.25,h+7.8),1.23,.57,brushed,.24,r=(pi/2,0.,0.))
    disk(g,'Flanged workholder',(0,0),38.,floor,h+25.,bodymat,.743)
    disk(g,'Machined flange ring',(0,0),37.44,h+24.81,h+25.011,alumat,.083,29.42)
    for n0 in range(6):
        a=n0*pi/3+.274
        cap(g,33.29*cos(a),33.29*sin(a),h+25.,3.18,bolt,-.48+a,.68)
    disk(g,'Cast body',(0,0),28.64,h+25.,-24.86,bodymat,.758)
    disk(g,'Locking ring',(0,0),28.672,-31.42,-25.49,blued,.223)
    for l in (-30.718,-29.923,-26.34):
        disk(g,'Cut line',(0,0),28.701,l,l+.25,brushed,.052)
    disk(g,'Collet base',(0,0),21.43,-24.86,-16.12,ground,.47)
    disk(g,'Collet rim',(0,0),20.98,-16.31,-16.11,glint,.056,14.488)
    disk(g,'Clamping neck',(0,0),14.52,-16.12,-14.12,blued,.108)
    for a in np.arange(6)*pi/3+.17:
        g.part('EDM relief',(17.879*cos(a),17.879*sin(a),-16.079),(6.92,.381,.052),deep,.021,(0,0,a))
        g.part('Radial slot',(21.43*cos(a),21.43*sin(a),-20.25),(.071,.38,7.99),deep,.024,(0,0,a))
    r=C['rod_r'];l=C['lip'];w=C['width']*.5;q=C['groove'];z=C['guide_z']
    lathe(g,'Hard chrome piston',[(r,z),(.186,z),(.186,-14.2),(r-.21,-14.2),(r,-13.97),(r,-w-l),(r-.293*l,-w-.293*l),
             (r-l,-w),(q,-w),(q,w),(r-l,w),(r-.293*l,w+.293*l),(r,w+l)],land,192)
    # Swept groove finish. Surface variation stays below a micron.
    disk(g,'Groove finish',(0,0),q+.00068,-w,w,recess,.035,q-.121,n=192)
    tip=C['tip'];zt=z+(r-tip)/math.tan(math.radians(C['slope']));za=zt+C['crown']
    lathe(g,'Removable installation cone',[(tip-.235,za),(3.714,za),(3.439,za-.275),(3.439,z),(r,z),
                                    (tip,zt),(tip,za-.236)],brz,192,.023)
    disk(g,'Pilot bore',(0,0),3.446,z,za-.412,deep,.087)
    disk(g,'Cone retaining screw',(0,0),3.24,za-.846,za-.145,bolt,.12)
    g.disc('Internal hexagon',(0.,0.,za-.123),1.652,.061,deep,.012,n=6,r=(0.,0.,.52))
    for rho in (7.49,10.41,10.68):disk(g,'Fine lathe mark',(0.,0.),rho,za-.02,za+.009,brassmat,.007,rho-.061,120)
    g.mark('30',(0.,5.69,za+.014),2.391,stamp,(0.,0.,pi))
    g.mark('15 deg',(0.,-5.76,za+.013),1.82,stamp,(0.,0.,pi))
    g=Group('nest');u=-C['diameter']*.5
    disk(g,'Stand',(0,0),23.62,floor-C['feed_h'],u-18.08,alumat,.862)
    disk(g,'Spigot',(0,0),20.58,u-18.08,u-5.72,blued,.437)
    disk(g,'Shoulder',(0,0),20.595,u-7.41,u-5.71,glint,.211)
    for i in range(5):
        a=i*math.tau/5.+.07;cap(g,17.37*cos(a),17.37*sin(a),u-5.71,1.582,bolt,a,.494)
    disk(g,'Ring carrier',(0,0),C['platform'],u-5.72,u,nylon,.115)
    disk(g,'Pickup pilot',(0,0),11.88,u,u+2.22,nylon,.136)
    disk(g,'Register hole',(0,0),2.71,u+2.207,u+2.249,alumat,.014)
    g.disc('Register',(0.,0.,u+2.271),1.824,.047,bolt,.01,n=6)
    for rho in (7.83,8.07):disk(g,'Pilot witness mark',(0,0),rho,u+2.18,u+2.236,ground,.01,rho-.067)
def tooling():
    # Actual convex contact profiles are used directly for the lower leaves.
    for row in cfg['solid']:
        name=row['n'];part=row['part'];M=Matrix(row['coord']);rt=row['half']
        if row['kind']=='mesh':
            o=mesh(name,row['v'],row['f'],petalmat if name.startswith('nose')else alumat)
            bevel(o,.038 if name.startswith('nose')else .191,3)
            link(o,part,M)
        elif row['kind']=='capsule':
            o=wheel(name,rt[0],rt[1]+.38,blued if name.endswith('1')else brushed,.371,n=64)
            link(o,part,M)
            for sign0 in (-1,1):
                link(wheel('Shoulder bush',rt[0]+.401,1.221,bolt,.214,n=64),part,M@transform((0,0,sign0*(rt[1]-.743))))
        else:
            assert row['kind']=='box'
            link(block(name,rt,blued,.204),part,M)
    for j in range(2):
        sign=C['lsign']*(1-2*j)
        g=Group('shoe'+str(j))
        a=math.radians(C['reach_deg']);m=C['radial'];v=math.radians(C['trap']);nv=C['cut']
        h=(C['diameter']*.5+C['clearance'])/cos(v/nv)
        path=[(13.75+h*cos(b0),h*sin(b0))for b0 in np.linspace(-v,v,nv+1)]
        if C['lip_flat']:
            path=[(path[0][0],path[0][1]-C['lip_flat'])]+path+[(path[-1][0],path[-1][1]+C['lip_flat'])]
        path.extend(((17.26,path[-1][1]),(17.26,path[0][1])))
        points=[];faces=[];n=len(path)
        for k,a0 in enumerate(np.linspace(-a,a,m+1)):
            for r,z in path:
                points.append((r*sin(a0)/cos(a/m),sign*(r*cos(a0)/cos(a/m)-C['bay']),z))
            if k:
                for i in range(n):
                    u=(k-1)*n+i;t=(k-1)*n+(i+1)%n
                    faces.append((u,u+n,t+n,t))
        faces.extend([tuple(range(n)),tuple(reversed(range(m*n,(m+1)*n)))])
        if sign<0:faces=[tuple(reversed(f))for f in faces]
        o=mesh('Capture groove',points,faces,nylon)
        bevel(o,.034,3);g.bring(o)
        for side in (-1,1):
            a0=side*.724
            cap(g,16.138*sin(a0)/cos(a/m),sign*(16.138*cos(a0)/cos(a/m)-C['bay']),path[-2][1],.81,brushed,side*.36,.396)
        for y0 in (2.31,4.39):
            g.disc('Pad screw',(0.,sign*1.022,y0),.923,.514,ground,.088,n=32,r=(pi/2,0.,0.))
            g.disc('Pad hex',(0.,sign*1.298,y0),.546,.02,deep,.007,n=6,r=(pi/2,0.,0.))
    g=Group('sleeve')
    disk(g,'Spring press shell',(0,0),22.091,11.2,25.,blued,.24,18.529,128)
    disk(g,'Graduated barrel',(0,0),22.146,14.062,21.2,brushed,.156,22.01,128)
    for z0 in (12.41,13.18,21.81):
        disk(g,'Spanner land',(0,0),22.142,z0,z0+.12,brushed,.041,21.94,128)
    disk(g,'End ring',(0,0),21.923,24.932,25.036,alumat,.047,18.674,112)
    for i in range(8):
        a0=math.tau*i/8.+math.radians(C['offset'])
        x,y=cos(a0),sin(a0)
        cap(g,20.32*x,20.32*y,25.04,1.183,bolt,a0+.3,.49)
        if C['missing']==i:continue
        u=Group('leaf'+str(i))
        u.part('Sliding ferrule',(1.28,0.,19.7),(2.52,6.42,6.2),alumat,.152)
        u.part('Ground spring socket',(1.28,0.,22.82),(2.145,4.6,.183),blued,.084)
        cap(u,1.27,0.,22.92,.811,brushed,a0,.453)
        u.disc('Guide plunger',(4.421,0.,20.42),.892,4.21,brushed,.039,n=40,r=(0.,pi/2,0.))
        u.disc('Rear stop',(2.946,0.,20.42),1.572,.742,bolt,.086,n=48,r=(0.,pi/2,0.))
    g.mark('S 30',(20.324,0.,25.092),1.687,silk,(0.,0.,-pi/2))
    g.disc('Press yoke',(-20.31,0,24.4),5.4,8.,blued,.494)
    g.disc('Clevis joint',tuple(C['clevis']),5.976,12.31,blued,.44,r=(pi/2,0.,0.))
    for j in (-1,1):
        x,y,z=C['clevis']
        g.disc('Clevis screw',(x,j*6.27,z),3.61,1.67,brushed,.361,r=(pi/2,0.,0.))
        g.disc('Hex',(x,j*7.118,z),1.91,.086,deep,.01,0.,6,r=(pi/2,0.,0.))

def surface(frames,n,stretch,r0,R,steps=6,cross=48):
    # Cubic centreline. Directors are interpolated and re-orthogonalized in each section.
    # Local cross section contracts with the same average of adjacent chord lengths as in the solver.
    p=frames[:,:3,3]
    a=np.arange(n*steps)//steps;b0=(a+1)%n;f=((np.arange(len(a))%steps)/steps)[:,None]
    u,v,w,t0=p[(a-1)%n],p[a],p[b0],p[(a+2)%n]
    c=v+.5*f*(w-u+f*(2*u-5*v+4*w-t0+f*(3*(v-w)+t0-u)))
    def unit(q):return q/np.maximum(np.linalg.norm(q,axis=-1,keepdims=True),1.e-13)
    x,z=[unit((1.-f)*frames[a,:3,j]+f*frames[b0,:3,j])for j in (0,2)]
    z=unit(z-x*np.sum(x*z,axis=-1,keepdims=True))
    lengths=np.linalg.norm(np.roll(p,-1,axis=0)-p,axis=1)
    lam=(lengths+np.roll(lengths,1))/(4.*R*math.sin(math.pi/n))
    radii=r0*(1.+stretch*(np.maximum(.53,lam)**(-.5)-1.))
    rr=(1.-f)*radii[a,None]+f*radii[b0,None]
    phi=(math.tau*np.arange(cross)/cross)[None,:,None]
    radial=x[:,None,:]*np.cos(phi)+z[:,None,:]*np.sin(phi)
    seam=np.where(np.arange(cross)%(cross//2)==0,.009,0.)[None,:,None]
    return c[:,None,:]+(rr[:,None,:]+seam)*radial
def rubber():
    global loop
    n=C['n'];sides=48;m=n*6;r0=C['diameter']*.5;R=.5*C['ID']+r0
    compound=plain('Carbon black NBR 70',(.0091,.0098,.0107),.402,.008)
    nt=compound.node_tree;bs=nt.nodes['Principled BSDF']
    bs.inputs['Coat Weight'].default_value=.107;bs.inputs['Coat Roughness'].default_value=.362
    tex=nt.nodes.new('ShaderNodeTexNoise');tex.inputs['Scale'].default_value=9.
    tex.inputs['Roughness'].default_value=.71;tex.inputs['Detail'].default_value=4.1
    nt.links.new(nt.nodes.new('ShaderNodeTexCoord').outputs['UV'],tex.inputs['Vector'])
    height=nt.nodes.new('ShaderNodeBump');height.inputs['Distance'].default_value=.012
    height.inputs['Strength'].default_value=.52
    nt.links.new(tex.outputs['Fac'],height.inputs['Height']);nt.links.new(height.outputs['Normal'],bs.inputs['Normal'])
    face=[];uv=[]
    for i in range(m):
        for j in range(sides):
            quad=[(i,j),(i+1,j),(i+1,j+1),(i,j+1)]
            face.append(tuple((u%m)*sides+v%sides for u,v in quad))
            uv.extend([(u*math.tau*R/m,v*math.tau*r0/sides)for u,v in quad])
    p=np.arange(m)*math.tau/m;q=np.arange(sides)*math.tau/sides
    a=(R+r0*np.cos(q))[None,:]
    pts=np.stack((a*np.cos(p[:,None]),a*np.sin(p[:,None]),np.repeat(r0*np.sin(q)[None,:],m,axis=0)),-1)
    loop=mesh('NBR',pts.reshape(-1,3).tolist(),face,compound)
    u=loop.data.uv_layers.new(name='Unrolled compound')
    u.data.foreach_set('uv',np.array(uv,dtype=np.float32).ravel())
    for f in loop.data.polygons:f.use_smooth=True
    loop.data.update()
def update(x):
    n=C['n']
    frames=np.array([x['transforms']['rub'+str(i)]for i in range(n)])
    r0=C['diameter']*.5
    verts=surface(frames,n,C['contraction'],r0,.5*C['ID']+r0)
    loop.data.vertices.foreach_set('co',verts.astype(np.float32).ravel())
    loop.data.update()
