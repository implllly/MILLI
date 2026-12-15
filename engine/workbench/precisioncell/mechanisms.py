"""Constrained assemblies, passive cable links and a hinged enclosure."""
from .scene import *
def hanoi(s):
    # A support is determined by the physical stack, never teleported.
    b=s.b
    sign=s.r.choice([-1,1])
    radius=(3.65,4.2,4.6)[s.level]
    for j,(n,col)in enumerate(zip('ABC',('ivory','amber','green'))):
        p=v(s.r.uniform(-16,16),sign*63*(j-1),0)+s.jitter(1.6)
        s.site(n,p,tol=5.7-radius)
        ring(b,p+z(.09),25,22,.18,col)
        cyl(b,p+z(21.),radius,42.,'steel',n='post_'+n)
        cyl(b,p+z(42.09),radius*.85,.18,col,vis=True)
    positions={'':('A','A','A'),'one':('A','A','B'),'two':('A','B','B'),'last':('C','C','A')}[s.ic]
    heights=dict(A=0.,B=0.,C=0.)
    for dst,n,r,c,m in zip(positions,('large','medium','small'),(19.,15.,10.8),('silver','blue','red'),(26,19,12)):
        p=s.local(s.sites[dst].at)+z(heights[dst])
        disk=s.mount(n,'ring',p,(r*2,r*2,13),c,m,grasp=.4,radius=5.7)
        # Four machined lands, each standing 0.16 mm proud on the underside.
        # Keep the through bore and total height. The outer ring never becomes a solid cylinder.
        for g in disk.findall('geom'):
            if g.get('group')=='2':continue
            xyz=np.fromstring(g.get('pos'),sep=' ');xyz[2]+=.000080
            size=np.fromstring(g.get('size'),sep=' ');size[2]-=.000080
            g.set('size',' '.join(map(str,size)));g.set('pos',' '.join(map(str,xyz)))
        r=s.items[n].width/2
        for j in range(4):
            a=pi/4+j*pi/2
            q=R(a)@v(.5*(r+5.7),0,-6.5+.8)
            geom(disk,'sphere',(.8,),q,'steel',m=.001,mu=s.mu)
        heights[dst]+=13.014
def case(s):
    b=s.b
    dr=s.r.choice([-1,1])
    center=v(-19,dr*39,0)+s.jitter(2.)
    anchor=center+v(31,0,26.)
    frame(b,center+z(11.),58,61,3.8,22.,'navy',vis=False)
    frame(b,center+z(22.09),59,62,1.7,.18,'steel')
    frame(b,center+z(.09),30,29,2.,.18,'ivory')
    s.site('case_slot',center,tol=6.)
    home=v(-31,-dr*52,0)+s.jitter(5.)
    s.site('home_chip',home)
    frame(b,home+z(.06),29,28,1.4,.12,'green')
    s.mount('chip','box',center if s.ic in ('loaded','stored')else home,(24,20,19),'green',18,grasp=2.)
    at=s.at(*anchor)
    cover=body(s.w,'cover',at,s.phi)
    add(cover,'joint',name='cover_hinge',type='hinge',axis='0 1 0',range='0 1.74',damping=.004,
        armature=.00007,frictionloss=.024,solreflimit='.003 1')
    box(cover,(-32,0,0),(64,68,4),'steel',m=18*s.mass,n='lid_plate')
    frame(cover,(-32,0,2.08),53,56,1,.16,'wire')
    for k in (-1,1):
        box(cover,(-1,23*k,0),(8,12,4),'navy',m=1)
        bolt(cover,(-51,27*k,2.1))
    # The handle stays round about the hinge axis. Contact planes are normal to Y.
    box(cover,(-51,0,8),(8,10,12),'wire',m=2)
    h=cyl(cover,(-51,0,17),8,16,'teal',m=4,n='lid_handle')
    h.set('euler',f'{pi/2} 0 0')
    s.init['cover_hinge']=1.65 if s.ic in ('open','loaded') else 0.
    s.items['cover']=Item('cover','hinge',16,16,at,s.phi,0,q0=s.init['cover_hinge'],axis=v(-51,0,17))
    s.travel['cover']={'up':1.65,'down':.015}

def harness(s):
    b=s.b
    flip=s.r.choice([-1.,1.])
    p0=v(0,-69,3.3)+s.jitter(1.)
    points=[p0]+[v(x*flip,y,3.3) for x,y in ((-19,-58),(-27,-42),(-23,-27),(-14,-14),
                  (-2,-3),(10,10),(13,24),(11,37),(0,48))]
    # Housing ends behind the anchored ball joint, without overlap.
    plug_base=p0-8.6*(points[1]-p0)/np.linalg.norm(points[1]-p0)
    cyl(b,plug_base+z(.8),6.0,8.2,'navy')
    bolt(b,plug_base+z(5.1),2.6)
    parent=b
    for k,(a,q)in enumerate(zip(points[:-1],points[1:])):
        delta=q-a;length=np.linalg.norm(delta)
        node=body(parent,'segment_'+str(k),a if k==0 else a-points[k-1])
        add(node,'joint',name='braid_'+str(k),type='ball',damping=.000011,armature=1.5e-7,
            stiffness=.000028,limited='true',range='0 2.22')
        # Local Z of each capsule follows the link, using a rotation about Y then Z.
        g=geom(node,'capsule',(2.25,length*.5),delta*.5,'ink',m=.87*s.mass,mu=.38)
        u=delta/length
        g.set('quat'," ".join(map(str,(math.sqrt(.5),-u[1]*math.sqrt(.5),u[0]*math.sqrt(.5),0))))
        g.attrib.pop('euler')
        parent=node
    p=points[-1]+v(0,10,5.62)
    node=body(parent,'plug',p-points[-2])
    add(node,'joint',name='strain_relief',type='ball',pos='0 -.010 -.00562',armature=1.e-7,
        damping=.000019,stiffness=.000023)
    box(node,(0,0,0),(24,19,17.8),'fuse',m=18.*s.mass,mu=s.mu)
    for j in range(-2,3):
        box(node,(j*3,0,8.96),(1.2,11,.12),'ivory',vis=True)
    s.items['plug']=Item('plug','tether',19.,17.8,s.at(*p),s.phi,1.5)
    home=v(p[0],p[1],0.)
    frame(b,home+z(.08),31,26,1.5,.16,'ivory');s.site('home_plug',home,tol=6.)
    for sign,n,c in [(1,'red_bay','red'),(-1,'blue_bay','blue')]:
        u=v(45*flip*sign,14,0)+s.jitter(1.)
        # The lead exits through the open back edge.
        for k in (-1,1):box(b,u+v(k*19,0,1.55),(3,29,3.1),c)
        box(b,u+v(0,15.5,1.55),(41,3,3.1),c)
        s.site(n,u,tol=5.)
