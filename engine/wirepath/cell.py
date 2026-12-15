"""Mounting plate, passive snap levers, a fixed branch outlet and AC-One's two removable jaw tools."""
from .layout import *
from usbbay.station import robot,ROBOT as STOCK
from pistongland.arm import inertia
from metrology import acone as ac
CORD,BOOT,BOARD,GUARD,FEED,SADDLE,LIP0,LIP1,LEFT,RIGHT,SHOE0,SHOE1,HOOK0,HOOK1,BED=[1<<j for j in range(15)]
LIPS=LIP0|LIP1
GRIP=SHOE0|SHOE1
CAGE=HOOK0|HOOK1
ARM=LEFT|RIGHT
ROBOT=GRIP|CAGE|ARM
LIVE=ROBOT|CORD|BOOT
FIXTURE=SADDLE|FEED|GUARD|BOARD|BED|LIPS
def pair_lohi(j):return ((SHOE0,SHOE1),(HOOK0,HOOK1))[j]
class Kit:
    def __init__(self,c):
        self.c=c
        self.root=root=robot()
        configure(c,root)
        self.w=root.find('worldbody');self.assets=root.find('asset')
        for g in self.w.findall('.//geom'):
            if g.get('contype')!=str(STOCK):continue
            left='left'in((g.get('name')or'')+(g.get('mesh')or''))
            g.set('contype',str(LEFT if left else RIGHT))
            g.set('conaffinity',str(FIXTURE|CORD|BOOT|(CAGE|RIGHT if left else GRIP|LEFT)))
        self.jaws()
        self.body=self.frame(self.w,'cell',c.at,c.Rm)
        self.bench()
        self.clips()
        self.lead()
    def frame(self,p,k,at,R=None,**kw):
        if R is not None:kw['quat']=quat(R)
        return create(p,'body',name=k,pos=mm(at),**kw)
    def geom(self,p,k,ty,cat,mask,mu=.25,**kw):
        c=self.c
        # The higher priority selects the contact material at a jacket-to-tool interface.
        priority=5 if cat&(GRIP|CAGE)else 4 if cat&LIPS else 3 if cat&(SADDLE|FEED|BED)else 2 if cat&(CORD|BOOT)else 1
        return create(p,'geom',name=k,type=ty,contype=cat,conaffinity=mask,priority=priority,condim=3,
            friction=[mu,.00017,.000007],solref=[c.tau*1.e-6,1.],solimp=[.81,.982,.00011,.5,2],**kw)
    def box(self,p,k,mid,dims,*kw):
        return self.geom(p,k,'box',*kw,pos=mm(mid),size=mm(dims)*.5)
    def mesh(self,p,k,v,*kw):
        create(self.assets,'mesh',name=k,vertex=mm(v).ravel(),inertia='convex')
        return self.geom(p,k,'mesh',*kw,mesh=k)
    def round(self,p,k,r,start,end,*kw,ty='capsule'):
        return self.geom(p,k,ty,*kw,fromto=mm([*start,*end]),size=r*.001)
    def jaws(self):
        c=self.c
        for j,names in enumerate((('left_link7','left_link8'),('right_link17','right_link18'))):
            s='right'if j else'left'
            L=c.Rm.T@c.orient(j)@TCP_AXES.T
            for i,k in enumerate(names):
                sign=(c.rsign if j else c.lsign)*(1-2*i)
                pos=(dual.site(s+'_tcp').pos-dual.body(k).pos)*1.e3-L.T@c.arm_shift(j)
                parent=self.w.find(".//body[@name='%s']"%k);name=('cage'if j else'pinch')+str(i)
                tip=self.frame(parent,name,pos,L.T,gravcomp=1.)
                create(tip,'site',name=name,size=.00012)
                tp=c.arm_shift(j);ahead=Ry(c.rtheta if j else c.ltheta)[:,2]
                inertia(tip,.0147 if j else .0122,tp*.54+ahead*1.4,[21. if j else 12.,4.,29. if j else 22.])
                cat=pair_lohi(j)[i]
                mask=FIXTURE|CORD|BOOT|pair_lohi(j)[1-i]|(LEFT|GRIP if j else RIGHT|CAGE)
                args=(cat,mask,c.cage_mu if j else c.tread)
                if j:
                    # Two U-shaped toes straddle one clip. Interior allows axial cable slip.
                    for h,x in enumerate((-6.35,6.35)):
                        code=name+'toe'+str(h)
                        self.box(tip,code+'back',[x,.88*sign,3.3],[3.16,1.76,12.7],*args)
                        for w,edge in enumerate((-1.,1.)):
                            z=2.49*edge
                            self.box(tip,code+'pad'+str(w),[x,-.503*sign,z],[3.16,1.046,1.12],*args)
                            self.round(tip,code+'end'+str(w),.56,[x-1.,-1.026*sign,z],[x+1.,-1.026*sign,z],*args)
                    self.box(tip,name+'bridge',[0.,.88*sign,9.2],[15.86,1.76,2.26],*args)
                else:
                    self.box(tip,name+'sole',[0.,1.02*sign,3.6],[11.2,1.96,13.6],*args)
                    for h,(x,z)in enumerate(product((-3.92,3.92),(-2.08,2.08))):
                        self.geom(tip,name+'pad'+str(h),'sphere',*args,pos=mm([x,0.,z]),size=.00047)
                lower=9.55;end=tp+ahead*6.6;W=5.5 if not j else 6.74
                pts=[(x,y*sign,lower)for x,y in product((-W,W),(.0,1.75))]
                pts.extend((end[0]+x,y*sign,end[2])for x,y in product((-4.01,4.01),(.0,3.12)))
                self.mesh(tip,name+'web',pts,*args)
    def bench(self):
        a=self.body;c=self.c;level=c.origin[2]
        self.box(self.w,'bench',[410.,0.,-11.],[990.,1220.,22.],BOARD,LIVE)
        self.box(a,'housing',[0.,0.,-.5*(c.Z+5.)],[414.,194.,c.Z-5.],BOARD,LIVE)
        self.box(a,'datum',[0.,0.,-2.5],[427.,211.,5.],BOARD,LIVE)
        self.box(a,'isolator',c.bridge,c.box,GUARD,LIVE)
        self.round(a,'corner',10.55,[-64.,11.,.0],[-64.,11.,19.5],GUARD,LIVE,ty='cylinder')
        # Source bed is slotted for both cage fingers. The receiver supports only the overmold.
        h=level-c.r-c.clearance
        for j,(lo,hi)in enumerate(((c.origin[0],c.feeder[0]-12.),(c.feeder[0]+12.,c.boot[0]-c.lead-4.))):
            self.box(a,'trestle'+str(j),[(lo+hi)*.5,c.origin[1],h*.5],[hi-lo,10.6,h],FEED,LIVE,c.deck_mu)
        for i,(pt,cat)in enumerate(((c.boot,FEED),(c.terminal,BED))):
            z=level-4.5-c.clearance
            self.box(a,'land'+str(i),[*pt[:2],z*.5],[17.8,8.62,z],cat,LIVE,.36)
        x,y,z=c.origin
        self.box(a,'junction',[x-24.,y,9.],[36.,31.,18.],BOARD,LIVE)
        self.round(a,'gland',5.61,[x-6.3,y,z],[x-1.98,y,z],BOARD,ROBOT|BOOT,ty='cylinder')
    def clips(self):
        c=self.c
        for j,pt in enumerate(c.gates):
            name='keeper'+str(j);plate=self.frame(self.body,name,[*pt[:2],0.])
            w=c.clip_width;z=pt[2];level=z-c.r-.035
            self.box(plate,name+'foot',[0.,0.,1.53],[7.84,15.9,3.06],SADDLE,LIVE,c.clip_mu)
            self.box(plate,name+'support',[0.,0.,(level+2.8)*.5],[w,3.79,level-2.8],SADDLE,LIVE,c.clip_mu)
            for i,sign in enumerate((1,-1)):
                code='ear'+str(j)+str(i)
                y=3.31;pivot=3.1
                part=self.frame(plate,code,[0.,y*sign,pivot])
                create(part,'joint',name=code,type='hinge',axis=[-sign,0.,0.],damping=c.drag,stiffness=c.hinge,
                       range=[-.002,.002 if j==c.jam else .2618],limited='true',solreflimit=[.00028,1.])
                inertia(part,.00038,[0.,-.127*sign,5.61],[w,2.13,11.1])
                args=(LIP0<<i,LIVE,c.clip_mu)
                def loft(s,profile):
                    vertices=[(x,(v-y)*sign,h-pivot)for x in (-w*.5,w*.5)for v,h in profile]
                    self.mesh(part,code+s,vertices,*args)
                a=c.throat*.5+c.lip;top=z+c.rise
                inner=c.r+c.ease
                loft('post',[(2.12,3.13),(4.2,3.13),(3.96,top),(inner,z+.36),(inner,z-.73)])
                if j==c.broken:continue
                loft('ramp',[(a,top-.03),(a+c.lip*.85,top-c.lip),(3.96,top-.65),(5.05,top+2.74),(4.21,top+2.74),(a-.238,top+.29)])
                self.round(part,code+'nib',c.lip,[-w*.5+c.lip,(a-y)*sign,top-pivot],
                           [w*.5-c.lip,(a-y)*sign,top-pivot],*args)
    def lead(self):
        c=self.c
        anchor=self.frame(self.body,'outlet',c.origin)
        def cord(i,p):
            self.round(p,'line'+str(i),c.r,[0.,0.,0.],[c.h,0.,0.],CORD,FIXTURE|LIVE,c.jacket)
        tip=chain(c,anchor,cord)
        terminal=self.frame(tip,'plug',[c.h+c.lead,0.,0.])
        inertia(terminal,.0048,[3.42,0.,0.],[32.,10.2,9.5])
        args=(BOOT,FIXTURE|ROBOT|CORD,.427)
        self.box(terminal,'overmold',[0.,0.,0.],[18.,c.boot_width,9.],*args)
        self.round(terminal,'relief',3.2,[-c.lead,0.,0.],[-8.,0.,0.],*args,ty='cylinder')
        self.round(terminal,'collar',4.48,[9.,0.,0.],[18.,0.,0.],*args,ty='cylinder')
        self.round(terminal,'outlet_cap',3.88,[18.,0.,0.],[21.,0.,0.],*args,ty='cylinder')
    def compile(self):
        self.xml=ET.tostring(self.root,encoding='unicode')
        self.m=m=mj.MjModel.from_xml_string(self.xml)
        ac.validate(m)
        assert m.nq==22+4*self.c.n and m.nv==22+3*self.c.n and m.neq==0 and m.ntendon==0
        assert m.nu==16 and np.all(m.cam_bodyid>0)and m.joint('flex0').id==22 and not m.nmocap
        assert np.all(m.body_gravcomp[m.body('span0').id:]==0.)
        assert abs(m.body_subtreemass[m.body('span0').id]-self.c.kg_per_m*.001*self.c.length-.0048)<1.e-10
        return self
class Rig(Arms):
    def __init__(self,c):
        self.c=c;kit=Kit(c).compile();self.xml=kit.xml
        super().__init__(kit.m)
        self.names=[self.m.geom(i).name for i in range(self.m.ngeom)]
        self.reset()
    def desired(self,u,q=None):
        f=Frame(self.c)
        return np.r_[self.one(f,0,u[:4],None if q is None else q[:8]),self.one(f,1,u[4:8],None if q is None else q[8:])]
    def hits(self):
        return [(self.names[i],self.names[j],round(-z*1.e3,6))for (i,j),z in zip(self.d.contact.geom,self.d.contact.dist)]
    def verify(self,u):
        c=self.c
        for j in range(2):
            s=c.rsign if j else c.lsign
            for i in range(2):
                t=self.d.site(('cage'if j else'pinch')+str(i))
                expected=u[j*4:j*4+3]+np.array([0.,s*(1-2*i)*u[j*4+3]*.5,0.])
                np.testing.assert_allclose(c.local(t.xpos),expected,rtol=0.,atol=6.e-6)
                np.testing.assert_allclose(t.xmat.reshape(3,3),c.Rm,rtol=0.,atol=1.e-7)
    def reset(self):
        c=self.c;d=self.d;m=self.m
        mj.mj_resetData(m,d)
        d.ctrl[:]=d.qpos[:16]=self.desired(c.home)
        mj.mj_forward(m,d)
        if d.ncon:raise ValueError(('initial contact',self.hits()[:12]))
        self.verify(c.home)
        np.testing.assert_allclose(c.local(d.body('plug').xpos),c.boot,rtol=0.,atol=1.e-8)
if __name__=='__main__':
    c=Plate(**json.loads(sys.argv[1])if len(sys.argv)>1 else{})
    x=Rig(c);m=x.m
    print('compiled',m.nq,m.nv,m.ngeom,m.nmeshface,m.nu,m.neq,m.ncam,flush=True)
    print('limits',[margin(x,c,j)for j in range(2)],flush=True)
    q=None
    for i in range(5):
        u=c.home
        if i:
            u[:3]=c.boot if i==1 else c.terminal
            u[4:7]=c.feeder if i==1 else c.gates[i-2]
            u[3]=11.;u[7]=4.3
        q=x.desired(u,q)
        x.d.qpos[:16]=q;mj.mj_forward(m,x.d);x.verify(u)
        print(i,'near',len(x.hits()),x.hits()[:9],flush=True)
