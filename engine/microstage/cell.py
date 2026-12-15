"""Dry microscope calibration slide. Three independent free glass plates, one passive spring-loaded finger and two AC-One tools."""
from .layout import *
from usbbay.station import robot,ROBOT as STOCK
from pistongland.arm import inertia,quaternion
from pistongland.model import mm,create,attr
from xml.etree import ElementTree as ET
from metrology import acone as ac
import mujoco as mj
import sys
GLASS,RACK,BOARD,RAIL,PAD,STOP,HOOK,LEVER,BUTTON,LEFT,RIGHT,JAW0,JAW1,PEN0,PEN1=[1<<j for j in range(15)]
PINCH=JAW0|JAW1;PEN=PEN0|PEN1;ARM=LEFT|RIGHT;HAND=PINCH|PEN
MOUNT=BOARD|RACK|PAD|RAIL|STOP
CLAMP=HOOK|LEVER|BUTTON
FIXTURE=MOUNT|CLAMP
MOVING=HAND|ARM|GLASS
class Scene:
    def __init__(self,c):
        self.c=c;c.check()
        self.root=root=robot()
        opt=root.find('option')
        opt.attrib.update(timestep=attr(c.dt),integrator='implicitfast',cone='elliptic',solver='Newton',
            iterations='42',tolerance='1e-11',gravity=attr([0.,0.,-9.81]),jacobian='sparse',impratio=attr(c.ratio))
        flags=opt.find('flag')
        if flags is None:flags=create(opt,'flag')
        flags.set('multiccd','disable')
        self.w=root.find('worldbody');self.assets=root.find('asset')
        for g in self.w.findall('.//geom'):
            if g.get('contype')!=str(STOCK):continue
            left='left'in((g.get('name')or'')+(g.get('mesh')or''))
            g.set('contype',str(LEFT if left else RIGHT))
            g.set('conaffinity',str(FIXTURE|GLASS|(RIGHT|PEN if left else LEFT|PINCH)))
        self.jaws()
        self.base=self.frame(self.w,'deck',c.at,c.Rm)
        self.station=self.frame(self.base,'stage',c.center)
        self.tray=self.frame(self.base,'cassette',c.tray)
        self.hardware()
        self.release()
        self.rack()
        self.glass()
    def frame(self,p,k,at,R=None,**kw):
        if R is not None:kw['quat']=quaternion(R)
        return create(p,'body',name=k,pos=mm(at),**kw)
    def geometry(self,p,k,ty,cat,mask,mu=.27,**kw):
        priority=5 if cat&HAND else 4 if cat&CLAMP else 3 if cat&(RACK|RAIL|PAD|STOP)else 2 if cat==GLASS else 1
        return create(p,'geom',name=k,type=ty,contype=cat,conaffinity=mask,priority=priority,condim=3,
            friction=[mu,.00012,.000005],solref=[self.c.tau*1.e-6,1.],solimp=[.81,.977,.000033,.5,2],**kw)
    def box(self,p,k,mid,dims,*a,**kw):
        return self.geometry(p,k,'box',*a,pos=mm(mid),size=mm(dims)*.5,**kw)
    def round(self,p,k,r,start,end,*a,ty='capsule'):
        return self.geometry(p,k,ty,*a,fromto=mm([*start,*end]),size=r*.001)
    def mesh(self,p,k,v,*a):
        create(self.assets,'mesh',name=k,vertex=mm(v).ravel(),inertia='convex')
        return self.geometry(p,k,'mesh',*a,mesh=k)
    def jaws(self):
        c=self.c
        for j,names in enumerate((('left_link7','left_link8'),('right_link17','right_link18'))):
            s='right'if j else'left'
            L=c.Rm.T@c.orient(j)@TCP_AXES.T
            for i,k in enumerate(names):
                sign=(c.rsign if j else c.lsign)*(1-2*i)
                pos=(dual.site(s+'_tcp').pos-dual.body(k).pos)*1.e3-L.T@c.arm_shift(j)
                parent=self.w.find(".//body[@name='%s']"%k);name=('probe'if j else'edge')+str(i)
                tip=self.frame(parent,name,pos,L.T,gravcomp=1.)
                create(tip,'site',name=name,size=.00012)
                tp=c.arm_shift(j);ahead=Ry(c.rtheta if j else c.ltheta)[:,2]
                inertia(tip,.0102 if j else .0127,tp*.54+ahead*1.4,[21. if not j else 10.,4.,28.])
                cats=(PEN0,PEN1)if j else(JAW0,JAW1)
                mask=FIXTURE|GLASS|cats[1-i]|(LEFT|PINCH if j else RIGHT|PEN)
                args=(cats[i],mask,.167 if j else c.shoe_mu)
                if j:
                    # The front probe works on the tab, the spare finger is deliberately shorter.
                    down=5.9 if sign<0 else 8.3
                    if sign<0:
                        self.round(tip,name+'tip',c.stylus,[0.,c.right_gap*.5,-1.8],[0.,c.right_gap*.5,7.25],*args)
                        self.box(tip,name+'joint',[0.,3.8,8.2],[4.1,9.8,3.7],*args)
                    self.box(tip,name+'base',[0.,sign*.38,down+4.],[6.,2.7,8.],*args)
                else:
                    self.box(tip,name+'rubber',[0.,sign*(.29-c.inset),0.],[c.pad_length,.58,c.shoe],*args)
                    if c.cradle:
                        for jz,hz in enumerate((-1.,1.)):
                            # Shallow opposing ledges capture 0.425 mm of the frosted edge with 49 um nominal clearance per face.
                            self.box(tip,name+'ledge'+str(jz),[0.,sign*(.32-c.inset-.5*c.depth),hz*(.5*c.tunnel+.174)],
                                     [c.pad_length,.64+c.depth,.348],*args)
                    self.box(tip,name+'blade',[0.,sign*1.17,1.95],[15.2,1.58,4.68],*args)
                    self.box(tip,name+'shank',[0.,sign*1.17,7.16],[9.7,2.01,8.16],*args)
                lower=10.;end=tp+ahead*7.1;W=3.03 if j else 4.84
                pts=[(x,y*sign,lower)for x,y in product((-W,W),(-.93,1.62)if j else (.16,2.1))]
                pts.extend((end[0]+x,y*sign,end[2])for x,y in product((-4.,4.),(.0,3.22)))
                self.mesh(tip,name+'web',pts,*args)
    def hardware(self):
        c=self.c;b=self.base;p=self.station
        a=(BOARD,MOVING)
        self.box(self.w,'worktop',[393.,0.,-10.],[980.,1200.,20.],*a)
        self.box(b,'base',[0.,0.,-(c.Z+32.)*.5],[348.,212.,c.Z-32.],*a)
        self.box(p,'xybase',[0.,0.,-24.],[172.,147.,16.],*a)
        self.box(p,'slider',[0.,0.,-14.],[155.,134.,6.],*a)
        # Through-aperture of width 36 by 22. Glass rests on four raised lands outside the optical field.
        for j,u in enumerate((-1,1)):
            self.box(p,'rim'+str(j),[u*49.,0.,-6.25],[62.,112.,9.5],*a)
            self.box(p,'edgebar'+str(j),[0.,u*33.5,-6.25],[36.,45.,9.5],*a)
            for i,x in enumerate((-28.5,26.5)):
                self.box(p,'land'+str(2*i+j),[x,7.81*u,-.79],[5.8,4.44,1.58],PAD,MOVING,c.support_mu)
        for n,x in enumerate((-24.5,12.8)):
            self.box(p,'datum'+str(n),[x,-13.-c.sidewall*.5,.08],[5.84,c.sidewall,2.99],RAIL,MOVING,c.guide_mu)
        self.box(p,'fixed',[0.,-17.06,-.85],[69.,6.12,1.35],*a)
        self.box(p,'end',[-38.-c.fixed_guard*.5,.0,.13],[c.fixed_guard,15.4,3.22],STOP,MOVING,c.guide_mu)
        self.box(p,'fixedend',[-42.2,-1.,-1.01],[5.5,26.,.94],*a)
        # The lens is below the glass and cannot push on the region under inspection.
        self.round(p,'objective',9.82,[0.,0.,-13.],[0.,0.,-5.18],*a,ty='cylinder')
        x,y=c.pivot
        self.round(p,'hinge',3.7,[x,y,-1.57],[x,y,6.1],*a,ty='cylinder')
    def release(self):
        c=self.c;x,y=c.pivot
        p=self.frame(self.station,'finger',[x,y,0.])
        create(p,'joint',name='finger_hinge',type='hinge',axis=[0.,0.,1.],damping=c.loss,stiffness=c.spring,
             springref=-c.offset,range=[-.001,.004 if c.jam else .277],limited='true',solreflimit=[.00027,1.])
        inertia(p,.00965,[9.1,4.1,2.5],[72.,11.,4.])
        # Passive finger has a swept-up spine, a polymer contact nose and a tab outside the working area.
        a=(LEVER,MOVING,.235)
        self.box(p,'tail',[-c.handle_rad*.5,.0,2.65],[c.handle_rad,4.,3.6],*a)
        self.box(p,'elbow',[1.2,3.91,2.65],[6.87,11.93,3.6],*a)
        self.box(p,'spine',[24.,8.62,2.65],[42.1,4.73,3.6],*a)
        self.box(p,'flange',[c.slide_rad,4.74,2.65],[4.26,9.92,3.6],*a)
        if not c.missing:
            self.round(p,'rubber',c.nose,[c.slide_rad,0.,-.83],[c.slide_rad,0.,4.76],HOOK,MOVING,.239,ty='cylinder')
        self.round(p,'button',c.heel,[-c.handle_rad,0.,c.handle_z-c.handle_h*.5],
            [-c.handle_rad,0.,c.handle_z+c.handle_h*.5],BUTTON,MOVING,.166,ty='cylinder')
    def rack(self):
        p=self.tray;c=self.c;a=(RACK,MOVING,c.tray_mu)
        # Pull the slide clear of the short retaining lips before lifting it.
        self.box(p,'tray',[0.,0.,-24.5],[90.,c.pitch*3.+13.,39.],*a)
        self.box(p,'stopbar',[-40.,0.,-.89],[3.35,c.pitch*3.+2.,7.82],*a)
        for j in range(3):
            y=c.pitch*(j-1)
            for i,s in enumerate((-1.,1.)):
                suffix=str(j)+'_'+str(i)
                self.box(p,'runner'+suffix,[0.,y+9.*s,-2.5],[78.,3.89,5.],*a)
                self.box(p,'slot'+suffix,[-11.,y+(13.+c.tray_clear+1.12)*s,-.97],[54.,2.24,7.74],*a)
                overlap=c.overlap+.31
                self.box(p,'clip'+suffix,[-38.31+.5*overlap,y+10.26*s,c.thick+c.upper+.598],[overlap,8.29,1.196],*a)
        for j in range(4):
            self.box(p,'wall'+str(j),[.0,c.pitch*(j-1.5),-1.96],[96.,1.42,6.08],*a)
    def glass(self):
        c=self.c
        for j in range(3+int(c.twin>=0)):
            slot=j if j<3 else c.twin;pt=c.initial_slide(slot);angle=0.
            if slot==c.target_slot:
                x,y,angle=c.initial;pt=pt+[x,y,0.]
            if j==3:pt=pt+[.0,0.,c.thick+.009]
            R=c.Rm@Rz(angle+180.*(j==c.flip))
            p=self.frame(self.w,'glass'+str(j),c.world(pt),R)
            create(p,'freejoint',name='loose'+str(j))
            dims=[c.length,c.width,c.thick]
            inertia(p,c.mass,[0.,0.,0.],dims)
            self.box(p,'pane'+str(j),[0.,0.,0.],dims,GLASS,MOVING|FIXTURE,c.glass_mu)
    def compile(self):
        self.xml=ET.tostring(self.root,encoding='unicode')
        self.m=m=mj.MjModel.from_xml_string(self.xml)
        ac.validate(m)
        n=3+int(self.c.twin>=0)
        assert m.nq==17+7*n and m.nv==17+6*n and m.neq==m.ntendon==m.nmocap==0 and m.nu==16
        assert m.ncam==3 and np.all(m.cam_bodyid>0)and m.joint('finger_hinge').id==16 and m.joint('loose0').id==17
        for j in range(n):
            bid=m.body('glass'+str(j)).id
            assert m.body_gravcomp[bid]==0 and abs(m.body_mass[bid]-self.c.mass)<1.e-9
        return self
class Rig(Arms):
    def __init__(self,c):
        self.c=c;u=Scene(c).compile();self.xml=u.xml
        super().__init__(u.m)
        self.names=[self.m.geom(i).name for i in range(self.m.ngeom)]
        self.reset()
    def desired(self,u,q=None,yaw=0.):
        c=self.c
        return np.r_[self.one(Frame(c,yaw),0,u[:4],None if q is None else q[:8]),self.one(Frame(c),1,u[4:8],None if q is None else q[8:])]
    def hits(self):
        return [(self.names[i],self.names[j],round(-z*1.e3,6))for (i,j),z in zip(self.d.contact.geom,self.d.contact.dist)]
    def verify(self,u):
        c=self.c
        for j in range(2):
            s=c.rsign if j else c.lsign
            for i in range(2):
                t=self.d.site(('probe'if j else'edge')+str(i))
                expected=u[j*4:j*4+3]+np.array([0.,s*(1-2*i)*u[j*4+3]*.5,0.])
                np.testing.assert_allclose(c.local(t.xpos),expected,rtol=0.,atol=5.e-6)
                np.testing.assert_allclose(t.xmat.reshape(3,3),c.Rm,rtol=0.,atol=1.e-7)
    def reset(self):
        c=self.c;m=self.m;d=self.d
        mj.mj_resetData(m,d)
        d.ctrl[:]=d.qpos[:16]=self.desired(c.home)
        mj.mj_forward(m,d)
        if d.ncon:raise ValueError(('initial contact',self.hits()[:12]))
        self.verify(c.home)
if __name__=='__main__':
    c=Deck(**json.loads(sys.argv[1])if len(sys.argv)>1 else{})
    x=Rig(c);m=x.m
    print('compiled',m.nq,m.nv,m.ngeom,m.nmeshface,m.nu,m.neq,m.ncam,'mass',c.mass)
    print('limits',[margin(x,c,j)for j in range(2)])
    for i in range(6):
        a=c.home
        pt=c.grasp(i)if i<3 else c.socket+[0.,3. if i==3 else .24,.12]
        a[:3]=pt;a[3]=26.48;a[4:7]=c.presspoint()+[0.,1.,0.]
        x.d.qpos[:16]=x.desired(a)
        if i>=3:
            x.d.qpos[24:27]=.001*c.world(pt-[c.grip,0.,0.]);x.d.qpos[16]=.20 if i<=4 else .05
        mj.mj_forward(m,x.d);x.verify(a)
        print(i,x.hits()[:9])
