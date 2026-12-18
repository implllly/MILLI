"""Mount a pair of high-friction strips on each existing AC-One jaw."""
from .gauge import *
from usbbay.station import robot,solve,ROBOT as STOCK
from precisionbench.servo import Servo,pack
from precisionbench import ProtocolSpec
from types import SimpleNamespace
from edgekey.dynamics import inertial
def toolset(a):
    c=a.c;doc=a.root;active='left' if c.hand=='L' else'right'
    for g in doc.findall('.//worldbody//geom'):
        if g.get('contype')!=str(STOCK):continue
        selected=active in ((g.get('name')or'')+(g.get('mesh')or''))
        g.set('contype',str(ARM if selected else IDLE))
        g.set('conaffinity',str(HARD|UNIT|(IDLE if selected else ARM|JAW)))
    links=('left_link7','left_link8') if c.hand=='L' else ('right_link17','right_link18')
    if c.reverse:links=links[::-1]
    for i,n in enumerate(links):
        s=1-2*i;f=-1 if c.reverse else 1
        b=doc.find(".//body[@name='%s']"%n)
        if c.hand=='L':anchor=[69.,-s*25.424*f,6.2702+i*.0001]
        else:
            local=1.e3*np.fromstring(b.get('pos'),sep=' ')
            tcp=1.e3*np.fromstring(doc.find(".//site[@name='right_tcp']").get('pos'),sep=' ')
            anchor=tcp-local
        v=body(b,'strip%d'%i,anchor)
        addrot(v,Ry(-90.)@np.diag([f,f,1.]))
        v.set('gravcomp','1')
        inertia(v,.00215,[0,s*.84,0],30.,2.1,10.)
        a.pad(v,s);node(v,'site',name='grip%d'%i,pos=(0.,0.,0.),size=.00015)
class Panel:
    geometry=Geometry
    def __init__(self,c=Design()):
        self.c=c;self.a=0 if c.hand=='L'else 8
        root=robot();a=self.geometry(c,root);toolset(a);a.fixture(True)
        self.xml=xml.tostring(root,encoding='unicode')
        self.m=m=a.model();self.d=d=mj.MjData(m)
        assert m.nu==16 and not m.neq and np.all(m.actuator_trnid[:,0]==np.arange(16))
        assert not any(m.body_gravcomp[m.body(k).id]for k in ('base_relay','shoe'))
        self.names=[m.geom(i).name for i in range(m.ngeom)]
        self.tip='left_tcp'if self.a==0 else'right_tcp'
        self.ik=Servo(self,ProtocolSpec(command='joint',observation='proprio',cameras=(),hz=100))
        if len(c.idle)==4:
            self.idle=solve(c.idle[:3],'R' if self.a==0 else'L',math.radians(c.idle[3]),27.)
        elif len(c.idle)==6:
            self.idle=pack(np.array(c.idle),.027)
        else:raise ValueError('waiting arm must specify joint angles or a parked TCP')
        self.reset()
    def reset(self):
        mj.mj_resetData(self.m,self.d);self.place(self.c.park)
    def control(self,u,prev=None):
        c=self.c;pt=c.world(c.tcp_local(u))
        mat=c.R@angle(u[3]+c.cant)@np.diag([1.,-1.,-1.]if c.reverse else[-1.,1.,-1.])
        q=solve(pt,c.hand,math.radians(c.yaw-180.*c.reverse),u[4])[:6]if prev is None else prev[self.a:self.a+6]
        q=pack(self.ik.solve_fixture(pt*.001-self.ik.base,mat,q),u[4]*.001)
        ctrl=np.r_[q,self.idle]if self.a==0 else np.r_[self.idle,q]
        if np.any(ctrl<self.m.actuator_ctrlrange[:,0])or np.any(ctrl>self.m.actuator_ctrlrange[:,1]):raise ValueError(('servo range',ctrl.round(4)))
        return ctrl
    def place(self,u,prev=None):
        q=self.control(u,prev);self.d.qpos[:16]=q;self.d.ctrl[:]=q
        mj.mj_forward(self.m,self.d)
        return q
    def tool(self):
        d=self.d;c=self.c
        a,b=[c.R.T@(d.site('grip%d'%k).xpos*1.e3-c.at)for k in range(2)]
        mat=c.R.T@d.site('grip0').xmat.reshape(3,3)@angle(-c.cant)
        return np.r_[.5*(a+b)-mat@c.grip,-Rot.from_matrix(mat).as_euler('xyz',degrees=True)[1],(a-b)@mat[:,1]]
    def obstacles(self):
        return {self.names[i]+'/'+self.names[j]:round(-float(d)*1.e6,1) for (i,j),d in zip(self.d.contact.geom,self.d.contact.dist)
                if max(self.m.geom_contype[[i,j]])>=JAW}
    def pose(self):return frame(self.c,self.d)
def dry(c,p=Motion(),detail=False):
    x=Panel(c);m=x.m;high=0;prev=None;limit=1000.;blocked=[];phase=None
    for i,(k,u)in enumerate(plan(c,p)):
        if i%32:continue
        v=u.copy();v[4]=max(v[4],c.width+2*c.pad+.18)
        q=x.place(v,prev);prev=q
        high=max(high,np.abs(x.tool()-v).max())
        # In the dry check only, move the pickup silhouette with the commanded tool.
        # This diagnostic produces no rollout, score or usable state.
        if k in ('lift','carry','approach','lower','thread','hang','snap','dwell','pull','check','relax','release','free','retreat','verify'):
            z=x.d.joint('free_base').qpos
            hold=v if k not in ('free','retreat','verify')else np.array([0,c.bay,0.,0.])
            z[:3]=mm(c.world(hold[:3]));z[3:]=np.roll(Rot.from_matrix(c.R@angle(hold[3])).as_quat(),1)
            mj.mj_forward(m,x.d)
        hits=x.obstacles()
        if hits:blocked.append((k,hits))
        margin=np.minimum(q-m.actuator_ctrlrange[:,0],m.actuator_ctrlrange[:,1]-q)
        limit=min(limit,np.min(margin[x.a:x.a+6]))
        if detail and k!=phase:print(i,k,v.round(2),round(limit,3),q[x.a:x.a+6].round(4),hits,flush=True)
        phase=k
    return high,limit,len(blocked),blocked[:2]
if __name__=='__main__':print(dry(Design(**(json.loads(sys.argv[1]) if len(sys.argv)>1 else{})),detail=True))
