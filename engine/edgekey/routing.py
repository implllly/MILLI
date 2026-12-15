"""Deconflict the two manipulators by waiting to bring in the turn tool until the module seats."""
from .layout import *
@dataclass(frozen=True)
class Rig(Setup):
    stand:float=189.
    reach:float=296.
    def park(self):
        tc=np.array([self.reach,-self.stand,127.])
        return self.R.T@(tc-self.at-Rz(self.bearing)@np.array([self.back,self.offset_y,self.hr]))
    def home(self):
        p=np.array([301.,145.,124.])
        xyz=self.R.T@(p-self.at)-Ry(-self.neutral)@np.array([self.dx,self.dy,self.hl])
        return np.r_[xyz+[self.grip,0.,0.],0.,36.,self.park()]
    def start(self):return np.r_[np.array(self.source)+[0.,0.,26.],0.,31.,self.park()]

def route(c,p):
    stowed=c.park();init=c.home()
    def partial(label,k,to):
        j=max(1,round(k*p.pace/p.dt));u=init.copy()
        for i in range(1,j+1):
            t=i/j;g=t**3*(10.-15.*t+6.*t*t)
            init[:]=u*(1.-g)+to*g
            yield label,init.copy()
    yield from partial('look',.035,c.home())
    yield from partial('approach',.282,c.start())
    yield from partial('descend',.110,np.r_[c.source,0.,28.,stowed])
    for k,u in path(c,p):
        # Keep the opened fingers inside the 28 mm alley until they have cleared the header.
        if k in ('release','clear','settle'):u[4]=min(u[4],23.68)
        if k not in ('lower','turn','wait','off','retract'):u[5:]=stowed
        init[:]=u
        yield k,u
        # 'init' is the actual target at the end of the last segment
        # bring-in and exit are inserted by the wrapper below
def scheduled(c,p,up=19.):
    old=None;key=None
    def shift(n,dur,here,there):
        count=max(1,round(dur*p.pace/p.dt))
        for i in range(1,count+1):
            z=i/count;f=z**3*(10.-15.*z+6.*z*z)
            yield n,(1.-f)*here+f*there
    for k,u in route(c,p):
        if key!=k and k=='lower':
            above=np.r_[u[:5],striker(c,0.,up)]
            yield from shift('approach_cam',.288,old,above)
            yield from shift('approach_down',.054,above,np.r_[u[:5],striker(c,0.,14.)])
        if key!=k and key=='retract':
            above=np.r_[old[:5],striker(c,c.swing,up,1.87)]
            yield from shift('cam_off',.055,old,above)
            yield from shift('leave_cam',.278,above,np.r_[old[:5],c.park()])
        yield k,u
        old=u.copy();key=k
    yield from shift('out',.26,old,c.home())
    yield from shift('terminal',.092,c.home(),c.home())

def trial(c,detail=False):
    x=Pair(c);m=x.m;d=x.d
    g=np.ones(16)*9.;err=0.
    cast=Motion(dt=.001,pace=.8 if detail else .135,tight=22.04)
    pts=list(scheduled(c,cast));last=None;views={}
    cases=[('flat',np.r_[0.,0.,2.97,0.,22.04,striker(c,0.,5.16)]),('turn',np.r_[0.,0.,2.97,0.,22.04,striker(c,c.swing,5.16)])]
    for k,u in cases+pts[::(5 if detail else 12)]+[pts[-1]]:
        try:x.place(u)
        except Exception as e:raise ArithmeticError(k+' IK')
        for pair,h in x.collisions().items():
            if h<.05 or ('edge'in pair and 'spine'in pair):continue
            if k in ('turn','wait')and set(pair.split('/'))=={'pusher','post'}:continue
            raise ArithmeticError(k+' hit '+pair)
        err=max(err,float(np.max(np.abs(x.tools()-u))))
        g=np.minimum(g,np.minimum(d.ctrl-m.actuator_ctrlrange[:,0],m.actuator_ctrlrange[:,1]-d.ctrl))
        if detail and k not in views:views[k]=np.round(projection(x),1).tolist()
    return err,round(float(g.reshape(2,8)[:,:6].min()),5),views
def fit(tag,seed,count,region):
    z=np.random.default_rng(seed)
    rev=region.startswith('v');region=region.lstrip('v')
    root=OUT.parent/'layout';root.mkdir(exist_ok=True)
    h=(root/(tag+'.jsonl')).open('x');stats={};n=0
    for i in range(count):
        def pick(seq):return float(z.choice(seq))
        yaw=pick([34.,46.,54.,63.,70.])
        neutral=pick([0.,3.,6.,8.,11.,14.])
        dx=pick([27.,39.,50.,57.]);dy=pick([-7.,4.,16.,31.,41.]);X=pick([320.,336.,345.,353.,368.])
        bearing=pick([-112.,-98.,-127.,-150.]);back=pick([49.,63.,76.,86.]);side=pick([-46.,-32.,-16.,2.,22.]);hr=pick([24.,32.,43.,56.,74.])
        if region=='l':
            neutral=pick([0.,-4.,-8.,-10.,2.,7.]);yaw=pick([55.,66.,71.,80.]);dx=pick([3.,16.,22.,32.])
        if region=='r':
            yaw=pick([-74.,-61.,-45.,-36.,-15.,13.]);dx=pick([-34.,-22.,8.,22.]);dy=pick([-18.,0.,18.,32.]);neutral=pick([0.,5.,10.,14.])
        if region=='e':
            yaw=pick([34.,50.,62.,71.]);dx=pick([14.,24.,39.,48.]);dy=pick([20.,29.,39.,53.])
            bearing=pick([-89.,-95.,-103.,-114.]);side=pick([37.,58.,72.]);hr=pick([34.,55.,66.]);X=pick([348.,354.,365.,381.,397.])
        c=Rig(reverse=rev,X=X,Y=pick([-33.,-17.,3.,21.]),yaw=yaw,dx=dx,dy=dy,neutral=neutral,bearing=bearing,back=back,offset_y=side,hr=hr)
        try:r=trial(c)
        except Exception as ex:
            name=str(ex)[:43];stats[name]=stats.get(name,0)+1
        else:
            n+=1
            print('ok',n,X,c.Y,yaw,neutral,dx,dy,bearing,back,side,hr,'err',round(r[0],6),'margin',r[1],flush=True)
            print(json.dumps([asdict(c),r]),file=h,flush=True)
            if n>=23:break
    print('total',n,sorted(stats.items(),key=lambda r:-r[1])[:8])
if __name__=='__main__':fit(sys.argv[1],int(sys.argv[2]),int(sys.argv[3]),sys.argv[4])
