"""A read-only observer on AuditCell.measure. SI units unless marked.
MuJoCo mj_step returns qpos/qvel at the END of the tick and contacts, forces,
body frames and site frames at its START. Work in start-of-tick coordinates.
"""
import numpy as np
import mujoco as mj
import math

CHANNELS=('finger1','finger2','tooth_bore','root_bore','shaft_land','cap_plate',
          'feeder','other_screw','finger_fixture','other')
F1,F2,TOOTH,CORE,LAND,CAP,FEED,OTHER,HIT,REST=range(len(CHANNELS))

class Metrology:
    """Exact per-substep screw wrench decomposition with an independent closure check."""
    def __init__(self,env,record=False):
        c=self.cell=env.cell
        m=c.m
        self.original=c.measure
        self.dt=float(m.opt.timestep)
        self.record=record
        self.clearance=env.clearance
        self.bodies=m.geom_bodyid
        self.plate=m.body('fixture').id
        self.feeder=m.body('feed').id if mj.mj_name2id(m,mj.mjtObj.mjOBJ_BODY,'feed')>=0 else -1
        self.f1,self.f2=[m.body(n).id for n in getattr(c.arm,'finger_names',('right_link17','right_link18'))]
        self.walls=set(g for g in range(m.ngeom) if m.geom(g).name.startswith('wall'))
        self.qvel=int(m.joint('free').dofadr[0])
        self.grid=np.arange(len(CHANNELS))
        self.w=np.zeros(6)
        self.x=np.zeros((len(CHANNELS),8),float)
        self.reset()
        c.measure=self.observe
    def reset(self):
        self.tick=0
        self.data=[]
        self.motion=[]
        self.flags=[]
        self.status=[]
        self.pre_v=np.zeros(6)
        self.max_force_residual=0.
        self.sum_stats=np.zeros((len(CHANNELS),9),float)
        self.peak_stats=np.zeros((len(CHANNELS),6),float)
        self.maxiter=0
        self.iterlimit=0
        self.retain=self.supported=self.bilateral=self.grip_air=0
        self.retired=False
        self.stable=0
        self.approach_impulse=0.
        self.release=None
        self.unclassified=0
    def classify(self,g,h):
        # return channel and sign for force on screw (or hand if hand hits jig)
        c=self.cell
        a,b=self.bodies[g],self.bodies[h]
        if a==c.sid or b==c.sid:
            screw,other,body,sign=(g,h,b,-1) if a==c.sid else (h,g,a,1)
            if body==self.f1:return F1,sign
            if body==self.f2:return F2,sign
            if body==self.feeder:return FEED,sign
            if body==self.plate:
                if screw==c.capid:return CAP,sign
                if other not in self.walls:return LAND,sign
                if screw==c.shaftid:return CORE,sign
                return TOOTH,sign
            return OTHER,sign
        if (a==self.f1 or a==self.f2) and b in (self.plate,self.feeder):return HIT,-1
        if (b==self.f1 or b==self.f2) and a in (self.plate,self.feeder):return HIT,1
        return REST,1
    def observe(self):
        self.original()
        c=self.cell
        m,d=c.m,c.d
        x=self.x
        x.fill(0.)
        com=d.xipos[c.sid]
        for i,(g,h) in enumerate(d.contact.geom):
            j,sgn=self.classify(g,h)
            con=d.contact[i]
            x[j,7]=max(x[j,7],-con.dist)
            mj.mj_contactForce(m,d,i,self.w)
            if self.w[0]<=0:continue
            v=x[j]
            A=con.frame.reshape(3,3).T
            f=A@self.w[:3]
            v[:3]+=sgn*f
            v[6]+=self.w[0]
            if self.record:
                p=con.pos-com
                tau=A@self.w[3:]
                tau[0]+=p[1]*f[2]-p[2]*f[1]
                tau[1]+=p[2]*f[0]-p[0]*f[2]
                tau[2]+=p[0]*f[1]-p[1]*f[0]
                v[3:6]+=sgn*tau
        err=x[:HIT,:3].sum(axis=0)-d.qfrc_constraint[self.qvel:self.qvel+3]
        self.max_force_residual=max(self.max_force_residual,math.sqrt(err@err))
        nit=int(d.solver_niter.max(initial=0))
        self.maxiter=max(nit,self.maxiter)
        self.iterlimit+=int(nit>=m.opt.iterations)
        self.tick+=1
        total=self.sum_stats
        total[:,:7]+=x[:,:7]*self.dt
        mag=np.sqrt(x[:,0]**2+x[:,1]**2+x[:,2]**2)
        total[:,7]+=mag*self.dt
        total[:,8]+=(x[:,6]>1e-5)*self.dt
        peak=self.peak_stats
        np.maximum(peak[:,0],x[:,7],out=peak[:,0])
        np.maximum(peak[:,1],x[:,6],out=peak[:,1])
        np.maximum(peak[:,2],mag,out=peak[:,2])
        np.maximum(peak[:,3],x[:,0]**2+x[:,1]**2,out=peak[:,3])
        np.maximum(peak[:,4],x[:,2],out=peak[:,4])
        np.maximum(peak[:,5],-x[:,2],out=peak[:,5])
        head,tip,axis=c.pose()
        a,b=x[F1,6]>1.e-5,x[F2,6]>1.e-5
        self.bilateral+=int(a and b)
        self.grip_air+=int(a and b and x[FEED,6]<1.e-5 and x[TOOTH:CAP+1,6].sum()<1e-5)
        support=x[CAP,2]>1.e-5
        self.supported+=int(support)
        raised=d.site_xpos[c.arm.site,2]>c.target[2]+.014
        v=self.pre_v
        settled=(support and not a and not b and c.arm.gap(d)>.012 and raised and
                 axis[2]>.9996573249755573 and abs(c.target[2]-tip[2]-.012)<.00012 and
                 math.hypot(*(tip[:2]-c.target[:2]))<self.clearance+.000025 and
                 math.hypot(*(head[:2]-c.target[:2]))<self.clearance+.000025 and
                 v[:3]@v[:3]<.002**2 and v[3:]@v[3:]<.2**2)
        self.retain=self.retain+1 if settled else 0
        self.pre_v[:]=d.qvel[self.qvel:self.qvel+6]
        if self.record:
            self.data.append(x.copy())
            self.motion.append(d.qpos.copy())
            bore=x[TOOTH,:3]+x[CORE,:3]
            self.flags.append([x[TOOTH,6]+x[CORE,6]>0,x[CORE,6]>0,x[TOOTH,6]>0])
            self.status.append([d.time,math.sqrt(bore@bore),np.linalg.norm(head-c.arm.tcp(d))*1e3])
    def finish(self,details=True):
        assert self.max_force_residual<1e-5,self.max_force_residual
        assert self.tick>0
        peak=self.peak_stats
        total=self.sum_stats
        metrics=dict(duration_s=self.tick*self.dt,dt_s=self.dt,
                     max_force_closure_N=self.max_force_residual,
                     max_iterations=self.maxiter,iteration_limit_ticks=self.iterlimit,
                     bilateral_s=self.bilateral*self.dt,unsupported_grip_s=self.grip_air*self.dt,
                     support_s=self.supported*self.dt,retained_s=self.retain*self.dt,
                     shaft_max_overlap_um=peak[TOOTH:LAND+1,0].max()*1e6,
                     cap_max_overlap_um=peak[CAP,0]*1e6,
                     finger_max_overlap_um=peak[:TOOTH,0].max()*1e6,
                     feed_max_overlap_um=peak[FEED,0]*1e6,
                     shaft_normal_impulse_Ns=total[TOOTH:LAND+1,6].sum(),
                     fixture_hit=bool(total[HIT,8]>0),other_contact=bool(total[OTHER,8]>0))
        if details:
            metrics['parts']={}
            for j,name in enumerate(CHANNELS):
                s,p=total[j],peak[j]
                fields=dict(duration_s=s[8],max_overlap_um=p[0]*1.e6,peak_normal_sum_N=p[1],
                           peak_net_N=p[2],peak_lateral_N=math.sqrt(p[3]),peak_up_N=p[4],
                           peak_down_N=p[5],impulse_xyz_Ns=s[:3].tolist(),
                           normal_impulse_Ns=s[6],magnitude_impulse_Ns=s[7])
                if self.record:
                    fields['angular_impulse_Nms']=s[3:6].tolist()
                metrics['parts'][name]=fields
        return metrics

def screening(row,t,clearance,fraction=.20):
    """Conservative numerical-robustness screen, not a measured material tolerance."""
    issues=[]
    if not row['strict_success']:issues.append('v1')
    if t['retained_s']<.18:issues.append('unsupported')
    if t['bilateral_s']<.05:issues.append('no_bilateral')
    if t['fixture_hit']:issues.append('finger_fixture')
    if t['other_contact']:issues.append('other_screw')
    if t['shaft_max_overlap_um']>fraction*clearance*1e6:issues.append('shaft_penetration')
    if max(t['cap_max_overlap_um'],t['feed_max_overlap_um'])>50:issues.append('plate_penetration')
    if t['finger_max_overlap_um']>100:issues.append('finger_penetration')
    if t['iteration_limit_ticks']:issues.append('iteration_limit')
    return issues
