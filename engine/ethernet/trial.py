"""Physics-in-loop post-handoff actor and training score. One policy at all times.
The video evaluation has an additional substep-level witness, separate from training.
"""
from .seeds import *
from .actor import action,inputs,DT
def observe(s):
    pose=s.a.pose()
    return inputs(s.c.k,pose,s.tip,s.att,s.g,s.r.gap(s.d),np.rad2deg(s.d.qpos[s.a.il]))
def move(s,v,sub=.005):
    tip=s.tip;g=s.g;att=s.att
    dpos=v[:3];datt=v[3:6];dg=np.clip(g+v[6],0.,26.)-g
    n=round(DT/sub);total=round(DT/s.m.opt.timestep);prev=0
    for j in range(1,n+1):
        u=j/n;end=round(total*u)
        s.point(tip+u*dpos,g+u*dg,att+u*datt,end-prev,'actor')
        prev=end
def pinloads(s):
    a=s.a;f=np.zeros(6);load=np.zeros(8);odd=0.
    for h,(i,j)in enumerate(s.d.contact.geom):
        if s.m.geom_contype[i]!=SPRING:
            if s.m.geom_contype[j]!=SPRING:continue
            i,j=j,i
        index=int(a.names[i][4])
        mj.mj_contactForce(s.m,s.d,h,f)
        if a.names[j]==('blade%d'%index):load[index]+=f[0]
        elif a.names[j].startswith('blade'):odd+=f[0]
    return load,odd
def policy(s,W,steps=38,tag='',detail=False,mode='',sub=.005,tape=None):
    actions=[];vec=[];witness=[];err=False
    init=s.a.pose().copy()
    start=len(s.seq)
    for t in range(steps):
        obs=observe(s)
        v=action(W,obs) if tape is None else np.array(tape[t],copy=True,dtype=np.float64)
        if mode=='freeze_x':v[0]=0.
        elif mode=='freeze_yz':v[1:3]=0.
        elif mode=='freeze_g':v[6]=0.
        elif mode=='zero':v[:]=0.
        actions.append(v);vec.append(obs)
        if detail:print(t,'xyz',obs[:6].round(3),'cmd',obs[6:9].round(2),'gap',obs[12:14].round(2),'tab %.2f'%obs[14],'action',v.round(3),flush=True)
        try:move(s,v,sub=sub)
        except ValueError as exc:
            if detail:print(exc)
            err=True;break
        vals=pinloads(s);witness.append([vals[0].min(),vals[1]])
        if not detail and (s.d.warning.number.any() or np.linalg.norm(s.a.pose()[1:3])>16. or abs(s.a.pose()[0])>55.):
            err=True;break
    seq=s.seq[start:];s.obs=np.array(vec);s.actions=np.array(actions)
    if not seq:return dict(success=0,reward=-5.,error=1)
    actual=np.array([x[8]for x in seq]);tabs=np.array([x[11]for x in seq])
    depth=actual[:,0];final=actual[-1]
    gap=np.array([x[10]for x in seq]);maxd=depth.max()
    touch=float(tabs.min())
    retract=np.linalg.norm(s.reltcp()-s.a.pose()[:3])
    hold=min([i for i,j in witness[-3:]],default=0.)
    mismatch=max([j for i,j in witness],default=0.)
    clear=retract>15 and gap[-1]>17
    engaged=touch<-2. and max(abs(tabs[-6:]))<=.6
    seated=maxd>12.10 and min(depth[-10:])>11.70
    alive=not err and not s.d.warning.number.any() and not s.limits
    success=int(seated and engaged and clear and alive and hold>.01 and mismatch<.01 and not s.bad)
    # Includes dense alignment, secure seating, release, withdrawal and stability costs.
    fit=1./(1.+np.linalg.norm(actual[:,1:3],axis=1)*2.+np.linalg.norm(actual[:,3:6],axis=1)*.4)
    reach=np.clip((depth+8.)/20.8,0.,1.)
    stuck=np.clip((abs(final[0]-12.77)-.08),0.,5)
    energy=float(np.mean(np.square(s.actions/np.array([3.,2.,2.,1.,1.,1.,5.]))))
    reward=(3.0*success+.6*fit.mean()+.78*reach.mean()+.67*reach[-1]+.9*seated+.5*(engaged and seated)
           +.55*min(1.,hold/.35)+.4*min(1.,retract/24.)*seated-.12*stuck-.45*min(len(s.bad),2)
           -.7*(not alive)-.18*abs(final[4]).clip(0,3)-.10*min(energy,1.)-.002*min(s.peak,160))
    return dict(success=success,reward=round(float(reward),7),error=int(not alive),start=init.tolist(),
        final=final.round(5).tolist(),deep=round(float(maxd),4),min_tab=round(touch,3),
        last_tab=round(float(tabs[-1]),3),gap=round(float(gap[-1]),2),retract=round(float(retract),2),
        min_force=round(float(hold),4),wrong=round(float(mismatch),5),peak=round(s.peak,3),bad=sorted(s.bad),
        it=int(s.limits),warnings=s.d.warning.number.tolist(),n=len(vec),actions_sha=sha(s.actions))
def episode(job):
    c,seed,W,detail=job
    tm=time.time();s=resume(c,seed)
    z=policy(s,W,detail=detail)
    return dict(k=c.k,seed=seed,seconds=round(time.time()-tm,3),**z)
if __name__=='__main__':
    W=np.load(ROOT/(sys.argv[1]+'.npy'))
    begin,n,workers=map(int,sys.argv[2:5])
    jobs=[(setup(k,step_us=100),seed,W,workers==1)for seed in range(begin,begin+n)for k in (sys.argv[5:]or ARMS)]
    with ProcessPoolExecutor(workers)as pool:
        for z in pool.map(episode,jobs):print(json.dumps(z),flush=True)
