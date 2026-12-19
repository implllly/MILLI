"""Second scoring protocol. The source supports the glass during acquisition.
The positive load-transfer test starts before the fingers open. No reference trajectory enters this calculation.
"""
from .grade import *
DWELL=.010
SHARE=.5
def intervals(b):
    return np.flatnonzero(np.diff(np.r_[False,b,False].astype(np.int8))).reshape(-1,2)
def grade(a,r,rate,previous):
    c=a.c;dt=c.dt;N=len(r);t=lambda n:round(n/dt)
    first_grade=previous['guided'];e=first_grade['events_s'];j=first_grade['slot']
    event=lambda key:None if e[key]is None else t(e[key])
    secs=lambda i:None if i is None else round(dt*int(i),8)
    g=pane(r,j);wp=c.mass*9.81
    grip=g[:,11:13].min(1)>.018
    near=(g[:,13]>.016)&(g[:,22]<.0001)
    def test(start,end,bearing):
        if start is None or end is None or end<=start:return False
        return span(bearing[:end],t(.001),start-1)is None
    # No undetected excursion is permitted once held at the source.
    out=event('lip_exit')
    pickup = event('grip')
    acquired = None if out is None or pickup is None else span((grip & near)[:out], t(DWELL), pickup-1)
    loaded=acquired is not None and test(acquired,out,~grip)
    x=g[:,:3]*1.e3
    def exchange(from_t,release,force,zone):
        z=dict(first_s=None,unload_s=secs(release),longest_ms=0.,gap_ms=None,maximum_share=None,
               force_at_release_N=None,criterion_N=wp*SHARE,joint_support=False,continuous=False,ok=False)
        if from_t is None or release is None or from_t>=release:return z
        # Start with the last 100 ms of joint handling and require continuous shared support
        # for 10 ms, ending within 2 ms before first release. Do not count an earlier impact.
        l=max(from_t,release-t(.100));use=slice(l,release)
        overlap=(force>wp*SHARE)&grip&zone
        runs=intervals(overlap[use]);firsts=runs[runs[:,1]-runs[:,0]>=t(DWELL)]
        if len(runs):z['longest_ms']=round(float(np.max(runs[:,1]-runs[:,0])*dt*1.e3),7)
        z['force_at_release_N']=float(force[release-1])
        z['maximum_share']=float(np.max(force[use])/wp)
        if len(firsts):
            begin,end=map(int,firsts[-1]+l)
            z['first_s']=secs(begin);z['gap_ms']=round((release-end)*dt*1.e3,7)
            z['joint_support']=bool(release-end<=t(.002))
            z['continuous']=bool(test(from_t,end,~grip))
            z['ok']=z['joint_support']and z['continuous']
        return z
    # The monitor records the vertical component on the four physical stage supports.
    seated=(abs(x[:,2]-c.target[2])<.056)&(np.sum(g[:,26:30]>.001,axis=1)>=2)
    stage=exchange(out,event('release'),g[:,14],seated)
    # The source monitor aggregates rack normals. Restrict to the region where only the
    # horizontal runners can support the part. Also bound load by the part weight minus
    # the measured vertical force of the fingers during quasi-static support.
    u=x-c.rack(j)-[0.,0.,.5*c.thick]
    angle=np.abs(np.arctan2(g[:,4],g[:,3]))
    projected=.5*(c.length*np.sin(angle)+c.width*np.cos(angle))
    clear=(abs(u[:,0])<.24)&(abs(u[:,1])+projected<13.+c.tray_clear-.02)&(abs(u[:,2])<.031)
    clear&=(g[:,9]<.002)&(g[:,10]<.022)&(g[:,22]<.0001)&(g[:,20]<.0001)
    enter = event('keyed')
    released = None
    if enter is not None:
        runs = intervals(g[enter+1:,11:13].max(1) < .00002)
        if len(runs):
            released = int(runs[-1,0]) + enter + 1
    src=exchange(event('lift_again'),released,np.minimum(g[:,13],wp-g[:,24]),clear)
    outtable={}
    for mode,old in previous.items():
        b=old['checks'].copy()
        diagnostics = dict(held_together=bool(loaded and test(acquired,event('raised'),~grip)))
        if mode!='extract':
            diagnostics.update(
                transfer=bool(loaded and test(acquired,event('transport'),~grip)),
                stage_overlap=stage['joint_support'],
                gripped_to_seat=stage['continuous'] if stage['first_s'] is not None else None)
        if mode=='cycle':
            diagnostics.update(
                rack_overlap=src['joint_support'],
                gripped_to_rack=src['continuous'] if src['first_s'] is not None else None)
        ok=all(b.values())
        outtable[mode]=dict(mode=mode,serial=old['serial'],slot=j,checks=b,passed=ok,failed=[k for k,v in b.items()if not v],
            events_s=e,acquired_s=secs(acquired),stage=stage,rack=src,original=old['passed'],
            diagnostics=diagnostics,outcome_rule='final_attempt_v1')
    return outtable
def judge2(a,r,rate,mode):
    return grade(a,r,rate,evaluate(a,r,rate))[mode]
