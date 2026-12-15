"""Instrumented servo-slide experiment. Distinct from any robot trial.
Monitor pin pairs, actual relative depth and force at the latch faces on all steps.
"""
from .mechanics import *
from pathlib import Path
from dataclasses import replace
import json,time,sys
from concurrent.futures import ProcessPoolExecutor
def smooth(x):return x*x*x*(10+x*(-15+6*x))
def series(step_us=100,d=DEFAULT,mode='intact',detail=False,imp=None,rate=1.,hold_N=2.,stiff=None,**kwargs):
    controls=dict(ears=mode!='earless',catch=mode!='no_catch',pin=mode!='no_pins',flip=mode=='flipped')
    if mode=='lateral':controls['zoff']=.43
    if mode=='low':controls['yoff']=-.42
    if mode=='stuck':d=replace(d,hinge_zero=.007)
    if mode=='soft':d=replace(d,latch_k=.00007)
    reader=coupon(step_us,d,**{**controls,**kwargs},stiff=stiff);m=reader.model()
    if imp is not None:m.geom_solimp[:,:3]=imp
    data=mj.MjData(m);dt=m.opt.timestep
    ix=m.joint('slide').id;il=m.joint('latch').id;ip=m.joint('press').id
    started=time.perf_counter()
    # Start outside the mating face. This is the only initial state assignment.
    data.qpos[ix]=-.00185;data.ctrl[0]=-.00185;mj.mj_forward(m,data)
    output=[];w=np.empty(6);tags=[m.geom(i).name for i in range(m.ngeom)]
    pairs={}
    def classify(i,j):
        name=tags[i];other=tags[j]
        if name.startswith('leaf'):
            n=int(name[4])
            return n if other=='blade'+str(n)else 8 if other.startswith('blade') else 9
        if name.startswith('j_catch')and other.startswith('ear_'):return 10
        if name.startswith('j_gate')and other.startswith('ear_'):return 11
        if name.startswith('j_end'):return 12
        if name=='probe_pad':return 13
        if name.startswith('j_')and other in ['beam','release_pad']:return 14
        return -1
    for i in range(m.ngeom):
        for j in range(i):
            pairs[(i,j)]=pairs[(j,i)]=max(classify(i,j),classify(j,i))
    limit=0;peaks={};load=np.zeros(15)
    focus=-1
    def tick(v,p,phase):
        nonlocal limit,focus
        data.ctrl[:]=[v*.001,p*.001]
        pos,ang,press=data.qpos[[ix,il,ip]]
        mj.mj_step(m,data)
        vel=float(data.qvel[ix])
        if max(data.solver_niter)>=m.opt.iterations:limit+=1
        ds=data.contact.dist
        peak=-min(0.,float(ds.min()))if len(ds)else 0.
        if peak>0:
            c0=int(ds.argmin());i,j=data.contact.geom[c0]
            name=tags[i]+'/'+tags[j]
            peaks[name]=max(peaks.get(name,0.),peak*1e6)
        load.fill(0.)
        for k,(i,j)in enumerate(data.contact.geom):
            c=pairs[(i,j)]
            if c>=0:
                mj.mj_contactForce(m,data,k,w)
                load[c]+=w[0]
        output.append([data.time-dt,phase,v,pos*1e3,ang*180/np.pi,press*1000,float(data.actuator_force[0]),float(data.actuator_force[1]),
                vel,peak*1e6,*load])
    def segment(duration,phase,f):
        n=round(duration/dt)
        for j in range(1,n+1):tick(*f(j/n),phase)
    end=d.stop+(.28 if mode!='partial' else -1.53)
    segment(.48/rate,0,lambda a:(-1.85+(end+1.85)*smooth(a),0.))
    segment(.035,1,lambda a:(end,0.))
    # Remove axial drive, retaining carriage damping. Position follows actual slide.
    segment(.05,2,lambda a:(data.qpos[ix]*1e3,0.))
    # Force-clamped pull until the plug is outside. Beyond the face, stop gently.
    def pull(a):
        x=data.qpos[ix]*1e3
        v=min(hold_N,hold_N*a*6)
        return max(-2.,x-v/9.8),0.
    segment(.255,3,pull)
    # Restore insertion, depress paddle with a second actuator, withdraw.
    start=float(data.qpos[ix]*1e3)
    segment(max(.065,abs(start-end)*.029/rate),4,lambda a:(start+(end-start)*smooth(a),0.))
    pressure=0. if mode=='unpressed' else 5.18
    segment(.11,5,lambda a:(end,pressure*smooth(a)))
    segment(.175,6,lambda a:(end-3.3*smooth(a),pressure))
    segment(.064,7,lambda a:(end-3.3,pressure*(1-smooth(a))))
    segment(.366/rate,8,lambda a:(end-3.3+(-2.-end+3.3)*smooth(a),0.))
    segment(.032,9,lambda a:(-2.,0.))
    arr=np.array(output)
    def part(i):return arr[arr[:,1]==i]
    loadhold=part(3)[-round(.05/dt):];rest=part(2)[-round(.022/dt):]
    drive=part(0);stop=part(1);release=part(6)
    result=dict(mode=mode,step_us=step_us,samples=len(arr),sim_s=round(data.time,7),rate=rate,hold_N=hold_N,
        travel_mm=float(stop[-1,3]),idle_mm=float(rest[-1,3]),retained_mm=float(loadhold[:,3].min()),
        opened_mm=float(release[-1,3]),withdrawn_mm=float(arr[-1,3]),
        deflect_deg=float(drive[:,4].min()),springback_deg=float(rest[:,4].mean()-drive[:,4].min()),
        final_angle=float(loadhold[:,4].mean()),contact_count=int(np.min(np.sum(loadhold[:,10:18]>.01,axis=1))),
        pins_at_seat=int(np.sum(stop[-1,10:18]>.01)),min_N=float(loadhold[:,10:18].min()),wrong_contact_N=float(arr[:,18].max()),
        mating_N=float(drive[:,6].max()),pull_N=float(-loadhold[:,6].mean()),ear_load_N=float(loadhold[:,20].mean()),
        drive_um=float(drive[:,9].max()),hold_um=float(loadhold[:,9].max()),release_um=float(release[:,9].max()),paddle_N=float(arr[:,23].max()),peak_um=float(arr[:,9].max()),pair=max(peaks,key=peaks.get,default=''),
        press_deg=float(part(5)[:,4].min()),peak_speed=float(np.abs(arr[:,8]).max()),
        warnings=int(np.sum(data.warning.number)),maxiter=int(limit),elapsed_s=round(time.perf_counter()-started,4))
    if detail:return result,arr,peaks
    return result
if __name__=='__main__':
    z,a,p=series(int(sys.argv[1]),mode=sys.argv[2],detail=True)
    print(json.dumps(z,indent=2),flush=True)
    print(sorted(p.items(),key=lambda t:-t[1])[:10])
    for j in range(10):
        y=a[a[:,1]==j]
        print(j, 'end',y[-1,2:8].round(4),'pins',y[-1,10:18].round(3),'ear',y[:,20].max().round(2),'paddle',y[:,23].max().round(2))
