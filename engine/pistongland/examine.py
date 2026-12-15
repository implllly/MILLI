"""An inspection move by the left arm. Calibrated wrist extrinsics never change."""
from .capture import *
def target(x,slant,azimuth,range_mm,roll,opening=57.):
    c=x.c;d=x.d;servo=x.servo[0]
    local=Rz(azimuth)@Ry(slant)
    off=x.c.Rm@(local@Rz(roll-azimuth))@x.c.Rm.T
    aim=c.world(local[:,2]*range_mm)
    tip=d.site('left_tcp')
    where=aim*.001+off@(tip.xpos-d.camera('left_wrist').xpos)
    rot=off@(tip.xmat.reshape(3,3)@TCP_AXES)
    q=servo.solve(where-servo.base,rot,d.qpos[:6])
    return np.r_[q,opening*.0005,opening*.0005]
def clashing(x):
    m=x.m;d=x.d
    mj.mj_fwdPosition(m,d)
    for i,j in d.contact.geom:
        if m.geom_contype[i]|m.geom_contype[j] != ROOT|RUB:return (x.names[i],x.names[j])
    return None
def scan(k):
    x,q,u,labels,meta,setidx=replay(k);setidx(len(q)-1)
    s=x.servo[0];d=x.d;home=d.qpos[:8].copy()
    out=[];reachable=0
    for a in (68.,57.,48.,35.,75.):
        for az in (-80.,-60.,-40.,-20.,0.,20.,40.,60.,80.,100.,120.):
            for roll in (-65.,-28.,0.,27.,64.):
                for rho in (180.,206.,155.):
                    d.qpos[:8]=home;mj.mj_fwdPosition(x.m,d)
                    try:t=target(x,a,az,rho,roll)
                    except ArithmeticError:continue
                    margin=min(np.min(t[:6]-s.low),np.min(s.high-t[:6]))
                    if margin<.02:continue
                    reachable+=1
                    for h in np.linspace(1.,0.,25,endpoint=False):
                        d.qpos[:8]=home*(1.-h)+t*h
                        if clashing(x):break
                    else:
                        d.qpos[:8]=t;mj.mj_fwdPosition(x.m,d)
                        out.append(dict(deg=[a,az,rho,roll],q=t.tolist(),swing=max(abs(t-home)),margin=margin,
                                source=x.c.local(d.camera('left_wrist').xpos).round(2).tolist()))
    print('reach',reachable,'clear',len(out),flush=True)
    out.sort(key=lambda z:z['swing']-.018*z['deg'][0]+.002*z['deg'][2])
    for a in sorted({x['deg'][0]for x in out}):
        print(a,[row['deg']for row in out if row['deg'][0]==a][:6])
    (OUT/('look-'+k+'.json')).write_text(json.dumps(out,indent=2))
if __name__=='__main__':scan(sys.argv[1])
