"""Reference filtering and joint feedforward for the scripted benchmark check.
Only the arm's own model is used. The scratch state never applies torques to the part or live simulation.
"""
import numpy as np
import mujoco as mj
from scipy.ndimage import gaussian_filter1d

def inertial(x,base,p):
    m=x.m;d=mj.MjData(m);d.qpos[:16]=base[0]
    kp=m.actuator_gainprm[:,0]
    kv=-m.actuator_biasprm[:,2]
    assert np.all(kp>0)and np.all(kv>0)
    y=gaussian_filter1d(base,p.smooth/p.dt,axis=0,mode='nearest',truncate=4.) if p.smooth>0. else base
    vel=np.gradient(y,p.dt,axis=0);accel=np.gradient(vel,p.dt,axis=0)
    inactive=[6,7,14,15];vel[:,inactive]=0.;accel[:,inactive]=0.
    xref=y.copy();temp=np.zeros(m.nv)
    a=np.zeros(m.nv)
    for j,u in enumerate(y):
        d.qpos[:16]=u;d.qvel[:16]=vel[j];a[:16]=accel[j]
        mj.mj_fwdPosition(m,d);mj.mj_fwdVelocity(m,d)
        mj.mj_mulM(m,d,temp,a)
        ff=temp[:16]+d.qfrc_bias[:16]-d.qfrc_passive[:16]
        xref[j]+=(p.mass*ff+p.lag*kv*vel[j])/kp
    xref[:,inactive]=y[:,inactive]
    return xref
