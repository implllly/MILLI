"""A common seven-output, state-feedback policy. This module does not accept a simulator,
a reference trajectory, a clock, or post-action task events. All steering and jaw commands
(including departure) come from learned weights. Spatial units mm and deg.
"""
import numpy as np
ARMS=('ac','l5','piper','panda')
DT=.05
SCALE=np.array([3.25,1.7,2.15,1.2,1.28,1.28,5.])
def inputs(k,pose,ref,angles,command,aperture,tab):
    return np.r_[pose,ref,angles,command,aperture,tab,[float(k==i)for i in ARMS]]
def encode(v):
    y=np.atleast_2d(v)
    x=y[:,0];xx=y[:,6];g=y[:,12];a=y[:,13];e=y[:,1:6]
    def s(x):return .5+.5*np.tanh(x)
    d1=s((x+4.)/1.35);d2=s((x-1.2)/1.12);d3=s((x-9.9)/1.1)
    d4=s((x-12.23)/.13)
    g1=s((g-1.3)/.4);g2=s((a-17.5)/1.15)
    g3=s((g-22.8)/2.25)
    t1=np.tanh(e/[2.,2.,1.55,1.55,1.55])
    t2=np.tanh(e/[.32,.32,.45,.45,.45])
    q=np.column_stack((np.ones_like(x),d1,d2,d3,d4,g1,g2,g3,np.tanh((xx-13.6)*.88),
        np.tanh((xx-13.6)*.88)*d3,np.tanh((xx-x)/1.65),s((xx-13.75)/.15)*d4,
        d4*g1,np.tanh((g-23.)/3.75)*g2,
        t1,(1.-d2[:,None])*t1,(1.-d1[:,None])*t1,(1.-d2[:,None])*t2,
        t2*(1.-g1[:,None]),np.tanh(y[:,14]/6.),y[:,15:19],(1-g1[:,None])*d3[:,None]*y[:,15:19]))
    return q if v.ndim==2 else q[0]
def action(W,v):
    return np.clip(encode(v)@W,-1.,1.)*SCALE
