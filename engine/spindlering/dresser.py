"""Envelope and small input shoes of the two 5:1 transmissions.
Directly mounted to the mandrel and the two moving AC-One fingers.
"""
from .layout import *
def fit(w,u,L,palm):
    c=w.c
    obstacles=SPINDLE|RACE|BLOCK|REST|LEFT|PAD
    # Partial mass is already present in the earlier 52 g spindle tool.
    # Two rails carry opposed input racks underneath the finger ends.
    housing=body(u,'reducer')
    housing.set('gravcomp','1')
    inertia(housing,.068,[-20.88,0.,20.642],22.94,58.4,10.35)
    w.box(housing,'gearcase',[-31.07,-28.22,15.46],[-8.825,28.22,24.869],RIGHT,obstacles,.236)
    w.box(housing,'tie',[-19.84,-12.35,11.725],[-8.42,12.35,17.6],RIGHT,obstacles,.241)
    for j in (0,1):
        s=1-2*j
        w.box(housing,'rail%d'%j,[-28.44,(1.51*s),24.681],[-19.99,(s*43.965),26.067],RIGHT,obstacles,.161)
        w.box(housing,'stop%d'%j,[-26.944,(s*26.2),20.264],[-21.64,(s*44.73),25.24],RIGHT,obstacles,.198)
        src='right_link%d'%(17+j)
        t=w.root.find(".//body[@name='%s']"%src)
        off=palm-dual.body(src).pos*1.e3-L.T@np.array(c.bracket)
        v=body(t,'follower%d'%j,off);addrot(v,L.T)
        v.set('gravcomp','1')
        inertia(v,.0091,[-23.68,s*2.12,28.14],11.38,5.16,4.89)
        w.box(v,'shoe%d'%j,[-29.311,s*.062,26.12],[-18.936,s*4.917,29.425],RIGHT,obstacles,.206)
        w.box(v,'clevis%d'%j,[-19.417,s*.39,26.139],[-17.38,s*4.096,32.5],RIGHT,obstacles,.193)
def confirm(x):
    c=x.c;m=x.m;d=x.d
    for j in range(2):
        eye=d.body('follower%d'%j)
        T=(eye.xpos-d.body('expander').xpos)@c.R*1000.
        np.testing.assert_allclose(eye.xmat.reshape(3,3),c.R,rtol=0.,atol=1.e-7)
        np.testing.assert_allclose(T,[0.,d.qpos[14+j]*1000.*(1-2*j),0.],rtol=0.,atol=1.e-5)
