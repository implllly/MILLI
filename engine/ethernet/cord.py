"""Articulated, massive patch lead. No prescribed trajectory or prescribed final tension."""
from .arms import *
RADIUS=2.925
def segments(z0=54.,n=18,reach=452.):
    if n==1:return np.array([[-44.23,0,0],[-61.,0,0]])
    import scipy.interpolate as si
    b=RADIUS-z0+.065
    path=np.array([(-44.23,0,0),(-60.,0,0),(-79.,1.,-.97),(-109.,6.,-11.),(-155.,20.,b+7),(-180.,42.,b),(-182.,79.,b),(-129.,127.,b),(-49.,158.,b),(4.,206.,b),(8.,312.,b),(8.,reach,b)])
    d=np.r_[0,np.linalg.norm(np.diff(path,axis=0),axis=1).cumsum()]
    t=np.r_[0,15.77,np.linspace(d[1],d[-1],n)[1:]]
    points=si.PchipInterpolator(d,path)(t)
    return points
def tether(a,c,p):
    path=segments(c.z0,c.cord,c.reach)
    parent=p;last=np.eye(3);t=mm(path[0])
    for j,(b,e) in enumerate(zip(path,path[1:])):
        delta=e-b;L=np.linalg.norm(delta)
        x=-delta/L
        y=np.cross([0.,0.,1.],x);y/=np.linalg.norm(y)
        rot=np.c_[x,y,np.cross(x,y)]
        q=np.roll(R.from_matrix(last.T@rot).as_quat(),1)
        f=node(parent,'body',name='utp%d'%j,pos=t,quat=q)
        # 29 g/m. Chosen bending, damping and rest curvature are simulated assumptions.
        length=L*.001;mass=length*.029
        J=mass*length**2/12+mass*(.002925**2)/4
        node(f,'inertial',pos=mm([-.5*L,0,0]),mass=mass,diaginertia=(mass*.002925**2/2,J,J))
        node(f,'joint',name='bend%d'%j,type='ball',damping=.000055*c.cb,stiffness=c.cb*.00016/length,
             armature=2.8e-8,limited='true',range=(0.,1.15),solreflimit=(.001,1.))
        a.geom(f,'wire%d'%j,'capsule',CORD,NEAR|FIX|JACK|FINGER|BLADE|TAB|PLUG|CORD,.37,
                fromto=mm([0,0,0,-L,0,0]),size=mm([RADIUS]),solmix=0.3)
        parent=f;last=rot;t=mm([-L,0.,0.])
