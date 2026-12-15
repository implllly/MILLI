"""Optional four-EMC strip contact variant, in millimetres. See decisions/contact246.md."""
import numpy as np
def build(a,p):
    from .components import GROUND,OUTER,RIDGE,LAND,PLASTIC
    # Convex working tip with facets across the 0.4 mm radius. The balance of the
    # flat strip is represented by an equivalent spring in its load direction.
    for i,(sign,y) in enumerate([(-1.,-2.),(-1.,2.),(1.,-2.),(1.,2.)]):
        u=a.spring(p,'earth%02d'%i,(-.81,y,sign*.33),(0.,0.,sign),a.c.shield_n_mm,.49)
        theta=np.linspace(-np.pi/4,np.pi/4,17)
        wall=[(.4*np.sin(t),sign*.4*(1.-np.cos(t)))for t in theta]
        wall+= [(.28,sign*.20),(-.28,sign*.20)]
        a.side(u,'ground%02d'%i,wall,[-.125,.125],GROUND,OUTER|RIDGE|LAND|PLASTIC,a.c.signal_mu)
