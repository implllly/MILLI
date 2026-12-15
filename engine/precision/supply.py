"""Square clearance pocket, 4.4 mm minimum opening, 22 mm flat top.
Fixture is rigid, no suction, actuator or grasp constraints. SI units.
"""
from .arm import _add
import numpy as np
ORIGIN=np.array([.290,-.25,.04])
def add_supply(world):
    b=_add(world,'body',name='feed',pos=ORIGIN)
    for j in range(2):
        for sign in (-1,1):
            pos=[0.,0.,-.009]
            pos[j]=sign*.0066
            size=[.0044,.011,.009] if j==0 else [.0022,.0044,.009]
            _add(b,'geom',name=f'feed_{j}_{sign}',pos=pos,type='box',size=size,
                friction='.35 .00005 .00001',solref='.002 1',solimp='.995 .999 .0001',rgba='.25 .38 .49 1')
    _add(b,'geom',name='feed_base',pos=(0,0,-.029),type='box',size=(.011,.011,.011),
        rgba='.19 .23 .25 1')
