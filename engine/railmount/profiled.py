"""Detailed mounted bank. Share mould and lever outlines with the visible bodies."""
from .robot import Panel,Geometry,CAP,HARD,ROBOT,NEIGH,UNIT
from .outline import BASE_SECTION,LEVER
from convexprofile import partition
class Profile(Geometry):
    def eject(self,p,b):
        for i,chord in enumerate(partition(LEVER)):
            self.wall(p,'eject_%02d'%i,chord,-b+.036,b-.036,CAP,HARD|ROBOT,.35)
    def adjacent(self,p,i,j,y,r=3.1):
        prefix=f'K{4-j:02d}_'
        for n,shape,t in [('mould',BASE_SECTION,0.),('release',LEVER,.036)]:
            for k,face in enumerate(partition(shape)):
                h=r-t
                self.wall(p,prefix+n+'%02d'%k,face,y-h,y+h,NEIGH,UNIT|ROBOT,.32)
        def envelope(label,x,z,width,height,t):
            self.box(p,prefix+label,[x-width*.5,y-r+t,z-height*.5],[x+width*.5,y+r-t,z+height*.5],
                     NEIGH,UNIT|ROBOT,.32)
        envelope('skirt',2.17,65.01,25.696,.65,.4225)
        envelope('coil',2.225,72.75,25.812,15.35,.119)
        envelope('cap',20.98,79.42,11.56,2.18,.034)
        self.pin(p,prefix+'led',22.48,y,80.50,1.54,1.45,NEIGH,UNIT|ROBOT,.32)
        for k,(x,z)in enumerate([(-26.28,17.31),(-19.81,38.39),(26.38,38.33),(33.62,17.91)]):
            envelope('jumper%d'%k,x,z,7.88,1.595,.627)
class ProfiledPanel(Panel):
    revision='mould-2'
    assets=['railmount/profiled.py','railmount/outline.py','convexprofile.py']
    geometry=Profile
