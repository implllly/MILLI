"""Eight-position plug/mating geometry, local mm. The EDS-205 internals are not public.
Plug X forward measured from the leading face. +Y is the pin pad side, Z across contacts.
Unkeyed 8P8C-6 drawing and historical 47 CFR 68.500 (2000), figs c2/d2. 
Match centre spacing and running clearances separately from visual body relief.
"""
from dataclasses import dataclass,asdict
import math
@dataclass(frozen=True)
class Interface:
    # Velleman 8P8C-6 (PG88XgV0BXf0-01-G), plug body and guides
    width:float=11.68
    height:float=6.60
    length:float=22.50
    pitch:float=1.02
    pad_width:float=.56
    shoulder:float=5.89
    rail_width:float=6.10
    latch_width:float=3.25
    # Historical 8-position interface gauges (numbers in mm)
    slot:float=11.9126
    throat:float=6.8326
    key_hi:float=6.2992
    key_lo:float=4.064
    catch_from_stop:float=6.7564
    # Inferred port and position of compliance. Parameters to characterise, not factory tolerances.
    stop:float=12.85
    catch_floor:float=4.98
    back_floor:float=7.05
    hinge_x:float=1.65
    hinge_y:float=3.855
    hinge_zero:float=.202
    latch_length:float=15.14
    latch_k:float=.021
    latch_d:float=.0000105
    pad_top:float=3.168
    spring_radius:float=.204
    spring_k:float=.136
    spring_d:float=.000033
    mouth_chamfer:float=.42
    @property
    def catch_x(self):return self.stop-self.catch_from_stop
    @property
    def clearance(self):return ((self.slot-self.width)/2,(self.throat-self.height)/2)
    def report(self):
        return dict(**asdict(self),catch_x=self.catch_x,side_clearance_mm=self.clearance)
    @property
    def hinge(self):return (-self.hinge_x,-self.hinge_y,0.)
    @property
    def pins(self):return [(i-3.5)*self.pitch for i in range(8)]
    @property
    def shoulder_local(self):
        # Compensate the free tab pitching angle. The outer corner is at the drawn datum when unloaded.
        return ((self.shoulder-self.hinge_x)+.695*math.sin(self.hinge_zero))/math.cos(self.hinge_zero)
    @property
    def spring(self):
        # The formed end bears on the blade at x=10, translated by compliant hinge rotation.
        return (1.35,4.505,0.),[(0,0,0),(7.6,-1.22,0),(8.82,-1.73,0),(9.57,-1.595,0),(10.7,-.97,0)]
    def validate(self):
        assert 0 < self.key_lo < self.key_hi < self.slot and self.latch_width<self.key_lo and self.rail_width<self.key_hi
        assert self.stop>self.catch_from_stop>self.shoulder and self.latch_length>self.stop
        assert self.catch_floor<self.back_floor and self.throat<self.catch_floor*2 and self.pad_top<self.height/2
DEFAULT=Interface()
DEFAULT.validate()
# Cross sections of the latch ears (2D x-y vertices, extruded through either side band).
def wing(d=DEFAULT):
    b=d.shoulder_local
    return [(-b,.137),(-b,-.695),(-b+1.56,-.62),(-1.2,-.182),(-1.2,.121)]
def shell_profile(d=DEFAULT):
    """Convex, chamfered leading cross-section in local X-Y for plug outer rails."""
    t=d.height/2;c=.21
    return [(-d.length,-t),(-c,-t),(0,-t+c),(0,t-c),(-c,t),(-d.length,t)]
def points(poly,z1,z2):
    return [(x,y,z)for z in (z1,z2)for x,y in poly]
def rails(d=DEFAULT):
    t=d.height/2;w=d.width/2;v=d.slot/2;k=d.key_hi/2;a=d.key_lo/2
    catcher=d.catch_x;lip=d.mouth_chamfer
    # axis-aligned flats behind lead-in ramps, split into distinct collision bodies
    for sign,letter in [(-1,'a'),(1,'b')]:
        yield 'side_'+letter,(lip,-d.throat/2-.1,sign*v),(d.stop+.3,d.throat/2+.1,sign*7.87)
        yield 'lip_'+letter,(lip,-7.85,sign*k),(d.stop,-d.throat/2,sign*7.8)
        yield 'catch_'+letter,(.51,-7.35,sign*a),(catcher,-d.catch_floor,sign*k)
        yield 'roof_'+letter,(lip,d.throat/2,sign*4.406),(d.stop,7.65,sign*7.77)
        yield 'end_'+letter,(d.stop,-d.throat/2,sign*4.27),(d.stop+2.,d.throat/2,sign*7.8)
    yield 'carrier',(lip,4.894,-4.405),(d.stop+.3,7.71,4.405)
    yield 'tailwall',(lip,-7.93,-a),(d.stop,-d.back_floor,a)
    yield 'rear',(d.stop+.82,-7.2,-6.2),(d.stop+2.,6.8,6.2)
def gate_ramp(d):
    # Roof of retaining prongs. Lowered on the entrance side to deflect the tab progressively.
    return [(0,-7.27),(.53,-7.27),(.53,-d.catch_floor),(0,-d.catch_floor-.39)]
def nose_ramp(d):
    t=d.height/2;w=d.width/2
    return [(-1.9,-w),(-.26,-w),(0,-w+.29),(0,w-.29),(-.26,w),(-1.9,w)]
