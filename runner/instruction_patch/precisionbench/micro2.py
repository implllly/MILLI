"""Slide v2: acquired grip and measured transfer of support. The original tasks remain reproducible."""
from .micro import Extraction,Guiding,Seating,RoundTrip
class Bearing:
    version='glass-2.0'
    def __init__(self,*args,marking='color',**kwargs):
        if marking not in ('color','gray','plain'):raise ValueError('unknown slide marking')
        self.marking=marking
        super().__init__(*args,**kwargs)
    def specification(self):
        s=super().specification()
        s['options']['marking']=self.marking
        return s
    def view(self,*args):
        if self.marking=='color':return super().view(*args)
        from microstage.label_view import LabelView
        return LabelView(*args,self.marking)
    def grade(self,r):
        from microstage.handover import judge2
        return judge2(self.a,r,self.witness.summary(),self.mode)
class Lift(Bearing,Extraction):task='metrology.slide.extract/v2'
class Seat(Bearing,Seating):task='metrology.slide.seat/v2'
class Load(Bearing,Guiding):task='metrology.slide.guided/v2'
class Return(Bearing,RoundTrip):task='metrology.slide.cycle/v2'
TASK={u.mode:u.task for u in (Lift,Seat,Load,Return)}
def register_slide2(register):
    for cls in (Lift,Seat,Load,Return):register(cls.task,cls)
