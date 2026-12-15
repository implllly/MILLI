"""Target positioning error with a common feeder and exactly matched initial encoders."""
from .curved import Install
from .seal import Journal
ECCENTRIC='hydraulics.seal.offset/v1'
class Offset(Install):
    task=ECCENTRIC;version='seal-offset-1.0'
    def __init__(self,protocol,*,layout='aligned',precision='full',variant='nominal',subarc=3,**kw):
        if protocol.start!='feed' or variant!='nominal' or precision!='full' or subarc!=3:
            raise ValueError('offset evaluation starts at the common feeder and varies only position')
        super().__init__(protocol,layout=layout,variant=variant,precision=precision,subarc=subarc,**kw)
    def design(self,seed):
        from pistongland.offset import offset_cell
        return offset_cell(self.layout,seed)
    def assemble(self,c):
        from pistongland.offset import Fixed
        a=Fixed(c)
        return a,Journal(a)
