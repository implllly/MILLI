"""PrecisionBench public API. Only explicitly registered workcells appear here."""
from .core import ProtocolSpec,register,make,Harness,Invoke,replay,TASKS
from .ethernet import RJ45,CEM,TASK
register(TASK,RJ45)
from .fixtures import ICSP,USB_A,USB_C,USB_C2
from .assembly import register_fixtures
register_fixtures(register)
from .ffc import FFC,DualFFC
register(FFC,DualFFC)
from .m2 import M2,ModuleStation
register(M2,ModuleStation)
from .rail import DIN,RailStation
register(DIN,RailStation)
from .rail import DIN2,ProfiledRailStation
register(DIN2,ProfiledRailStation)
from .terminal import PT,RETURN,TerminalStation,ServiceStation
register(PT,TerminalStation)
register(RETURN,ServiceStation)
from .spindle import SEAT,CLIP,PROOF,Seating,Retain,Proof
register(SEAT,Seating)
register(CLIP,Retain)
from .description import register_spindle
register_spindle(PROOF,Proof)
from .seal import TRANSFER,INSTALL,Transfer as TransferSeal,Install as InstallSeal
register(TRANSFER,TransferSeal)
register(INSTALL,InstallSeal)
from .actuation import register_actuation
register_actuation(register_spindle)
from .curved import register_curved
register_curved(register)
from .offset import ECCENTRIC,Offset
register(ECCENTRIC,Offset)
from .optics import add_optics
add_optics(register)
from .wire import register_branches
register_branches(register)
from .micro import register_slide
register_slide(register)
from .micro2 import register_slide2
register_slide2(register)
from .bridge import register_bridge
register_bridge(register)
from .longform import LongProtocol,replay
from .clearance import register_bores
register_bores(register)
