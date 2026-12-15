"""Paired challenge poses. These are development diagnostics, never a random performance sample."""
from .drive import run
import sys
S=dict(X=339.,angle=-87.,spread=29.,back=32.,side=-41.,other=62.,saddle=True,rubber=.000325,impedance=.91)
SCRIPT=dict(down=24.,proof=.142,close_early=.23)
TRIALS={
    'nominal':({},{}),
    'short':({},{'shift':.42}),
    'missing':({'missing':4},{}),
    'wide':({'width':6.612},{}),
    'wrongface':({'reverse':True},{}),
    'unlocked':({},{'optional':'open','proof':1.02}),
    'bias':({},{'y':-.405}),
    'yaw':({'yaw':.82},{}),
    'thin':({'thickness':.275},{}),
    'thick':({'thickness':.315},{}),
    'alt1':({'X':333.,'Y':-.5,'angle':-82.,'root':-17.},{}),
    'alt2':({'X':347.,'Y':-12.,'angle':-91.,'root':-23.},{}),
    'alt3':({'X':341.,'Y':-4.,'angle':-85.,'root':-22.},{}),
    'stiff':({'EI':7.5e-6},{}),
    'soft':({'EI':1.85e-6},{}),
    'long':({'beams':10},{}),
    'fine':({'beams':14,'segment':2.7},{})}
def parts(k,dt=10.):
    design,plan=TRIALS[k]
    return (dict(S,step=dt,**design),dict(SCRIPT,**plan))
def suite(prefix,dt,names):
    for k in names:run(prefix+k,*parts(k,dt))
if __name__=='__main__':suite(sys.argv[1],float(sys.argv[2]),sys.argv[3:])
