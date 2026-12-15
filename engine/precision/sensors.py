"""Native accounting for vertical M3 workcells with explicitly declared jaw axes.
Keeps V1 audit and contact evidence distinct. Training sees only tool loads.
"""
import sys,platform
import os,ctypes as ct,subprocess,hashlib
from functools import lru_cache
from pathlib import Path
import numpy as np
import mujoco as mj
from .metrology import Metrology
from .supply import ORIGIN
from .audit import AuditCell

@lru_cache(None)
def _linux_binary():
    root=Path(mj.__file__).resolve().parent
    binary=next(root.glob('libmujoco.so.*'))
    src=Path(__file__).with_suffix('.c')
    sig=hashlib.sha256(src.read_bytes()+str(binary).encode()).hexdigest()[:20]
    out=src.resolve().parents[1]/'results'/'native'/f'sensors_{sig}.so'
    if not out.exists():
        out.parent.mkdir(parents=True,exist_ok=True)
        tmp=out.with_suffix(f'.{os.getpid()}.tmp')
        subprocess.run(['cc','-std=c11','-O3','-Wall','-Werror','-shared','-fPIC','-ffp-contract=off',
                        str(src),'-I'+str(root/'include'),str(binary),'-lm','-Wl,-rpath,'+str(root),
                        '-o',str(tmp)],check=True)
        tmp.replace(out)
    return out

@lru_cache(None)
def load():
    if os.name == 'nt':
        out = Path(__file__).resolve().parents[1] / 'results/native/sensors.dll'
    elif sys.platform == 'darwin' or platform.machine().lower() in ('arm64', 'aarch64'):
        out = Path(__file__).resolve().parents[1] / 'results/native/sensors.so'
    else:
        out = _linux_binary()
    lib=ct.CDLL(str(out))
    assert lib.sensor_header()==lib.sensor_version()==mj.mj_version()
    lib.monitor.argtypes=[ct.c_void_p,ct.c_void_p,ct.c_int]+[ct.c_void_p]*8
    lib.monitor.restype=ct.c_int
    return lib.monitor

NAMES=('max_overlap','peak_contact','peak_speed','held_ticks','wall_contact_ticks',
       'unphysical','crossing_count','entered','bilateral_ticks','max_tilt','tested_steps','retained_ticks')
EXTRA=('hit','support_time','clamp_seen','max_follow_error','highest','held_time',
       'contact_clock','lifted','raised','lose','fall')
def types(x,i):
    if i in (5,7):return bool(x)
    if i in (3,4,6,8,10,11):return int(x)
    return float(x)

class Instrument(Metrology):
    def __init__(self,env):
        assert isinstance(env.cell,AuditCell)
        self.kernel=load()
        super().__init__(env,False)
        c=self.cell
        c.measure=self.original
        self.reset_original=c.reset_audit
        m=c.m
        assert m.geom(c.capid).name=='cap'
        assert len(self.walls)==max(self.walls)-min(self.walls)+1
        assert abs(m.site_pos[c.tipid,2]+.0142)<1.e-12
        assert self.qvel+6==m.nv and m.nflex==0
        assert not m.nplugin
        assert c.arm.qidx[-1]!=c.arm.qidx[-2]
        def limits(stem):
            ids=[i for i in range(m.ngeom) if m.geom(i).name.startswith(stem)]
            if not ids:return [-1,-1]
            assert len(ids)==max(ids)-min(ids)+1
            return [min(ids),max(ids)]
        self.ids=np.array([c.sid,self.plate,self.feeder,self.f1,self.f2,c.capid,c.shaftid,min(self.walls),
                           max(self.walls),self.qvel,c.arm.site,*c.arm.qidx[-2:],*limits("female"),*limits("liner")],dtype=np.int32)
        self.cfg=np.empty(9)
        self.calibration=getattr(c.arm,'gap_calibration',(1.,0.))
        self.buf=np.zeros((round(.5/self.dt),6))
        self.last=self.buf[:0]
        c.move=self.move
        c.reset_audit=self.audit_reset
    def reset(self):
        super().reset()
        self.v=np.zeros(15)
        self.pk=np.zeros(11)
        self.pk[4]=-1.
        self.sm=np.zeros(32)
        self.warn=False
        self.pointers=None
    def audit_reset(self):
        c=self.cell
        self.reset_original()
        if self.feeder==-1 or not getattr(c,'has_pick',None) and getattr(c,'stage','')!='insertion':
            self.reset()
        # PickCell calls reset_audit twice. At the next episode stage may still be
        # insertion at reset time, so use the explicit reset() in the driver, and
        # reinitialize on the first tick of each new pickup (d.time==0).
        self.v.fill(0.)
        self.warn=False
    def move(self,xyz,gap=.0048,steps=20):
        c=self.cell
        d,m=c.d,c.m
        if d.time==0. and self.sm[0]>0:self.reset()
        c.xyz=np.asarray(xyz)
        c.arm.command(d,c.xyz,gap)
        stage=getattr(c,'stage','insertion')
        phase=0
        if stage!='insertion':
            if stage not in c.marks:c.marks[stage]=round(d.time,7)
            phase=1 if stage=='settle' else 2 if stage in ('grasp','close') else 3 if stage in (
                'lift','clearance','lower','verify') else 4 if stage=='transfer' else 5
        self.cfg[:]=[c.clearance,c.entry,*c.target,phase,ORIGIN[2],*self.calibration]
        if len(self.buf)<steps:
            self.buf=np.zeros((steps,6))
            self.pointers=None
        if self.pointers is None:
            self.pointers=tuple(a.ctypes.data for a in (self.ids,self.cfg,self.v,self.pk,self.sm,
                                self.sum_stats,self.peak_stats,self.buf))
        assert isinstance(steps,(int,np.integer)) and steps>0
        ret=self.kernel(m._address,d._address,int(steps),*self.pointers)
        if ret:raise ArithmeticError(f'MuJoCo observer code {ret}')
        self.last=self.buf[:steps]
        self.warn=self.warn or bool(np.any(d.warning.number))
        c.audit['solver_warning']=self.warn
        for i,k in enumerate(NAMES):c.audit[k]=types(self.v[i],i)
        if phase:
            for i,k in enumerate(EXTRA):
                x=self.pk[i]
                setattr(c,k,bool(x) if i in (0,7,8,10) else int(x) if i in (2,9) else float(x))
    def finish(self,details=True):
        self.tick=int(self.sm[0])
        self.max_force_residual=float(self.sm[1])
        self.maxiter,self.iterlimit,self.bilateral,self.grip_air,self.supported,self.retain=map(int,self.sm[2:8])
        self.record=True
        result=super().finish(details)
        self.record=False
        result['aligned_retained_s']=int(self.sm[8])*self.dt
        return result
