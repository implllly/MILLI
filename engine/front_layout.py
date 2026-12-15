"""H87, AC-One calibration before committing to a new task layout.
No source change to the historical right-hand workcell. A single-process
context redirects only the per-reset target and jig references. All simulator
dynamics, view calibration, registration and labels remain the original ones.
"""
from contextlib import contextmanager
from dataclasses import dataclass,asdict
from pathlib import Path
import threading,numpy as np,hashlib,json,sys,os
from precision import env,pick,supply
from precision.half import Half
from precision.arm import vertical_ik
ROOT=Path('experiments/h87')
def sha(f):return hashlib.sha256(Path(f).read_bytes()).hexdigest()
@dataclass(frozen=True)
class Layout:
    target:tuple
    pocket:tuple
    def goal(self):return np.r_[self.target,.04]
    def feed(self):return np.r_[self.pocket,.04]
LAYOUTS={'legacy':Layout((.350,-.250),(.290,-.250)),
         'center':Layout((.382,-.036),(.361,.045)),
         'diagonal':Layout((.370,-.014),(.312,.040)),
         'across':Layout((.370,-.039),(.370,.039))}
CFG=dict(segments=48,dt=.00025,bias=.00085,clearance=.00015,allowance=.00004,
             spin=10,rolling=10,core_sides=192,ccd=1.e-10,horizon=125)
@contextmanager
def fixture(name):
    x=LAYOUTS[name]
    assert threading.current_thread()==threading.main_thread()
    prev=env.CENTER,pick.ORIGIN,supply.ORIGIN
    assert np.array_equal(prev[0],LAYOUTS['legacy'].goal())
    assert all(np.array_equal(v,LAYOUTS['legacy'].feed())for v in prev[1:])
    assert np.linalg.norm(x.feed()-x.goal())>=.059
    try:
        env.CENTER=x.goal();pick.ORIGIN=supply.ORIGIN=x.feed()
        yield x
    finally:
        env.CENTER,pick.ORIGIN,supply.ORIGIN=prev
def check_layout(e,name,seed):
    c=LAYOUTS[name]
    goal=env.scenario(seed,CFG['bias'])['target']
    np.testing.assert_array_equal(goal,e.cell.target)
    assert np.linalg.norm(e.cell.target-c.goal())<=.01000001
    if e.start=='pick':
        f=e.cell.m.body('feed').id
        np.testing.assert_array_equal(e.cell.m.body_pos[f],c.feed())
        np.testing.assert_allclose(e.d.xpos[f],c.feed(),rtol=0.,atol=1.e-9)
        assert np.linalg.norm(e.cell.seen_feed[:2]-c.feed()[:2])<=.000425
def margin(e,q):
    v=q[...,:6]
    return np.minimum(v-e.arm.lo[:6],e.arm.hi[:6]-v)
def envelope(e,x):
    # All commanded x and y are in the work order +/- 14 mm, with 10
    # mm XY work position and 850 um bias. Grid includes all corners
    # at 5 mm pitch and the maximum and minimum travel heights.
    delta=np.arange(-25,26,5)*.001
    z=np.linspace(.040,.074,18)
    points=np.array([x.goal()+[dx,dy,height-.04]for dx in delta for dy in delta for height in z]+[
        x.feed()+[dx,dy,height-.04]for dx in [-.0005,.0005]for dy in [-.0005,.0005]for height in z])
    poses=np.array([e.arm.targets(p,.016)for p in points])
    lim=margin(e,poses);i,j=np.unravel_index(lim.argmin(),lim.shape)
    return dict(grid=len(points),nearest_joint=int(j+1),min_rad=float(lim.min()),closest_tcp=points[i].tolist(),
                min_per_axis=lim.min(0).tolist(),separation_mm=1000*np.linalg.norm(x.goal()-x.feed()))
def main():
    assert not os.getenv('CUDA_VISIBLE_DEVICES')
    e=Half(start='pick',**CFG)
    for key,x in LAYOUTS.items():
        try:print(key,envelope(e,x))
        except ValueError as err:print(key,'excluded',str(err))
if __name__=='__main__':main()
