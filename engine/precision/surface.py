"""Independent rolling, spin and tangential contact sensitivities (SI).
Only fixture and screw contact parameters change. No damping of the free joint.
"""
import numpy as np

def surface(cell,roll_um=0.,spin_um=0.,mu=None):
    assert 0<=roll_um<=50 and 0<=spin_um<=150
    # MuJoCo 3.16 clamps active sliding and moment coefficients to mjMINMU.
    # Fail explicitly on attempted sub-floor sweeps instead of reporting duplicates.
    import mujoco as mj
    if spin_um or roll_um:
        assert spin_um>=mj.mjMINMU*1.e6-1.e-8
        assert not roll_um or roll_um>=mj.mjMINMU*1.e6-1.e-8
    m=cell.m
    fixture=np.flatnonzero(m.geom_bodyid==cell.hid)
    shafts=np.fromiter(cell.shafts,dtype=int)
    ids=np.r_[fixture,shafts]
    # condim on fixture only; the screw remains a 3D contact against the feeder.
    m.geom_condim[fixture]=6 if roll_um else 4 if spin_um else 3
    if spin_um or roll_um:
        m.geom_friction[ids,1]=max(spin_um*1e-6,1.e-9)
        m.geom_friction[ids,2]=max(roll_um*1e-6,1.e-9)
    if mu is not None:
        assert .04<=mu<=1.0
        m.geom_friction[ids,0]=mu
