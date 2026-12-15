"""Explicit guide clearances. Compile a new bore. Keep the external and female helical solids unchanged."""
from .sensing import *
from free229 import initialize,fixture,CFG,Half,key_xml,unmotorize,ET
from .capture import geom_mesh
from precision.tapped import MAJOR
from functools import lru_cache
# Radial design allowance in micrometres. 70 is the original. These are simulation sweep values.
ALLOW={'bore_030':30,'bore_045':45,'nominal':70,'bore_100':100,'bore_150':150}
@lru_cache(1)
def standard():return model(0)[0]
def certify(m,ref,value):
    assert (m.nq,m.nv,m.nu,m.neq,m.ntendon,m.ngeom)==(22,20,8,0,0,ref.ngeom)
    np.testing.assert_array_equal(m.geom_bodyid,ref.geom_bodyid)
    assert all(m.geom(i).name==ref.geom(i).name for i in range(m.ngeom))
    guide=np.array([i for i in range(m.ngeom)if m.geom(i).name.startswith('wall')])
    assert len(guide)==64
    keep=np.ones(m.ngeom,bool);keep[guide]=False
    for field in ('geom_pos','geom_quat','geom_size','geom_type','geom_contype','geom_conaffinity'):
        np.testing.assert_array_equal(getattr(m,field)[keep],getattr(ref,field)[keep],err_msg=field)
    for field in ('geom_condim','geom_friction','geom_solimp','geom_solref',
       'actuator_gainprm','actuator_biasprm','actuator_ctrlrange','geom_dataid','mesh_face','mesh_vertadr','jnt_axis','jnt_range'):
        np.testing.assert_array_equal(getattr(m,field),getattr(ref,field),err_msg=field)
    # Changing the bore volume changes only the mass and principal axes of the fixed block.
    b=m.body('fixture').id
    assert m.body_dofnum[b]==0 and m.body_weldid[b]==0
    stays=np.arange(m.nbody)!=b
    for field in ('body_mass','body_inertia','body_ipos','body_iquat'):
        np.testing.assert_array_equal(getattr(m,field)[stays],getattr(ref,field)[stays],err_msg=field)
    assert abs(m.body_mass[b]-ref.body_mass[b])<.00001
    assert value==70 or (m.body_mass[b]-ref.body_mass[b])*(value-70)<0.
    mesh=m.geom_dataid[guide[0]]
    vmask=np.ones(len(m.mesh_vert),bool)
    u=m.mesh_vertadr[mesh];vmask[u:u+m.mesh_vertnum[mesh]]=False
    np.testing.assert_array_equal(m.mesh_vert[vmask],ref.mesh_vert[vmask])
    # Validate across flats in the real compiled collision hull, including MuJoCo's mesh re-centering.
    radii=[];z=[]
    for i in guide:
        vs,faces=geom_mesh(m,i)
        axis=vs[:,:2].mean(0);axis/=np.linalg.norm(axis)
        radii.append(np.min(vs[:,:2]@axis))
        z.extend(vs[:,2])
    np.testing.assert_allclose(np.array(radii),MAJOR*1.e3+.001*value,atol=2.e-6,rtol=0.)
    np.testing.assert_allclose([min(z),max(z)],[-6.,-.05],atol=2.e-6,rtol=0.)
    return dict(walls=len(guide),diameter_mm=round(float(np.mean(radii))*2,7),min_radius_mm=float(min(radii)),
         max_radius_mm=float(max(radii)),radial_um=value,total_geoms=m.ngeom,faces=m.nmeshface,fixture_g=float(m.body_mass[b]*1000.))
def compile_bore(variant):
    ref=standard();value=ALLOW[variant];gap=value*1.e-6
    if variant=='nominal':return model(0)
    initialize()
    with fixture('open'):
        part=Half(start='pick',**dict(CFG,clearance=gap))
        s=part.tap
        tree=ET.fromstring(key_xml(s.segments,part.dt,s.solref,len(part.sensor.walls),gap,s.allowance,s.clock,
            part.external_phase,True,.0025,s.core_sides))
        unmotorize(tree)
        m=mj.MjModel.from_xml_string(ET.tostring(tree,encoding='unicode'))
    m.opt.ccd_iterations=ref.opt.ccd_iterations;m.opt.ccd_tolerance=ref.opt.ccd_tolerance
    m.opt.timestep=ref.opt.timestep
    for arr in ('geom_friction','geom_solref','geom_solimp','geom_condim'):
        getattr(m,arr)[:]=getattr(ref,arr)
    for b in ('fixture','feed'):m.body(b).pos[:]=ref.body(b).pos
    certify(m,ref,value)
    return m,mj.MjData(m)
def tour():
    for key,value in ALLOW.items():
        m,d=compile_bore(key);print(key,certify(m,standard(),value),flush=True)
if __name__=='__main__':tour()
