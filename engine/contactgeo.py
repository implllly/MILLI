"""Export the simulator's compiled collision primitives in their true body coordinates (mm).
No rendering package is imported on the dynamics process.
"""
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation
TYPES={int(getattr(mj.mjtGeom,'mjGEOM_'+k.upper())):k for k in ('mesh','box','capsule','sphere','cylinder','ellipsoid')}
def compiled(m,keep):
    for i in range(m.ngeom):
        name=m.geom(i).name
        part=m.body(m.geom_bodyid[i]).name
        if not keep(part,name):continue
        M=np.eye(4);M[:3,3]=m.geom_pos[i]*1000.
        M[:3,:3]=Rotation.from_quat(np.roll(m.geom_quat[i],-1)).as_matrix()
        g=dict(n=name,part=part,coord=M.tolist(),half=(1000.*m.geom_size[i]).tolist(),kind=TYPES[int(m.geom_type[i])])
        if g['kind']=='mesh':
            j=int(m.geom_dataid[i]);v=int(m.mesh_vertadr[j]);f=int(m.mesh_faceadr[j])
            g.update(v=(m.mesh_vert[v:v+m.mesh_vertnum[j]].astype(float)*1000.).tolist(),f=m.mesh_face[f:f+m.mesh_facenum[j]].tolist())
            assert min(min(face)for face in g['f'])>=0 and max(max(face)for face in g['f'])<len(g['v'])
        yield g
def c_inner(m):
    def keep(part,n):
        if part=='target':return n.startswith(('tongue','land','rear_','datum_stop'))
        if part=='plug':return n.startswith(('insulator','liner'))
        return part.startswith(('leaf','earth','detent'))or part=='backing'
    shapes=list(compiled(m,keep))
    assert len([s for s in shapes if s['n'].startswith('land')])==16
    assert len([s for s in shapes if s['n'].startswith('ground')])==4
    assert len([s for s in shapes if s['n'].startswith('latch')])==2
    assert len([s for s in shapes if s['n'].startswith('contact')])==16
    assert len([s for s in shapes if s['n']=='datum_stop'])==1
    return shapes
