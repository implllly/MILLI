"""Pass body-local collision faces directly to the optical model. No convex hull over the cavity."""
from .fixture import mj,np,Rotation
def solids(s):
    m=s.m;out=[]
    fmt={int(getattr(mj.mjtGeom,'mjGEOM_'+name.upper())):name for name in ('mesh','box','cylinder','capsule','sphere')}
    for i in range(m.ngeom):
        name=m.geom(i).name;part=m.body(m.geom_bodyid[i]).name
        if part not in ('spatula','lever','tweezer0','tweezer1','dock'):continue
        mat=np.eye(4);mat[:3,3]=m.geom_pos[i]*1.e3
        mat[:3,:3]=Rotation.from_quat(np.roll(m.geom_quat[i],-1)).as_matrix()
        info=dict(part=part,n=name,kind=fmt[int(m.geom_type[i])],half=(m.geom_size[i]*1.e3).tolist(),coord=mat.tolist())
        if info['kind']=='mesh':
            j=int(m.geom_dataid[i]);v=m.mesh_vertadr[j].item();f=m.mesh_faceadr[j].item()
            info.update(v=(m.mesh_vert[v:v+m.mesh_vertnum[j]].astype(float)*1.e3).round(7).tolist(),f=m.mesh_face[f:f+m.mesh_facenum[j]].tolist())
        out.append(info)
    return out
