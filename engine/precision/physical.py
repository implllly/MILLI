"""Alternate collision meshes derived from vendor finger STL files.
Independently generated per-session. No writes to source assets.
"""
from .arm import ASSETS, _add
from functools import lru_cache
import numpy as np
from scipy.spatial import ConvexHull

@lru_cache(None)
def slices(link):
    stl=ASSETS/'meshes'/(link+'.STL')
    tri=np.fromfile(stl,dtype=[('normal','<f4',3),('points','<f4',(3,3)),('color','<u2')],offset=84)['points'].astype(float)
    a,b=tri.reshape(-1,3),np.roll(tri,-1,axis=1).reshape(-1,3)
    parts=[]
    cut=np.array([-.026,.005,.030,.050,.061,.073])
    for left,right in zip(cut[:-1],cut[1:]):
        points=[a[(a[:,0]>=left)&(a[:,0]<=right)]]
        for x in (left,right):
            crosses=(a[:,0]-x)*(b[:,0]-x)<0
            v,u=a[crosses],b[crosses]
            points.append(v+(u-v)*((x-v[:,0])/(u[:,0]-v[:,0]))[:,None])
        points=np.unique(np.round(np.vstack(points),8),axis=0)
        parts.append(points[ConvexHull(points).vertices])
    return parts

def vendor_contacts(root):
    asset=root.find('asset')
    for idx in (1,2):
        name=f'right_link{16+idx}'
        body=root.find(f".//body[@name='{name}']")
        # Clip the built-in pad approximation out; never double count a surface.
        for node in list(body.findall('geom')):
            if node.get('name') in [f'right_pad{idx}',f'right_finger_back{idx}']:
                body.remove(node)
        for j,pts in enumerate(slices(name)):
            tag=f'{name}_hull_{j}'
            _add(asset,'mesh',name=tag,vertex=pts.ravel())
            _add(body,'geom',name=tag if j<4 else f'right_pad{idx}',type='mesh',mesh=tag,group=3,
                 rgba='0 0 0 0',mass=0,solref='.002 1',solimp='.99 .999 .0001',
                 friction='1.1 .001 .00005',condim=4,contype=2,conaffinity=1)
    return root
