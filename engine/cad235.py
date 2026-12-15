"""Measure connector CAD. No scene generation or export to the official track."""
from pathlib import Path
import json,sys
root=Path('experiments/h235').resolve()
src=root/'source'
sys.path.insert(0,str(root/'tools'))
import numpy as np,trimesh as tm
import io,zipfile
def kicad(name):
 import gmsh as g
 g.initialize();g.option.setNumber('General.Terminal',0)
 g.model.add(name)
 M=g.model
 o=M.occ
 vs=o.importShapes(str(src/(name+'.step')))
 o.synchronize()
 for k,v in [('Mesh.MeshSizeMax',.58),('Mesh.MeshSizeMin',.018),('Mesh.MeshSizeFromCurvature',60),('Mesh.Algorithm',6),('General.NumThreads',2)]:
  g.option.setNumber(k,v)
 M.mesh.generate(2)
 tag,xyz,_=M.mesh.getNodes()
 vertices=np.zeros((tag.max().item()+1,3))
 vertices[tag]=xyz.reshape(-1,3)
 a=[];b=[]
 for d,i in vs:
  if d!=3:continue
  for s,j in M.getBoundary([(3,i)],oriented=False):
   t,q=M.mesh.getElementsByType(2,j)
   a.append(q.reshape(-1,3))
   b.extend([i]*len(t))
 faces=np.vstack(a)
 print(name,len(vs),len(faces),len(tag),flush=True)
 g.finalize()
 return vertices,faces,np.array(b)
def maps(name):
 f=root/(name+'.npz')
 if not f.exists():
  if name.startswith('RJ45'):
   with zipfile.ZipFile(src/'nist1stl.zip')as z:
    m=tm.load(io.BytesIO(z.read(name+'.STL')),file_type='stl')
    pts=m.vertices-[377.6105,276.8883,56.7159]
    a=(pts,m.faces,np.zeros(len(m.faces),int))
  else:a=kicad(name)
  with f.open('xb')as g:np.savez_compressed(g,v=a[0],f=a[1],id=a[2])
 with np.load(f,allow_pickle=False)as d:
  return tm.Trimesh(d['v'],d['f'],process=False),d['id']
def ranges(m,axis,yz):
 u=np.eye(3)[axis]
 p=np.insert(np.array(yz,float),axis,-100.)
 xyz,_,_=m.ray.intersects_location([p],[u])
 return np.unique(np.round(xyz.reshape(-1,3)[:,axis],4)).tolist()
if __name__=='__main__':
 for name in ['RJ45_Male','RJ45_Female','usb4105','usbplug','rjhse','rj_molex']:
  m,h=maps(name)
  print(name,'bounds',m.bounds.round(5).tolist(),len(m.faces),'tris',len(set(h)),'labels',flush=True)
  if name=='usb4105':
   for y in [-3.55,-3.4,-3.2,-2.5,-1.4,0.,1.,2.]:
    print('Y',y,'X',ranges(m,0,[y,1.73]),'Z',ranges(m,2,[.63,y]),flush=True)
  if name=='usbplug':
   for z in [6.95,6.75,6,4,2,1.]:
    print('Z',z,'Y',ranges(m,1,[0,z]),'X',ranges(m,0,[.65,z]),flush=True)
  if name=='RJ45_Female':
   for z in [1.,4.,9.,11.,12.9,13.5]:
    print('Z',z,'X',ranges(m,0,[0,z]),'Y',ranges(m,1,[.1,z]),flush=True)
