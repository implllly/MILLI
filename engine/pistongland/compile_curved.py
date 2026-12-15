"""Generate the multi-capsule observer from the frozen single-capsule implementation.
Only the grouping of collision elements changes. The constitutive kernel, forces and shape law are identical.
"""
from pathlib import Path
import hashlib,ctypes,mujoco,subprocess,tempfile
def get(name,expected):
    data=Path('pistongland',name+'.cpp').read_bytes()
    if hashlib.sha256(data).hexdigest()!=expected:raise ValueError(name)
    return data.decode()
def generated():
    src=get('material','7397d2bb9b3c1ec4ca2cf4d1a33102d38900e9059328e876df5e8a0b22752ff2')
    header=get('measure','92920a9683824f1e9287b1bc40e9b5e178c64eb04f1fb5e48b7765a167309b57')
    def swap(a,b):
        nonlocal src
        assert src.count(a)==1,a
        src=src.replace(a,b)
    swap('int g0,int n,double*r){','int g0,int n,int arcs,double*r){')
    swap('int id=g-g0;','if(g<g0)return 4; int id=(g-g0)/arcs;'.replace('; int',';\n            int'))
    swap('if(n<20||n>NMAX','int arcs=index[6];\n    if(arcs<1||arcs>9||n<20||n>NMAX')
    swap('g+n>m->ngeom','g+n*arcs>m->ngeom')
    swap('for(int i=0;i<n;i++)if(m->geom_bodyid[g+i]!=b+i||m->geom_contype[g+i]!=1||m->body_dofadr[b+i]!=v+i*6||',
         'for(int i=0;i<n*arcs;i++)if(m->geom_bodyid[g+i]!=b+i/arcs||m->geom_contype[g+i]!=1||m->body_dofadr[b+i/arcs]!=v+(i/arcs)*6||')
    swap('for(int i=0;i<n;i++)m->geom_size[3*(g+i)]=rod.a[i].rad;',
         'for(int i=0;i<n;i++)for(int k=0;k<arcs;k++)m->geom_size[3*(g+i*arcs+k)]=rod.a[i].rad;')
    swap('forces(m,d,tag,g,n,r)','forces(m,d,tag,g,n,arcs,r)')
    return header.replace('#include "material.cpp"',src)
if __name__=='__main__':
    folder=Path('experiments/pistongland')
    lib=Path(mujoco.__path__[0]);so,=lib.glob('libmujoco.so.*')
    with tempfile.TemporaryDirectory(dir=folder)as tmp:
        f=Path(tmp)/'complete.cpp';f.write_text(generated())
        target=f.with_suffix('.so')
        subprocess.run(['g++','-Wall','-Wextra','-Werror','-O3','-std=c++17','-fPIC','-shared','-I'+str(lib/'include'),
            '-Ipistongland',str(f),'-Wl,-rpath,'+str(lib),str(so),'-o',str(target)],check=True)
        assert ctypes.CDLL(str(target.resolve())).simulate
        target.replace(folder/'curved.so')
        print(hashlib.sha256((folder/'curved.so').read_bytes()).hexdigest())
