#include "rod.hpp"
using namespace seal;
extern "C" int predict(int n,const double*params,const double*q,const double*v,double*forces,double*summary,double*edge,double*rad){
    if(n<8||n>NMAX)return -1;
    Rod a(n,params);
    if(!a.update(q,v))return 1;
    a.forces(forces);
    for(int i=0;i<n;i++){edge[i]=a.a[i].stretch;rad[i]=a.a[i].rad;}
    std::memcpy(summary,&a.s,sizeof(a.s));
    return 0;
}
