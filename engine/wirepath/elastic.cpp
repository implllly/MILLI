#include "elastic.hpp"
using namespace harness;
extern "C" int force_test(int n,const double*p,const double*q,const double*v,double*torque,double*stats){
    Strain s;
    if(!material(n,properties(p),q,v,torque,s))return 1;
    std::memcpy(stats,&s,sizeof(s));return 0;
}
extern "C" int integrate_beam(mjModel*m,mjData*d,int n,const double*par,int num,double*data){
    if(!structure(m,n,0,0,0)||mj_version()!=mjVERSION_HEADER||m->nu!=0||num<1)return 1;
    for(int i=0;i<num;i++){
        Strain s;
        if(!material(n,properties(par),d->qpos,d->qvel,d->qfrc_applied,s))return 2;
        double t=d->time;
        mj_step(m,d);
        std::memset(d->qfrc_applied,0,sizeof(double)*3*n);
        if(!(d->time>t))return 3;
        double*r=data+i*10;r[0]=t;
        for(int j=0;j<3;j++)r[j+1]=d->site_xpos[j];
        std::memcpy(r+4,&s,sizeof(s));
    }
    return 0;
}
