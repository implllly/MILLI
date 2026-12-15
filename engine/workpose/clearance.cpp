// Conservative axis-aligned lower bound, then MuJoCo convex distances, no dynamics simulation.
#include <mujoco/mujoco.h>
#include <algorithm>
#include <cmath>
#include <vector>
#include <array>
struct Box {
    double mid[3],extent[3];
    void compute(const mjModel*m,const mjData*d,int g) {
        const double *p=d->geom_xpos+g*3,*r=d->geom_xmat+g*9,*b=m->geom_aabb+g*6;
        for(int i=0;i<3;i++,r+=3) {
            mid[i]=p[i]+r[0]*b[0]+r[1]*b[1]+r[2]*b[2];
            extent[i]=std::abs(r[0])*b[3]+std::abs(r[1])*b[4]+std::abs(r[2])*b[5]+1.e-8;
        }
    }
    bool nearby(const Box&o,double a)const{
        for(int i=0;i<3;i++)if(std::abs(mid[i]-o.mid[i])>extent[i]+o.extent[i]+a)return false;
        return true;
    }
};
extern "C" int sweep(const mjModel*m,mjData*d,int n,const double *q,int groups,const int *starts,const int *pairs,double *out){
    if(!m||!d||m->nq!=16||n<=0||groups<=0)return -1;
    std::vector<Box> bounds(m->ngeom);int calls=0;
    for(int t=0;t<n;t++,q+=16){
        mju_copy(d->qpos,q,16);
        mj_kinematics(m,d);
        mj_comPos(m,d);
        // Geom placements at the command, without collision filtering or the dynamics solver.
        for(int g=0;g<m->ngeom;g++){
            const int body=m->geom_bodyid[g];if(t&&body==0)continue;
            mj_local2Global(d,d->geom_xpos+3*g,d->geom_xmat+9*g,m->geom_pos+3*g,m->geom_quat+4*g,body,m->geom_sameframe[g]);
            bounds[g].compute(m,d,g);
        }
        for(int j=0;j<groups;j++,out+=3){
            double best=2.;int ba=-1,bb=-1;
            for(int k=starts[j];k<starts[j+1];k++){
                int a=pairs[2*k],b=pairs[2*k+1];
                if(!bounds[a].nearby(bounds[b],std::max(0.,best)))continue;
                double value=mj_geomDistance(m,d,a,b,std::max(1.e-5,best+1.e-7),nullptr);
                calls++;
                if(!std::isfinite(value))return -2;
                if(value<best){best=value;ba=a;bb=b;}
            }
            out[0]=best*1000.;out[1]=ba;out[2]=bb;
        }
    }
    return calls;
}
