// Independent simulation playback. Contact-frame force to world vertical, distinguished by physical supporting body.
#include <cmath>
#include <cstdint>
#include <algorithm>
#include <mujoco/mujoco.h>
extern "C" int observe_loads(const mjModel*m,mjData*d,int target,const int32_t*category,
    int n,int hold,const double*controls,const double*position,const double*velocity,double*rows){
    if(n<=0||hold<=0||m->nu!=16||m->neq||m->ntendon||mjVERSION_HEADER!=mj_version())return -1;
    for(int t=0;t<n;t++){
        std::copy(controls+16*t,controls+16*t+16,d->ctrl);
        for(int h=0;h<hold;h++){
            double*out=rows+(t*hold+h)*12;
            std::fill(out,out+12,0.);out[0]=d->time;
            mj_step(m,d);
            for(int i=0;i<d->ncon;i++){
                const mjContact&c=d->contact[i];int a=c.geom[0],b=c.geom[1];
                if(a<0||b<0)return -2;
                if(c.efc_address<0||(a!=target && b!=target))continue;
                int k=category[a==target?b:a];if(k<1||k>10)return -3;
                double f[6]={};mj_contactForce(m,d,i,f);
                double world[3];mju_mulMatTVec(world,c.frame,f,3,3);
                double z=world[2]*(a==target?-1.:1.);
                out[k]+=z;
                out[11]+=z;
            }
        }
        for(int j=0;j<m->nq;j++)if(d->qpos[j]!=position[t*m->nq+j])return t+1;
        for(int j=0;j<m->nv;j++)if(d->qvel[j]!=velocity[t*m->nv+j])return t+1;
    }
    return 0;
}
