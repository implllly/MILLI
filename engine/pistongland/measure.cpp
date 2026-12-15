// Instrument AC-One after each MuJoCo step. This is a pure observer. See production.py for
// comparison of the tabulated speed/effort limits with the installed URDF before each run.
#include "rod.hpp"
inline void monitoredStep(const mjModel*m,mjData*d,double*obs){
    mj_step(m,d);
    constexpr double vmax[]={5.5,5.5,5.5,20.,20.,20.,.053,.053};
    constexpr double fmax[]={27.,27.,27.,7.,7.,7.,300.,300.};
    if(m->nu!=16)return;
    for(int i=0;i<16;i++){
        int j=i%8;
        double u=std::abs(d->qvel[i]);
        if(j<6)obs[86]=std::max(obs[86],u/vmax[j]);
        else obs[87]=std::max(obs[87],u);
        obs[88]=std::max(obs[88],std::abs(d->qfrc_actuator[i])/fmax[j]);
        double q=d->qpos[i];
        obs[95]=std::max(obs[95],std::max(m->jnt_range[2*i]-q,q-m->jnt_range[2*i+1]));
    }
}
#define mj_step(M,D) monitoredStep((M),(D),r)
#include "material.cpp"
#undef mj_step
