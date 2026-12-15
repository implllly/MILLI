// Passive AC-One diagnostic. One independent accumulator for each workcell instance.
#pragma once
#include <mujoco/mujoco.h>
#include <math.h>
#include <stdint.h>
static _Thread_local double *ac_log;
static inline int ac_step(const mjModel*m,mjData*d){
    mj_step(m,d);
    double *out=ac_log;
    if(out==NULL||m->nu!=16||d->nisland>mjNISLAND)return 220;
    for(int i=0;i<16;i++){
        double v=fabs(d->qvel[i]),f=fabs(d->qfrc_actuator[i]),q=d->qpos[i];
        if(!(isfinite(v)&&isfinite(f)&&isfinite(q)))return 221;
        if(v>out[1+i]){out[1+i]=v;out[17+i]=out[0];}
        if(f>out[33+i]){out[33+i]=f;out[49+i]=out[0];}
        double overlap=fmax(m->jnt_range[2*i]-q,q-m->jnt_range[2*i+1]);
        if(overlap>out[65+i])out[65+i]=overlap;
    }
    out[0]+=1.;
    return 0;
}
#define mj_step(M,D) do{int stat=ac_step((M),(D));if(stat)return stat;}while(0)
