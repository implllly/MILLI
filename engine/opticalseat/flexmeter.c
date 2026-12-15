/* The same 96-channel force monitor plus measured pad deflection and load. */
#include "instrument.c"
int padstep(const mjModel*m,mjData*d,const int32_t*ids,int ticks,int width,double*z,double*rates){
    if(m->nq!=36||m->nv!=34||m->nu!=16||m->neq||width!=112||ticks<1||ac_log)return 200;
    ac_log=rates;int stat=0;
    for(int i=0;i<ticks;i++){
        double q[16],*w=z+width*i;memcpy(q,d->qpos,sizeof(q));
        memcpy(w+96,d->qpos+30,6*sizeof(double));
        memset(w+102,0,10*sizeof(double));
        stat=ac_step(m,d);
        if(stat)break;
        measure(m,d,ids,q,w);
        for(int j=0;j<d->ncon;j++){
            const mjContact*c=d->contact+j;
            int a=c->geom[0],b=c->geom[1];
            if(a<0||b<0)continue;
            int has=m->geom_contype[a]|m->geom_contype[b];
            if((has&LENS)&&(has&RIM)){
                double f[6];mj_contactForce(m,d,j,f);
                int at=(m->geom_contype[a]==LENS?b:a)-ids[8];
                if(at>=0&&at<6)w[102+at]+=f[0];else w[108]+=f[0];
            }
        }
        for(int j=0;j<6;j++){
            int index=18+j;
            w[109]=fmax(w[109],fabs(d->qvel[28+j]));
            w[110]=fmax(w[110],m->jnt_range[2*index]-w[96+j]);
            w[111]=fmax(w[111],w[96+j]-m->jnt_range[2*index+1]);
        }
    }
    ac_log=NULL;return stat;
}
