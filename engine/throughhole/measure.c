// Passive observation after mj_step with no external forces. One sample per integrator tick.
#include <mujoco/mujoco.h>
#include <stdint.h>
#include <math.h>
int trace(const mjModel *m,mjData *d,const int32_t *code,int n,double *out){
 if(mj_version()!=mjVERSION_HEADER||sizeof(mjtNum)!=8||m->nq!=23||m->nu!=16||n<1)return -1;
 for(int it=0;it<n;it++){
    double *v=out+it*32;
    v[0]=d->time;
    for(int j=0;j<7;j++)v[j+1]=d->qpos[16+j];
    mj_step(m,d);
    for(int j=0;j<d->ncon;j++){
      mjContact *c=&d->contact[j];
      int g=c->geom[0],h=c->geom[1];
      if(g<0||h<0)return -2;
      int a=code[g],b=code[h];
      if(b<a){int t=a;a=b;b=t;}
      double F[6]={0.};
      if(c->efc_address>=0)mj_contactForce(m,d,j,F);
      double x=F[0],p=-c->dist*1.e6;
      if((a==10||a==11)&&b==20)v[8+a-10]+=x;
      else if(a==20&&b==30)v[16]+=x;
      else if(a==20&&b==31)v[17]+=x;
      else if(a>=1&&a<=6&&b==32)v[9+a]+=x;
      else{v[18]+=x;if(x>v[19]){v[19]=x;v[20]=g;v[21]=h;}}
      if(a>=1&&a<=6&&p>v[22])v[22]=p;
      if(p>v[23]){v[23]=p;v[24]=g;v[25]=h;}
    }
    for(int k=0;k<d->nisland&&k<mjNISLAND;k++)v[26]=fmax(v[26],d->solver_niter[k]);
    v[27]=d->ncon;
    for(int j=0;j<mjNWARNING;j++)if(d->warning[j].number)return -3;
    for(int j=0;j<m->nv;j++)if(d->qfrc_applied[j]!=0.)return -4;
    for(int j=0;j<m->nbody*6;j++)if(d->xfrc_applied[j]!=0.)return -5;
 }
 return 0;
}
