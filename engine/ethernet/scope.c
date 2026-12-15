// Observe MuJoCo contacts at every single internal physics step.
// This function reads the model and controls; the only simulation mutation is mj_step.
#include <mujoco/mujoco.h>
#include <math.h>
#include <stdint.h>
#include <string.h>
#define N 32
int sweep(const mjModel* m,mjData* d,int n,const int32_t* tags,int qa,int body,int socket,int fi,int hand,double* out) {
  if (mjVERSION_HEADER!=mj_version() || sizeof(mjtNum)!=8 || n<1) return -1;
  for(int t=0;t<n;t++){
    double* w=out+N*t;
    w[0]=d->time; w[4]=d->qpos[qa+7]*57.295779513;
    mj_step(m,d);
    // Contacts and kinematics in d refer to the pre-integration q.
    double dx[3];
    mju_sub3(dx,d->xpos+body*3,d->xpos+socket*3);
    mju_mulMatTVec3(w+1,d->xmat+socket*9,dx);
    for(int j=1;j<4;j++) w[j]*=1000.;
    for(int j=0;j<d->ncon;j++) {
      mjContact* c=d->contact+j;
      int g=c->geom[0],h=c->geom[1];
      if(g<0||h<0)continue;
      int x=tags[g],y=tags[h];
      if(x>y){int u=x;x=y;y=u;}
      int a=m->geom_contype[g],b=m->geom_contype[h];
      double p=-c->dist*1e6;
      if(p>w[21]){w[21]=p;w[22]=g;w[23]=h;}
      if(((a|b)&31)&& !((a|b)&(32|64|128|256)) && p>w[24])w[24]=p;
      double f[6]={0};
      if(c->efc_address>=0)mj_contactForce(m,d,j,f);
      if(x>=10&&x<18&&y>=20&&y<28){
        if(y-x==10)w[5+x-10]+=f[0];
        else w[13]+=f[0];
      }
      if(x==30&&y==31)w[14]+=f[0];
      if((x==1||x==2)&&y==33)w[14+x]+=f[0];
      if(((a|b)&32)&&((a|b)&(1|4|8|16|64|128|256))){w[17]+=f[0];w[25]=g;w[26]=h;}
      if((a&32)&&(b&32))w[18]+=f[0];
      if((a|b)&(2|8|16)){
        if((a|b)&256)w[19]+=f[0];
        if((a|b)&128)w[20]+=f[0];
      }
      if(x==32&&y==34)w[27]+=f[0];
      if((a|b)&32&&((a|b)&(2|8|16)))w[28]+=f[0];
      if(x==30&&y==35)w[30]+=f[0];
    }
    for(int j=0;j<mjNISLAND;j++)if(d->solver_niter[j]>w[29])w[29]=d->solver_niter[j];
    w[31]=d->ncon;
  }
  return 0;
}
