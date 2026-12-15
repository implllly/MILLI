// Passive per-step measurements. No force application and no control edits.
#include <mujoco/mujoco.h>
#include <math.h>
#include <stdint.h>
int measure(const mjModel*m,mjData*d,const int32_t *labels, int ticks, double *output){
  if(mj_version()!=mjVERSION_HEADER||sizeof(mjtNum)!=8||ticks<=0)return -1;
  for(int j=0;j<ticks;++j) {
    double*row=output+32*j;
    row[0]=d->time;
    mj_step(m,d);
    for(int k=0;k<d->ncon;k++) {
      const mjContact*c=&d->contact[k];
      int g=c->geom[0],h=c->geom[1];
      if(g<0||h<0)continue;
      int a=labels[g],b=labels[h];
      if(a>b){int u=a;a=b;b=u;}
      double F[6]={0};
      if(c->efc_address>=0)mj_contactForce(m,d,k,F);
      double push=F[0];
      if(a>=1&&a<=16&&b>=21&&b<=36) {
        if(b-a==20)row[15+a]+=push;else row[3]+=push;
      }
      if(a==51||b==51)row[4]+=push;
      if(a==52||b==52)row[5]+=push;
      if(a==60||b==60)row[6]+=push;
      if(a==71&&b==80)row[1]+=push;
      if(a==72&&b==80)row[2]+=push;
      if((m->geom_contype[g]==32||m->geom_contype[h]==32)&&!((a==71||a==72)&&b==80)){
        row[7]+=push;
        if(push>0){row[8]=g;row[9]=h;}
      }
      double pen=-c->dist*1.e6;
      if(pen>row[10]){row[10]=pen;row[11]=g;row[12]=h;}
      if((a>=1 && a<=63)&&(b>=1&&b<=63))row[13]=fmax(row[13],pen);
      if(a==80||b==80){if(a==70||b==70)row[14]+=push;}
    }
    row[15]=d->ncon;
  }
  return 0;
}
