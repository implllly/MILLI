// Passive, unfiltered measurements in SI except penetrations in micrometres.
// Each state is the left endpoint of the transition whose constraint forces are sampled.
#include <mujoco/mujoco.h>
#include <stdint.h>
#include <math.h>
enum { OUTER=1,MALE=2,LEAF=4,LAND=8,LATCH=16,ROBOT=32,WIRE=64,BOARD=128,OTHER=256,
       RIDGE=2048,INSERT=4096,PLASTIC=8192,GROUND=16384 };
static void worst(double *r,double v,int g,int h) {
 if (v>r[0]) {r[0]=v; r[1]=g; r[2]=h;}
}
#ifdef FORMED
#define OBSERVE formed_witness
#define WIDTH 64
#else
#define OBSERVE witness
#define WIDTH 56
#endif
int OBSERVE(const mjModel *m,mjData *d,const int32_t *code,int n,double *out,int plug,int back){
 if (mj_version()!=mjVERSION_HEADER||sizeof(mjtNum)!=8||m->nu!=16||m->neq||n<1||
     plug<16||plug+7>m->nq||back>=m->nq)return -1;
 for(int t=0;t<n;t++){
    double *v=out+t*WIDTH;
    v[0]=d->time;
    for(int j=0;j<7;j++)v[j+1]=d->qpos[plug+j];
    if(back>=0)v[8]=d->qpos[back];
    mj_step(m,d);
    for(int i=0;i<d->ncon;i++){
      const mjContact *c=&d->contact[i];
      int g=c->geom[0],h=c->geom[1];
      if(g<0||h<0)return -2;
      int a=code[g],b=code[h];
      if(b<a){int k=a;a=b;b=k;}
      int cg=m->geom_contype[g],ch=m->geom_contype[h];
      double F[6]={0.};
      if(c->efc_address>=0)mj_contactForce(m,d,i,F);
      double x=F[0],p=-c->dist*1e6;
      if((a==71||a==72)&&b==80)v[a-62]+=x;
      else if(cg==ROBOT||ch==ROBOT) {
        v[11]+=x;worst(v+12,x,g,h);
      }
      if(a>=1&&a<=16&&b>=21&&b<=36){
        if(b==a+20)v[31+a]+=x;
        else v[15]+=x;
      }
      if(a==60||b==60)v[16]+=x;
      if(a>=51&&a<=54)v[17+a-51]+=x;
      else if(b>=51&&b<=54)v[17+b-51]+=x;
      if(a==70&&b==80)v[21]+=x;
      worst(v+22,p,g,h);
      // Include the metal nose, side rails, ground fingers, dielectric, and all compliant pairs.
      if((cg&(MALE|LEAF|LAND|INSERT|LATCH|GROUND|RIDGE|PLASTIC|OUTER))&&
         (ch&(MALE|LEAF|LAND|INSERT|LATCH|GROUND|RIDGE|PLASTIC|OUTER))) {
         worst(v+25,p,g,h);
         if(cg==LEAF||ch==LEAF) v[28]=fmax(v[28],p);
         if(cg==RIDGE||ch==RIDGE)v[29]+=x;
      }
      // Exterior panel and feeder are BOARD. The feeder is allowed, the instrument is not.
      if((a==90||b==90)&&(cg==MALE||ch==MALE||cg==INSERT||ch==INSERT||cg==LAND||ch==LAND)){
          v[48]+=x;worst(v+49,x,g,h);
      }
      if(cg==WIRE||ch==WIRE)v[52]+=x;
      if((cg==GROUND&&ch==LAND)||(cg==LAND&&ch==GROUND))v[53]+=x;
#ifdef FORMED
      int shield=(a>=41&&a<=44)?a:((b>=41&&b<=44)?b:0);
      if(shield){
          if(cg==PLASTIC||ch==PLASTIC)v[56+shield-41]+=x;
          if(cg==RIDGE||ch==RIDGE)v[60+shield-41]+=x;
      }
#endif
      if((cg==MALE&&ch==RIDGE)||(cg==RIDGE&&ch==MALE))v[54]+=x;
      if((cg==INSERT&&ch==RIDGE)||(cg==RIDGE&&ch==INSERT))v[55]+=x;
    }
    for(int j=0;j<d->nisland&&j<mjNISLAND;j++)v[30]=fmax(v[30],d->solver_niter[j]);
    v[31]=d->ncon;
    for(int j=0;j<mjNWARNING;j++)if(d->warning[j].number)return -3;
    for(int j=0;j<m->nv;j++)if(d->qfrc_applied[j]!=0.)return -4;
    for(int j=0;j<m->nbody*6;j++)if(d->xfrc_applied[j]!=0.)return -5;
 }
 return 0;
}
