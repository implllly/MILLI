// An independent, all-tick observer. Reads solved contact forces; never modifies control or state.
#include <mujoco/mujoco.h>
#include <math.h>
#include <stdint.h>
#include <string.h>
enum {BASE=1,CAM=2,TIP=4,SHOE=8,STRIP=16,TOOL=32,FLEX=64,FINGER=128,NEAR=256};
enum {CAB=SHOE|STRIP|FLEX};
static void maximum(double *v,double x){if(x>*v)*v=x;}
static void top(double *v,double x,int g,int h){
   if(x>*v){*v=x;v[1]=g;v[2]=h;}
}
int witness(const mjModel *m,mjData *d,const int32_t *code,int n,double *out,int plug,int lid,int bend,int count,const double *axis) {
 if (mj_version()!=mjVERSION_HEADER||sizeof(mjtNum)!=8||m->neq||n<1||
     plug<0||plug+7>m->nq||lid<0||lid>=m->nq||bend<0||bend+count*2>m->nq)return -1;
 for(int t=0;t<n;++t){
    double *r=out+t*52;
    r[0]=d->time;
    for(int i=0;i<7;++i)r[1+i]=d->qpos[plug+i];
    r[8]=d->qpos[lid];
    for(int j=0;j<count;j++){maximum(r+9,fabs(d->qpos[bend+2*j]));maximum(r+10,fabs(d->qpos[bend+2*j+1]));}
    mj_step(m,d);
    for(int j=0;j<d->ncon;++j){
        const mjContact *c=&d->contact[j];
        int g=c->geom[0],h=c->geom[1];if(g<0||h<0)return -2;
        int a=m->geom_contype[g],b=m->geom_contype[h];
        double f[6]={0.};
        if(c->efc_address>=0)mj_contactForce(m,d,j,f);
        double fn=f[0];
        if(!isfinite(fn))return -3;
        top(r+11,-c->dist*1000000.,g,h);
        if(a>b){int x=a;a=b;b=x;x=g;g=h;h=x;}
        int left=code[g],right=code[h];
        if(a==TIP){
            if(b==STRIP){
                if(left<1||left>12||right<1||right>12)return -4;
                if(left==right)r[32+left-1]+=fn;
                else r[14]+=fn;
            }else if(b&CAB)r[15]+=fn;
        }
        if((a==TOOL||b==TOOL)&&a!=CAM)top(r+16,fn,g,h);
        if(a==CAM&&b==TOOL)r[19]+=fn;
        if(a==CAM&&b==SHOE)r[20]+=fn;
        if(a==BASE&&b==SHOE&&left==31)r[21]+=fn;
        if((a&CAB)&&b==FINGER){
            if(right==41||right==42)r[22+right-41]+=fn;
            else r[44]+=fn;
            double fx=0.;
            // Contact frame basis vectors are rows. The force acts on the SECOND geom.
            for(int k=0;k<3;k++)for(int i=0;i<3;i++)fx+=f[k]*c->frame[k*3+i]*axis[i];
            r[24]+=(c->geom[1]==g?fx:-fx);
            if(a!=SHOE)r[25]+=fn;
        }
        if((b==FINGER&&!(a&CAB))||a>=NEAR||b>=NEAR)top(r+26,fn,g,h);
        if(a==BASE&&b==SHOE&&left!=31)r[29]+=fn;
        if((a==CAM&&b==FLEX)||(a==FLEX&&b==FLEX)||(a==SHOE&&b==FLEX))r[30]+=fn;
        if(a==CAM&&b==STRIP)r[31]+=fn;
        if(a==BASE&&b==STRIP)r[45]+=fn;
        if(a==CAM&&b==SHOE&&(left!=32))r[46]+=fn;
        if(a==TIP&&b==STRIP)maximum(r+47,-1000000.*c->dist);
        if(a==BASE&&b==FLEX)r[48]+=fn;
        if(a==CAM&&b==TOOL){
          double fx=0.;
          for(int k=0;k<3;k++)for(int i=0;i<3;i++)fx+=f[k]*c->frame[k*3+i]*axis[i];
          r[49]+=(c->geom[1]==g?fx:-fx);
        }
    }
    for(int j=0;j<m->nv;j++)if(d->qfrc_applied[j]!=0.)return -5;
    for(int j=0;j<m->nbody*6;j++)if(d->xfrc_applied[j]!=0.)return -6;
    for(int j=0;j<d->nisland;++j)maximum(r+50,d->solver_niter[j]);
    r[51]=d->ncon;
 }
 return 0;
}
