// All contact data are measured at the state just before integration on every physics step.
// The observer does not set controls, joint values, poses, forces or constraint flags.
#include <mujoco/mujoco.h>
#include <stdint.h>
#include <math.h>
#include <string.h>
enum {BASE=1,PCB=2,KEY=4,SPRING=8,CARD=16,PAD=32,IC=64,CAM=128,PIN=256,JAW=512,TIP=1024,NEAR=2048,OTHER=4096};
enum {SHEET=CARD|PAD|IC, WIDTH=112};
static void peak(double *r,double x){if(*r<x)*r=x;}
static void remember(double *r,double v,int a,int b){if(v>*r){*r=v;r[1]=a;r[2]=b;}}
int collect(const mjModel *m,mjData *d,const int32_t *code,const int32_t *pos,int n,int w,double *out){
    if(mjVERSION_HEADER!=mj_version()||sizeof(mjtNum)!=8||w!=WIDTH||n<1||m->neq)return 1;
    int card=pos[0],cam=pos[1],shoe=pos[2];
    if(card<0||card+7>m->nq||cam<0||cam>=m->nq||shoe<0||shoe>=m->nq)return 2;
    for(int k=0;k<n;k++){
        double *r=out+k*w;
        memset(r,0,sizeof(double)*WIDTH);
        r[0]=d->time;
        memcpy(r+1,d->qpos+card,7*sizeof(double));
        r[8]=d->qpos[cam];r[9]=d->qpos[shoe];
        for(int i=0;i<67;i++){
           int j=pos[3+i];
           if(j>=m->nq)return 3;
           if(j>=0){peak(r+103,d->qpos[j]);peak(r+104,-d->qpos[j]);}
        }
        mj_step(m,d);
        for(int j=0;j<d->ncon;j++){
            const mjContact *c=&d->contact[j];
            int g=c->geom[0],h=c->geom[1];
            if(g<0||h<0)return 4;
            int a=m->geom_contype[g],b=m->geom_contype[h];
            if(a>b){int tmp=g;g=h;h=tmp;tmp=a;a=b;b=tmp;}
            int left=code[g],right=code[h];
            double f[6]={0.};
            if(c->efc_address>=0)mj_contactForce(m,d,j,f);
            double u=f[0];
            if(!isfinite(u))return 5;
            remember(r+25,-1.e6*c->dist,g,h);
            int bad=0;
            if(b==JAW){
                if(a==CARD && left==91 && right>=81 && right<=84)r[10+right-81]+=u;
                else bad=1;
            }
            if(b==PIN&&(a&SHEET)){
                if(right==92)r[14]+=u;
                else r[15]+=u;
            }
            if(b==CAM&&(a&SHEET)){
                if(right==93)r[16]+=u;
                else{r[31]+=u;bad=1;}
            }
            if(b==TIP){
                if(a==CAM && left==94 && right==95)r[17]+=u;
                else bad=1;
            }
            if(a==KEY&&(b&SHEET))r[18]+=u;
            if(a==BASE&&(b&SHEET))r[19]+=u;
            if(a==SPRING&&(b&SHEET)){
                if(left<1||left>67)return 6;
                if(b==PAD){
                    if(left==right)r[36+left-1]+=u;
                    else r[20]+=u;
                }else r[21]+=u;
                peak(r+28,-c->dist*1.e6);
                if(b==IC)bad=1;
            }
            if(a==PCB&&(b&SHEET)){
                if(left==96)r[34]+=u;
                else bad=1;
            }
            if(b>=NEAR||a>=NEAR)bad=1;
            if(b==IC&&(a==KEY||a==BASE||a==SPRING))bad=1;
            if(bad)remember(r+22,u,g,h);
            if(a==BASE||a==KEY)peak(r+35,-1.e6*c->dist);
        }
        for(int j=0;j<m->nv;j++)if(d->qfrc_applied[j]!=0.)return 7;
        for(int j=0;j<m->nbody*6;j++)if(d->xfrc_applied[j]!=0.)return 8;
        for(int j=0;j<d->nisland;j++)peak(r+29,d->solver_niter[j]);
        r[30]=d->ncon;
        for(int j=0;j<m->nu;j++){
             peak(r+105,fabs(d->actuator_force[j]));
             if(m->actuator_forcelimited[j]){
                 int sign=d->actuator_force[j]>=0.;
                 double cap=m->actuator_forcerange[2*j+sign];
                 if(cap!=0.)peak(r+106,d->actuator_force[j]/cap);
             }
        }
    }
    return 0;
}
