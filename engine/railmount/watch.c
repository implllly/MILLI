// Post-step contact impulses are evaluated at the state saved immediately before mj_step.
#include <mujoco/mujoco.h>
#include <math.h>
#include <stdint.h>
#include <string.h>
enum {RAIL=1,BASE=2,HOOK=4,FOOT=8,PLATE=16,RACK=32,NEIGH=64,TOP=128,CAP=256,PAD=512,ARM=1024,IDLE=2048,OTHER=4096};
enum {UNIT=BASE|HOOK|FOOT|TOP|CAP,WIDTH=48};
static void peak(double *p,double v){if(v>*p)*p=v;}
static void hold(double *p,double v,int a,int b){if(v>*p){*p=v;p[1]=a;p[2]=b;}}
int collect(const mjModel *m,mjData *d,const int32_t *code,const int32_t *pos,int n,int w,double *out){
    if(mjVERSION_HEADER!=mj_version()||sizeof(mjtNum)!=8||w!=WIDTH||n<1||m->neq)return 1;
    int q=pos[0],bend=pos[1];
    if(q<0||q+7>m->nq||bend<0||bend>=m->nq)return 2;
    for(int j=2;j<6;j++)if(pos[j]<0||pos[j]>=m->ngeom)return 9;
    for(int k=0;k<n;k++){
        double *r=out+k*w;
        memset(r,0,sizeof(double)*WIDTH);
        r[0]=d->time;memcpy(r+1,d->qpos+q,7*sizeof(double));r[8]=d->qpos[bend];
        mj_step(m,d);
        // Vertical clearance of the actual four pad underedges, including roll.
        for(int j=0;j<4;j++){
            int g=pos[j+2];
            const mjtNum *T=d->geom_xmat+9*g+6;
            const mjtNum *h=m->geom_size+3*g;
            r[44+j]=d->geom_xpos[3*g+2]-fabs(T[0])*h[0]-fabs(T[1])*h[1]-fabs(T[2])*h[2];
        }
        for(int j=0;j<d->ncon;j++){
            const mjContact *c=d->contact+j;
            int g=c->geom[0],h=c->geom[1];
            if(g<0||h<0)return 4;
            int a=m->geom_contype[g],b=m->geom_contype[h],sgn=1;
            if(a>b){int t=g;g=h;h=t;t=a;a=b;b=t;sgn=-1;}
            int l=code[g],u=code[h];
            double f[6]={0.};
            if(c->efc_address>=0)mj_contactForce(m,d,j,f);
            double fn=f[0];
            const mjtNum *T=c->frame;
            // Fz applied to h by g. Positive is world up, including tangential components.
            double z=sgn*(T[2]*f[0]+T[5]*f[1]+T[8]*f[2]);
            if(!isfinite(fn)||!isfinite(z))return 5;
            hold(r+25,-c->dist*1.e6,g,h);
            int bad=0;
            if(a==RAIL&&(b&UNIT)){
                if(l==1&&u==3){r[14]+=fn;r[18]+=z;}
                else if(l==2&&u==3){r[15]+=fn;r[19]+=z;}
                else if(l==1&&u==4){r[16]+=fn;r[20]+=z;}
                else if(l==2&&u==5){r[17]+=fn;r[21]+=z;}
                else if((l==1&&b==HOOK)||(l==2&&b==FOOT)){r[32]+=fn;r[33]+=z;}
                else bad=1;
                peak(r+30,-c->dist*1.e6);r[37]+=fn;r[38]+=z;
                if(l==1)r[39]+=fn;
                if(l==2)r[40]+=fn;
            }
            if(b==PAD){
                if(a==BASE&&l==6&&u>=10&&u<14){r[u]+=fn;r[9]-=z;}
                else bad=1;
            }
            if(a==BASE&&b==RACK&&(u==8||u==9)&&l==3)r[34+u-8]+=fn;
            else if(((a&UNIT)&&(b&(RACK|PLATE|NEIGH)))||((b&UNIT)&&(a&(RACK|PLATE|NEIGH))))bad=1;
            if(b>=ARM||a>=ARM)bad=1;
            if(b==TOP||a==TOP||b==CAP||a==CAP)r[36]+=fn;
            if(a==NEIGH||b==NEIGH)r[41]+=fn;
            if(a==RACK||b==RACK)r[42]+=fn;
            if(bad)hold(r+22,fn,g,h);
        }
        for(int j=0;j<m->nv;j++)if(d->qfrc_applied[j]!=0.)return 7;
        for(int j=0;j<m->nbody*6;j++)if(d->xfrc_applied[j]!=0.)return 8;
        for(int j=0;j<d->nisland;j++)peak(r+29,d->solver_niter[j]);
        r[28]=d->ncon;
        for(int j=0;j<m->nu;j++){
             peak(r+31,fabs(d->actuator_force[j]));
             if(m->actuator_forcelimited[j]){
                 int sign=d->actuator_force[j]>=0.;
                 if(fabs(d->actuator_force[j]-m->actuator_forcerange[2*j+sign])<1.e-10)r[43]+=1.;
             }
        }
    }
    return 0;
}
