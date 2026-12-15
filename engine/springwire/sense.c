// Passive contact observer. Coordinate sample is pre-step. Forces use the same mj_step call.
#include <mujoco/mujoco.h>
#include <math.h>
#include <stdint.h>
#include <string.h>
enum {SHELL=1,BUS=2,LEAF=4,KEY=8,GUIDE=16,FLOOR=32,WALL=64,CRIMP=128,BOOT=256,GRIP=512,LINE=1024,
    PAD=2048,PROBE=4096,ARM=8192,IDLE=16384,NEAR=32768,PART=CRIMP|BOOT|GRIP|LINE,HAND=PAD|PROBE|ARM|IDLE,WIDTH=84};
static void peak(double *p,double x){if(x>*p)*p=x;}
static void tag(double *p,double x,int g,int h){if(x>*p){p[0]=x;p[1]=(double)g;p[2]=(double)h;}}
int collect(const mjModel *m,mjData *d,const int32_t *code,const int32_t *addr,int n,int width,double *out){
    if(mjVERSION_HEADER!=mj_version()||sizeof(mjtNum)!=8||width!=WIDTH||n<1||m->neq)return 1;
    if(addr[0]<0||addr[0]+7>m->nq)return 2;
    for(int i=1;i<=6;i++)if(addr[i]>=m->nq||addr[i]<-1)return 3;
    for(int i=7;i<11;i++)if(addr[i]<0||addr[i]>=m->nsite)return 4;
    if(addr[11]<0||addr[11]+44>m->nq)return 5;
    for(int s=0;s<n;s++){
        double *r=out+s*width;
        memset(r,0,sizeof(double)*WIDTH);
        r[0]=d->time;
        memcpy(r+1,d->qpos+addr[0],7*sizeof(double));
        for(int j=1;j<=6;j++)if(addr[j]>=0)r[7+j]=d->qpos[addr[j]];
        double u=0.;
        for(int i=0;i<11;i++){
            const double *q=d->qpos+addr[11]+4*i;
            peak(&u,q[1]*q[1]+q[2]*q[2]+q[3]*q[3]);
        }
        r[65]=u;
        mj_step(m,d);
        const double *a=d->site_xpos+3*addr[7],*b=d->site_xpos+3*addr[8];
        for(int j=0;j<3;j++){
            r[50+j]=.5*(a[j]+b[j]);r[53+j]=d->site_xpos[3*addr[9]+j];r[56+j]=d->site_xpos[3*addr[10]+j];
        }
        r[59]=mju_dist3(a,b);
        for(int j=0;j<d->ncon;j++){
            const mjContact *c=d->contact+j;int g=c->geom[0],h=c->geom[1];
            if(g<0||h<0)return 6;
            int p=m->geom_contype[g],q=m->geom_contype[h],sgn=1;
            if(p>q){int f=p;p=q;q=f;f=g;g=h;h=f;sgn=-1;}
            double v[6]={0.};if(c->efc_address>=0)mj_contactForce(m,d,j,v);
            const double *F=c->frame;
            double z=sgn*(v[0]*F[2]+v[1]*F[5]+v[2]*F[8]); // vertical force on h
            double normal=v[0];
            if(!isfinite(z)||!isfinite(normal))return 7;
            tag(r+43,-c->dist*1.e6,g,h);
            int lo=code[g]%100,hi=code[h]%100;
            int side=code[g]/100;int bad=0;
            if(q==PAD&&p==GRIP&&hi>=20&&hi<28){
                r[14+(hi-20)/2]+=normal;
                r[66+hi-20]+=normal;
                r[18]-=z;
            }else if(q==PROBE&&p==KEY&&lo==3&&hi==9){
                r[19+side]+=normal;r[74+side]+=z;
            }else if(p==LEAF&&q==KEY){
                if(lo==1&&hi==2)r[77+side]+=normal;
                else bad=1;
            }else if(q&HAND){
                bad=1;
            }else if(p==WALL&&(q&PART)){
                r[34]+=normal;r[35]+=z;
                if(q==LINE||q==GRIP)bad=1;
            }else if(p==FLOOR&&q==LINE){
                r[36]+=normal;
            }else if(p==LINE&&q==LINE){
                r[37]+=normal;
            }else if((p&(BUS|LEAF|KEY|GUIDE|SHELL))&&(q&PART)){
                if(q==CRIMP&&(p==LEAF||(p==BUS&&lo==4))){
                    int id=2*side+(p==LEAF);
                    r[22+id]+=normal;
                    if(side==0)r[28+(p==LEAF)]+=z;
                    peak(r+62,-c->dist*1.e6);
                }else if(p==GUIDE&&(q==CRIMP||q==BOOT)){
                    r[30+(q==BOOT)]+=normal;r[32]+=z;
                    r[80+side]+=normal;
                    peak(r+63,-c->dist*1.e6);
                }else{
                    if(q==BOOT&&(p==LEAF||p==BUS))r[33]+=normal;
                    bad=1;
                }
            }else bad=1;
            if(bad)tag(r+40,normal,g,h);
            if(q==LINE||p==LINE)peak(r+38,normal);
            if((q==GRIP||q==BOOT||q==CRIMP)&&p!=WALL)r[39]+=z;
            if(q==PAD)peak(r+64,-c->dist*1.e6);
            if(q==PROBE||p==PROBE)peak(r+83,-c->dist*1.e6);
        }
        r[46]=d->ncon;r[47]=d->nefc;
        for(int j=0;j<d->nisland;j++)peak(r+48,d->solver_niter[j]);
        for(int j=0;j<m->nu;j++){
            if(m->actuator_forcelimited[j]){
                int t=d->actuator_force[j]>=0.;
                double cap=m->actuator_forcerange[2*j+t];
                peak(r+60+t,fabs(d->actuator_force[j]/cap));
                if(fabs(d->actuator_force[j]-cap)<1.e-9)r[49]+=1.;
            }
        }
    }
    return 0;
}
