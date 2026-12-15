/* Per-integrator-step observer. Never alters contacts, forces or state. All vectors SI.
 * xmat, xpos, gap and contact forces have matching pre-integration timestamps.
 * The AC-One limit meter checks post-step velocity and position. */
#include "../metrology/acone.h"
#undef mj_step
#include <string.h>
enum {LENS=1,TUBE=2,SEAT=4,INNER=8,CORE=16,TOOTH=32,BENCH=64,NEST=128,CADDY=256,
      LEFT=512,RIGHT=1024,SHOE0=2048,SHOE1=4096,DRIVE0=8192,DRIVE1=16384};
#define RIM (CORE|TOOTH)
#define GRIP (SHOE0|SHOE1)
#define DRIVE (DRIVE0|DRIVE1)
#define HUB (TUBE|SEAT|INNER)
#define BOTH (LEFT|RIGHT)
static double norm3(const double *x){return sqrt(x[0]*x[0]+x[1]*x[1]+x[2]*x[2]);}
static void map(double *y,const double*c,const double*R,const double*p){
    double tmp[3];mju_sub3(tmp,p,c);mju_mulMatTVec3(y,R,tmp);
}
static void zdir(double *z,const double*R,const double*A){
    double a[3]={A[2],A[5],A[8]};mju_mulMatTVec3(z,R,a);
}
static double azimuth(const double*R,const double*A){
    double a[3]={A[0],A[3],A[6]},y[3];mju_mulMatTVec3(y,R,a);
    return atan2(y[1],y[0]);
}
static void centre(double *q,const double*C,const double*R,const double*a,const double*b){
    double v[3];mju_add3(v,a,b);mju_scl3(v,v,.5);map(q,C,R,v);
}
static void addforce(double*row,int at,double N,double f){row[at]+=N;row[at+1]+=f;}
static double torque(const double*P,const double*O,const double*f){
    return (P[0]-O[0])*f[1]-(P[1]-O[1])*f[0];
}
static double sector(const double*p,const double*C,const double*R){
    double z[3];map(z,C,R,p);int bin=(int)floor(atan2(z[1],z[0])*(12./mjPI)+24.);
    return (double)(1u<<(bin%24));
}
static void join(double*v,double flag){*v=(double)((uint32_t)*v|(uint32_t)flag);}
static void measure(const mjModel*m,const mjData*d,const int32_t*a,const double*initial,double*z){
    const double *C=d->xpos+3*a[0],*R=d->xmat+9*a[0];
    const double *G=d->xpos+3*a[1],*B=d->xpos+3*a[2];
    const double *L=d->xmat+9*a[1],*O=d->xmat+9*a[2];
    memset(z,0,96*sizeof(double));
    z[0]=d->time-m->opt.timestep;z[1]=d->ncon;z[3]=d->nisland;
    for(int i=0;i<d->nisland&&i<mjNISLAND;i++)z[2]=fmax(z[2],d->solver_niter[i]);
    map(z+4,C,R,G);zdir(z+7,R,L);map(z+10,C,R,B);zdir(z+13,R,O);
    z[16]=azimuth(R,L);z[17]=azimuth(R,O);
    centre(z+18,C,R,d->xpos+3*a[3],d->xpos+3*a[4]);
    centre(z+21,C,R,d->xpos+3*a[5],d->xpos+3*a[6]);
    z[24]=azimuth(R,d->xmat+9*a[5]);z[25]=initial[6]+initial[7];z[26]=initial[14]+initial[15];
    z[27]=norm3(d->qvel+16);z[28]=norm3(d->qvel+19);z[29]=norm3(d->qvel+22);z[30]=norm3(d->qvel+25);
    z[31]=initial[6]-initial[7];z[32]=initial[14]-initial[15];
    z[33]=G[2];z[34]=B[2];z[35]=d->ncon?1.:0.;
    z[36]=d->qvel[18];z[37]=d->qvel[24];z[38]=d->qvel[21];z[39]=d->qvel[27];
    // Minimum radial distance to the lens axis for each category of actual touch.
    z[74]=z[75]=z[76]=z[77]=z[78]=.1;
    for(int j=0;j<d->ncon;j++){
        const mjContact*q=d->contact+j;
        int g=q->geom[0],h=q->geom[1];
        if(g<0||h<0)continue;
        int i=m->geom_contype[g],k=m->geom_contype[h],pair=i|k;
        double w[6],f[3];mj_contactForce(m,d,j,w);mju_mulMatTVec3(f,q->frame,w);
        double N=w[0];z[80]=fmax(z[80],-q->dist);z[81]=fmax(z[81],N);
        if(pair&LENS){
            // Contact position is the midpoint of witnesses. Include half penetration.
            double sign=(k==LENS)?1.:-1.;double V=f[2]*sign;
            double y[3];map(y,G,L,q->pos);
            double r=hypot(y[0],y[1])-.5*fabs(q->dist);
            int t=(pair&GRIP)?74:(pair&NEST)?75:(pair&SEAT)?76:(pair&RIM)?77:78;
            if(N>1.e-8||q->dist<=0.)z[t]=fmin(z[t],r);
            z[79]=fmax(z[79],-q->dist);
            z[82]+=V;z[83]=fmax(z[83],N);
            if(pair&GRIP){addforce(z,pair&SHOE0?40:42,N,V);continue;}
            if(pair&NEST){addforce(z,44,N,V);continue;}
            if(pair&SEAT){
                int id=(i==SEAT?g:h)-a[7];
                if(id>=0&&id<3){z[46+id]+=V;z[49]+=N;continue;}
            }
            if(pair&RIM){
                addforce(z,50,N,V);z[52]+=torque(q->pos,G,f)*sign;
                if(N>1.e-7)join(z+53,sector(q->pos,G,R));
                continue;
            }
            if(pair&(TUBE|INNER)){addforce(z,54,N,V);continue;}
        }else if(pair&RIM){
            double sign=(k&RIM)?1.:-1.,V=f[2]*sign,T=torque(q->pos,B,f)*sign;
            z[84]+=V;z[85]=fmax(z[85],N);
            if(pair&DRIVE){addforce(z,pair&DRIVE0?56:58,N,V);z[60]+=T;continue;}
            if(pair&CADDY){addforce(z,61,N,V);continue;}
            if((pair&TOOTH)&&(pair&INNER)){
                addforce(z,63,N,V);z[65]+=T;
                if(N>1.e-7){
                    join(z+66,sector(q->pos,B,R));
                    if(V>0.)z[67]+=V;else z[68]-=V;
                    z[69]+=1.;
                }
                z[86]=fmax(z[86],-q->dist);
                continue;
            }
            if(pair&HUB){addforce(z,70,N,V);z[72]+=T;continue;}
        }
        z[73]+=N;z[87]=fmax(z[87],-q->dist);
        if(pair&LENS)z[88]+=N;
        if(pair&RIM)z[89]+=N;
        if(N>z[90]){z[90]=N;z[91]=pair;z[92]=g;z[93]=h;}
    }
    z[94]=d->warning[mjWARN_BADQVEL].number+d->warning[mjWARN_BADQPOS].number+d->warning[mjWARN_BADQACC].number;
    z[95]=d->warning[mjWARN_CONTACTFULL].number+d->warning[mjWARN_CNSTRFULL].number;
}
int evaluate(const mjModel*m,mjData*d,const int32_t*ids,int ticks,int width,double*z,double*rates){
    if(m->nq!=30||m->nv!=28||m->nu!=16||m->neq||width!=96||ticks<1||ac_log)return 200;
    ac_log=rates;int stat=0;
    for(int i=0;i<ticks;i++){
        double q[16];memcpy(q,d->qpos,sizeof(q));
        stat=ac_step(m,d);
        if(stat)break;
        measure(m,d,ids,q,z+width*i);
    }
    ac_log=NULL;return stat;
}
