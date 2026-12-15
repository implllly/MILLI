// Observe the physical history in fixture coordinates. Pre-integration frames and contact loads at every step.
#include "elastic.hpp"
#define _Thread_local thread_local
#include "../metrology/acone.h"
#undef mj_step
using namespace harness;
namespace {
constexpr int W=128;
enum {CORD=1,BOOT=2,BOARD=4,GUARD=8,FEED=16,SADDLE=32,LIP0=64,LIP1=128,LEFT=256,RIGHT=512,
    SHOE0=1024,SHOE1=2048,HOOK0=4096,HOOK1=8192,BED=16384};
struct V {
    double x,y,z;
    V operator-(const V&b)const{return{x-b.x,y-b.y,z-b.z};}
    V operator+(const V&b)const{return{x+b.x,y+b.y,z+b.z};}
    V operator*(double a)const{return{x*a,y*a,z*a};}
    void save(double*p)const{p[0]=x;p[1]=y;p[2]=z;}
    double sq()const{return x*x+y*y+z*z;}
};
V vec(const double*p){return{p[0],p[1],p[2]};}
V axis(const double*p){return{p[0],p[3],p[6]};}
V local(const double*m,V a){
    return{m[0]*a.x+m[3]*a.y+m[6]*a.z,m[1]*a.x+m[4]*a.y+m[7]*a.z,m[2]*a.x+m[5]*a.y+m[8]*a.z};
}
void peak(double*row,int off,double val,int a,int b){
    if(val>row[off]){row[off]=val;row[off+1]=a;row[off+2]=b;}
}
int loads(const mjModel*m,const mjData*d,const int32_t*tag,double*r){
    for(int i=0;i<d->ncon;i++){
        const mjContact&c=d->contact[i];int a=c.geom[0],b=c.geom[1],sign=1;
        if(a<0||b<0)return 11;
        int p=m->geom_contype[a],q=m->geom_contype[b];
        if(p>q){std::swap(p,q);std::swap(a,b);sign=-1;}
        double f[6]={};
        if(c.efc_address>=0)mj_contactForce(m,d,i,f);
        const double*B=c.frame;
        double fn=f[0],Fz=-sign*(fn*B[2]+f[1]*B[5]+f[2]*B[8]); // vertical force on a
        if(!(std::isfinite(fn)&&std::isfinite(Fz)&&fn>-.0000001))return 12;
        peak(r,104,-c.dist,a,b);peak(r,107,fn,a,b);
        if(p==CORD){
            if(q==LIP0||q==LIP1||q==SADDLE){
                int j=tag[b];
                if(j<0||j>=3)return 13;
                double*gate=r+36+j*12;
                if(q==SADDLE){
                    gate[9]+=fn;gate[11]+=Fz;
                }else{
                    gate[7+(q==LIP1)]+=fn;
                    gate[10]+=Fz;
                    r[120+2*j+(q==LIP1)]+=Fz;
                    if(tag[a]>=0)r[117+j]+=fn*(tag[a]+.5);
                }
                continue;
            }
            if(q==HOOK0||q==HOOK1){
                r[91+(q==HOOK1)]+=fn;r[113+(q==HOOK1)]+=Fz;
                r[116]+=(tag[a]+.5)*fn;
                continue;
            }
            if(q==FEED){r[93]+=fn;continue;}
            if(q==BOARD){r[96]+=fn;continue;}
            if(q==GUARD){r[97]+=fn;if(tag[b]==5)r[127]+=fn;continue;}
            if(q==CORD){r[98]+=fn;continue;}
            if(q==BOOT){r[99]+=fn;continue;}
        }
        if(p==BOOT){
            if(q==SHOE0||q==SHOE1){r[89+(q==SHOE1)]+=fn;r[115]+=Fz;continue;}
            if(q==FEED){r[94]+=fn;continue;}
            if(q==BED){r[95]+=fn;continue;}
        }
        r[100]+=fn;peak(r,101,fn,a,b);
    }
    r[110]=d->ncon;
    if(d->nisland>mjNISLAND)return 14;
    for(int j=0;j<d->nisland;j++)r[111]=std::max(r[111],double(d->solver_niter[j]));
    r[126]=d->nisland;
    return 0;
}
void section(double*r,V u,V t,int i,double h,double plane,bool gate){
    double a=(plane-u.x);
    if(std::abs(t.x)<1.e-12)return;
    double f=a/(h*t.x);
    if(f<0.||f>=1.)return;
    V pt=u+t*(f*h);
    r[0]=(i+f)*h;r[1]=pt.y;r[2]=pt.z;
    if(gate){t.save(r+3);r[6]+=1.;}
    else{r[3]=t.x;r[4]+=1.;}
}
void frame(const mjModel*m,const mjData*d,const int32_t*id,const double*g,const Properties&p,double*r){
    const double*M=d->xmat+9*id[1];
    V base=vec(d->xpos+3*id[1]);
    auto loc=[M,base](const double*x){return local(M,vec(x)-base);};
    int plug=id[3];
    loc(d->xpos+plug*3).save(r+7);
    local(M,axis(d->xmat+9*plug)).save(r+10);
    r[13]=d->xmat[9*plug+8];
    double vel[6];
    mj_objectVelocity(m,d,mjOBJ_BODY,plug,vel,0);
    r[14]=std::sqrt(vec(vel+3).sq());r[15]=std::sqrt(vec(vel).sq());
    for(int j=0;j<2;j++){
        V a=loc(d->site_xpos+3*id[4+2*j]),b=loc(d->site_xpos+3*id[5+2*j]);
        ((a+b)*.5).save(r+16+3*j);
        r[22+j]=std::sqrt((a-b).sq());
    }
    r[87]=1.;r[88]=1.;
    for(int i=0;i<id[0];i++){
        int b=id[2]+i;
        V v=loc(d->xpos+3*b),t=local(M,axis(d->xmat+9*b));
        for(int j=0;j<3;j++)section(r+36+12*j,v,t,i,p.length,g[j],true);
        section(r+72,v,t,i,p.length,g[3],false);section(r+77,v,t,i,p.length,g[4],false);
        section(r+82,v,t,i,p.length,r[19],false);
        r[87]=std::min(r[87],t.x);r[88]=std::min(r[88],std::min(v.z,v.z+t.z*p.length));
        mj_objectVelocity(m,d,mjOBJ_BODY,b,vel,0);
        r[112]=std::max(r[112],vec(vel+3).sq());
    }
}
}
extern "C" int run_wire(mjModel*m,mjData*d,const int32_t*id,const int32_t*tag,const double*par,const double*g,
                         int count,int width,double*data,double*meter){
    if(count<1||width!=W||mj_version()!=mjVERSION_HEADER||m->nu!=16||m->neq||m->ntendon)return 1;
    int n=id[0];if(!structure(m,n,22,22,22))return 2;
    ac_log=meter;Properties p=properties(par);
    for(int i=0;i<count;i++){
        double*r=data+i*W;std::memset(r,0,W*sizeof(double));
        r[0]=d->time;
        Strain u;
        if(!material(n,p,d->qpos+22,d->qvel+22,d->qfrc_applied+22,u))return 3;
        r[1]=u.ub;r[2]=u.ut;r[3]=2.*std::sqrt(u.angle_sin_half2)/p.length;r[4]=2.*std::sqrt(u.twist_sin_half2)/p.length;
        r[5]=std::sqrt(u.spin_squared);r[6]=u.angle_index;
        for(int j=0;j<6;j++){r[24+j]=d->qpos[16+j];r[30+j]=d->qvel[16+j];}
        int a=ac_step(m,d);
        std::memset(d->qfrc_applied+22,0,3*n*sizeof(double));
        if(a)return a;
        if(!(d->time>r[0]))return 4;
        frame(m,d,id,g,p,r);
        int b=loads(m,d,tag,r);if(b)return b;
    }
    ac_log=nullptr;
    return 0;
}
