// Passive microscope audit. All contact locations and forces use the left endpoint of the MuJoCo integration step.
#include <cmath>
#include <algorithm>
#include <cstring>
#include <mujoco/mujoco.h>
#define _Thread_local thread_local
#include "../metrology/acone.h"
#undef mj_step
namespace {
constexpr int W=160;
enum {GLASS=1,RACK=2,BOARD=4,RAIL=8,PAD=16,STOP=32,HOOK=64,LEVER=128,BUTTON=256,
    LEFT=512,RIGHT=1024,JAW0=2048,JAW1=4096,PEN0=8192,PEN1=16384};
constexpr int JAW=JAW0|JAW1,PEN=PEN0|PEN1,ARMS=LEFT|RIGHT;
struct V{
    double x,y,z;
    V operator-(const V&b)const{return{x-b.x,y-b.y,z-b.z};}
    V operator+(const V&b)const{return{x+b.x,y+b.y,z+b.z};}
    V operator*(double a)const{return{x*a,y*a,z*a};}
    void save(double*p)const{p[0]=x;p[1]=y;p[2]=z;}
    double norm()const{return std::sqrt(x*x+y*y+z*z);}
};
V vec(const double*p){return{p[0],p[1],p[2]};}
V axis(const double*p){return{p[0],p[3],p[6]};}
V local(const double*m,V a){
    return{m[0]*a.x+m[3]*a.y+m[6]*a.z,m[1]*a.x+m[4]*a.y+m[7]*a.z,m[2]*a.x+m[5]*a.y+m[8]*a.z};
}
void peak(double*r,int j,double v,int a,int b){
    if(v>r[j]){r[j]=v;r[j+1]=a;r[j+2]=b;}
}
int capture(const mjModel*m,const mjData*d,const int32_t*id,const int32_t*tag,double*r){
    int n=id[0];const double*M=d->xmat+9*id[1];V base=vec(d->xpos+3*id[1]);
    auto loc=[M,base](const double*x){return local(M,vec(x)-base);};
    for(int j=0;j<2;j++){
        V a=loc(d->site_xpos+3*id[3+2*j]),b=loc(d->site_xpos+3*id[4+2*j]);
        ((a+b)*.5).save(r+3+3*j);
        r[9+j]=(a-b).norm();
    }
    loc(d->geom_xpos+3*id[7]).save(r+26);
    for(int j=0;j<n;j++){
        int g=id[2]+j;
        double*a=r+(j+1)*32;
        loc(d->xpos+3*g).save(a);local(M,axis(d->xmat+9*g)).save(a+3);local(M,axis(d->xmat+9*g+2)).save(a+6);
        double v[6];mj_objectVelocity(m,d,mjOBJ_BODY,g,v,0);a[9]=vec(v+3).norm();a[10]=vec(v).norm();
    }
    for(int i=0;i<d->ncon;i++){
        const mjContact&c=d->contact[i];int a=c.geom[0],b=c.geom[1],sign=1;
        if(a<0||b<0)return 11;
        int p=m->geom_contype[a],q=m->geom_contype[b];
        if(p>q){std::swap(p,q);std::swap(a,b);sign=-1;}
        double f[6]={};
        if(c.efc_address>=0)mj_contactForce(m,d,i,f);
        const double*B=c.frame;
        double fn=f[0],Fz=-sign*(fn*B[2]+f[1]*B[5]+f[2]*B[8]);
        if(!(std::isfinite(fn)&&std::isfinite(Fz)&&fn>-.0000001))return 12;
        peak(r,16,-c.dist,a,b);peak(r,19,fn,a,b);
        if(p==GLASS){
            int j=tag[a],g=m->geom_bodyid[a];if(j<0||j>=n||g!=id[2]+j)return 14;
            double*z=r+(j+1)*32;
            V pos=local(d->xmat+9*g,vec(c.pos)-vec(d->xpos+3*g));
            if(q&JAW){
                z[11+(q==JAW1)]+=fn;z[24]+=Fz;
                double edge=m->geom_size[a*3+1]-std::abs(pos.y);
                bool label=pos.x>.018&&pos.x<m->geom_size[3*a]+.00002&&edge<(tag[b]==2?.00060:.00016);
                if(!label||!tag[b])z[25]+=fn;
                if(tag[b]==2)r[30]+=fn;
                // Intentional lateral indexing is allowed on the cut edge, never on either optical face.
                if(!tag[b]||(!label&&edge>.000061))r[31]+=fn;
                z[31]=std::max(z[31],std::abs(pos.z));
            }
            if(q==RACK){z[13]+=fn;z[22]+=tag[b]*fn;}
            if(q==PAD){
                if(tag[b]<0||tag[b]>3)return 15;
                z[14]+=Fz;z[26+tag[b]]+=Fz;
            }
            if(q==RAIL)z[15+tag[b]]+=fn;
            if(q==STOP)z[17]+=fn;
            if(q==HOOK)z[18]+=fn;
            if(q&(LEVER|BUTTON|ARMS|PEN))z[19]+=fn;
            if(q==GLASS){z[20]+=fn;r[32+32*tag[b]+20]+=fn;}
            if(q==BOARD)z[23]+=fn;
            if(std::abs(pos.x)<.017&&std::abs(pos.y)<.010)z[21]+=fn;
            if((q&JAW)&&pos.x<.018)z[30]+=fn;
        }
        if(q&PEN){
            if(p==BUTTON&&b==id[7])r[11]+=fn;
            else r[13]+=fn;
        }
        if((q&JAW)&&p!=GLASS)r[12]+=fn;
        if((q&ARMS)||(p&ARMS))r[14]+=fn;
        if((p&(JAW|PEN))&&(q&(JAW|PEN)))r[15]+=fn;
        if((q&JAW)&&p==GLASS)r[24+(q==JAW1)]+=fn;
        if(q==GLASS&&p==GLASS){
            V pos=local(d->xmat+9*m->geom_bodyid[b],vec(c.pos)-vec(d->xpos+3*m->geom_bodyid[b]));
            if(std::abs(pos.x)<.017&&std::abs(pos.y)<.010)r[32+32*tag[b]+21]+=fn;
        }
    }
    r[23]=d->ncon;
    for(int j=0;j<d->nisland;j++)r[22]=std::max(r[22],double(d->solver_niter[j]));
    r[29]=d->nisland;
    return 0;
}
}
extern "C" int run_stage(mjModel*m,mjData*d,const int32_t*id,const int32_t*tag,
                        int count,int width,double*data,double*meter){
    if(count<1||width!=W||mj_version()!=mjVERSION_HEADER||m->nu!=16||m->neq||m->ntendon)return 1;
    int n=id[0];if(n<3||n>4||m->nq!=17+n*7||m->nv!=17+n*6)return 2;
    ac_log=meter;
    for(int i=0;i<count;i++){
        double*r=data+i*W;std::memset(r,0,W*sizeof(double));
        r[0]=d->time;r[1]=d->qpos[16];r[2]=d->qvel[16];
        int t=ac_step(m,d);if(t)return t;
        if(!(d->time>r[0]))return 3;
        t=capture(m,d,id,tag,r);if(t)return t;
    }
    ac_log=nullptr;return 0;
}
