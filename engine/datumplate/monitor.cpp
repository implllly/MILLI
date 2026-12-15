// Datum inspection bridge. Passive force and kinematics samples at the start of each integration interval.
#include <cmath>
#include <algorithm>
#include <cstring>
#include <mujoco/mujoco.h>
#define _Thread_local thread_local
#include "../metrology/acone.h"
#undef mj_step
namespace {
constexpr int W=80;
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
enum {PART=1,WALL1=2,WALL2=4,PRIMARY=8,SECONDARY=16,FOOT=32,CLAMP=64,BASE=128,TRAY=256,EDGE=512,
    SHOE0=1024,SHOE1=2048,PROBE=4096,BALL=8192,LEFT=16384,RIGHT=32768};
constexpr int CUT=PART|WALL1|WALL2,PINS=PRIMARY|SECONDARY,ARM=LEFT|RIGHT,GRIP=SHOE0|SHOE1;
int capture(const mjModel*m,const mjData*d,const int32_t*id,const int32_t*tag,double*r){
    const double*M=d->xmat+9*id[1];V base=vec(d->xpos+3*id[1]);
    auto loc=[M,base](const double*x){return local(M,vec(x)-base);};
    for(int j=0;j<2;j++){
        V a=loc(d->site_xpos+3*id[3+2*j]),b=loc(d->site_xpos+3*id[4+2*j]);
        if(!j)((a+b)*.5).save(r+3);
        r[9+j]=(a-b).norm();
    }
    V sx=local(M,axis(d->site_xmat+9*id[3]));r[11]=std::atan2(sx.y,sx.x);
    loc(d->site_xpos+3*id[7]).save(r+6);
    local(M,axis(d->site_xmat+9*id[7]+2)).save(r+67);
    int g=id[2];const double*R=d->xmat+9*g;
    loc(d->xpos+3*g).save(r+12);local(M,axis(R)).save(r+15);local(M,axis(R+2)).save(r+18);
    double v[6];mj_objectVelocity(m,d,mjOBJ_BODY,g,v,0);r[21]=vec(v+3).norm();r[22]=vec(v).norm();
    local(M,vec(v)).save(r+76);r[23]=std::atan2(r[16],r[15]);
    for(int i=0;i<d->ncon;i++){
        const mjContact&c=d->contact[i];int a=c.geom[0],b=c.geom[1],sign=1;
        if(a<0||b<0)return 11;
        int p=m->geom_contype[a],q=m->geom_contype[b];
        if(p>q){std::swap(p,q);std::swap(a,b);sign=-1;}
        double f[6]={};
        if(c.efc_address>=0)mj_contactForce(m,d,i,f);
        const double*B=c.frame;
        double fn=f[0];
        V F=local(M,(vec(B)*fn+vec(B+3)*f[1]+vec(B+6)*f[2])*(-sign));
        if(!(std::isfinite(fn)&&std::isfinite(F.z)&&fn>-.0000001))return 12;
        peak(r,52,-c.dist,a,b);peak(r,55,fn,a,b);
        if(p&CUT){
            if(m->geom_bodyid[a]!=g)return 14;
            V pos=local(R,vec(c.pos)-vec(d->xpos+3*g));
            if(q&GRIP){
                int j=(q==SHOE1);
                r[24+j]+=fn;r[26+j]+=F.z;
                if(!tag[b]||!tag[a])r[46]+=fn;
                // Relative speed at the actual contact. Both bodies have their own local COM.
                auto speed=[m,d,&c](int k){
                    double v[6];int u=m->geom_bodyid[k];
                    mj_objectVelocity(m,d,mjOBJ_BODY,u,v,0);
                    V a=vec(v),b=vec(c.pos)-vec(d->xipos+u*3);
                    return vec(v+3)+V{a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};
                };
                if(fn>.005)r[74+j]=std::max(r[74+j],(speed(a)-speed(b)).norm());
            }
            if(q==TRAY)r[28+tag[b]]+=F.z;
            if(q==FOOT)r[32+tag[b]]+=F.z;
            if(q==BALL){
                r[35]+=fn;r[62]+=F.z;pos.save(r+64);
                if(p!=PART||F.z>0.)r[47]+=fn;
            }
            if(q&PINS){
                int j=(q==SECONDARY);r[36+j]+=fn;r[38+j]+=F.z;
                r[40+j]=std::max(r[40+j],-c.dist);
                r[42+j]+=(fn>.00001);r[44+j]+=fn*pos.z;
                r[70+2*j]+=F.x;r[71+2*j]+=F.y;
                if(p!=(WALL1<<j))r[63]+=fn;
            }
            if(q==EDGE)r[49]+=fn;
            if(q&(CLAMP|BASE))r[50]+=fn;
            if(q&(PROBE|ARM))r[51]+=fn;
            if(!(q&GRIP))r[60]=std::max(r[60],-c.dist);
            r[61]+=F.z;r[79]+=fn;
        }else r[48]+=fn;
    }
    r[58]=d->ncon;
    for(int j=0;j<d->nisland;j++)r[59]=std::max(r[59],double(d->solver_niter[j]));
    return 0;
}
}
extern "C" int run_gauge(mjModel*m,mjData*d,const int32_t*id,const int32_t*tag,
                        int count,int width,double*data,double*meter){
    if(count<1||width!=W||mj_version()!=mjVERSION_HEADER||m->nu!=16||m->neq||m->ntendon)return 1;
    if(m->nq!=24||m->nv!=23)return 2;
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
