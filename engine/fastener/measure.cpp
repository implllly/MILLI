// One passive witness for carry, half seating, key insertion, rotation, regrasp, removal and return.
// All M3 bodies remain unactuated. Mechanical forces are from the last mj_step at the pre-integration pose.
#include <mujoco/mujoco.h>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <cstdint>
namespace {
constexpr int W=64;
constexpr double tau=6.283185307179586476925286767;
enum Part{OTHER=0,BLADE,REST,FINGERA,FINGERB,RECESS,CAP,ROOT,TOOTH,FEMALE,WALL,LAND,SOURCE};
enum Pair{BAD=0,HOLDER,LEFT,RIGHT,HEX,FLOOR,THREAD,GUIDE,SEATING,CAP1,CAP2,SUPPLY};
int kind(int a,int b) {
    if(a>b)std::swap(a,b);
    if(a==BLADE && b>=REST && b<=CAP)return b-1;
    if(a>=FINGERA && a<=FINGERB && (b==RECESS||b==CAP))return a-FINGERA+CAP1;
    if(a==ROOT||a==TOOTH){
        if(b==FEMALE)return THREAD;
        if(b==WALL)return GUIDE;
    }
    if(a==CAP && b==LAND)return SEATING;
    if(b==SOURCE && a>=RECESS && a<=TOOTH)return SUPPLY;
    return BAD;
}
double norm2(double x,double y){return std::sqrt(x*x+y*y);}
double tilt(double v){return std::acos(std::clamp(v,-1.,1.))*(360./tau);}
void measure(const mjModel*m,const mjData*d,const int32_t*id,const int32_t*tags,double*r,double*u){
    const double* H=d->xpos+3*id[0],*K=d->xpos+3*id[1],*A=d->xmat+9*id[0],*B=d->xmat+9*id[1];
    const double* rack=m->body_pos+3*id[2],*fixture=m->body_pos+3*id[3],*supply=m->body_pos+3*id[4];
    double dy[3]={},tip[3]={};
    for(int i=0;i<3;i++){dy[i]=H[i]+.0022*A[3*i+2]-K[i];tip[i]=H[i]-.0142*A[3*i+2];}
    const double yaw=std::atan2(A[3],A[0]);
    u[2]+=std::remainder(u[1]-yaw,tau);u[1]=yaw;
    double local[3];mju_mulMatTVec3(local,A,dy);
    r[0]=d->time-u[0]-m->opt.timestep;
    r[1]=1e3*(fixture[2]-tip[2]);r[2]=u[2]/tau;r[3]=1e3*local[2];
    r[4]=1e6*norm2(local[0],local[1]);r[5]=tilt(B[8]);
    r[6]=std::atan2(B[3],B[0])*(360./tau);r[7]=tilt(A[8]);
    double force[12]={},count[12]={},pen[12]={};
    for(int j=0;j<d->ncon;j++){
        const mjContact& c=d->contact[j];int a=c.geom[0],b=c.geom[1];
        int code=kind(tags[a],tags[b]);count[code]+=1.;
        pen[code]=std::max(pen[code],-1.e6*c.dist);
        if(c.efc_address<0)continue;
        double f[6],world[3];mj_contactForce(m,d,j,f);force[code]+=f[0];
        mju_mulMatTVec3(world,c.frame,f);
        const double sign=m->geom_bodyid[b]==id[0]?1.:-1.;
        if(code==HEX||code==FLOOR){
            r[8]+=sign*((c.pos[0]-H[0])*world[1]-(c.pos[1]-H[1])*world[0]);
            r[9]-=sign*world[2];
        }else if(code==THREAD)r[20]+=sign*world[2];
        else if(code==SEATING)r[17]+=sign*world[2];
        else if(code==SUPPLY)r[25]+=sign*world[2];
        if(m->geom_bodyid[a]==id[0]||m->geom_bodyid[b]==id[0])r[48]+=sign*world[2];
        if(m->geom_bodyid[a]==id[1]||m->geom_bodyid[b]==id[1])r[49]+=(m->geom_bodyid[b]==id[1]?1.:-1.)*world[2];
        if(code==HOLDER)r[50]+=(m->geom_bodyid[b]==id[1]?1.:-1.)*world[2];
    }
    r[8]*=1e3;r[10]=force[LEFT];r[11]=force[RIGHT];r[12]=count[HOLDER];
    r[13]=count[HEX];r[14]=count[FLOOR];r[15]=count[THREAD];r[16]=count[GUIDE];
    for(int i=0;i<mjNISLAND;++i)r[18]=std::max(r[18],double(d->solver_niter[i]));
    r[19]=count[BAD];r[21]=std::max(r[10],r[11]);
    r[22]=force[HOLDER];r[23]=force[CAP1];r[24]=force[CAP2];
    r[26]=1e3*norm2(H[0]-fixture[0],H[1]-fixture[1]);r[27]=1e3*norm2(H[0]-supply[0],H[1]-supply[1]);
    r[28]=1e3*(supply[2]-tip[2]);r[29]=1e3*H[2];
    for(int i=0;i<3;i++)r[30+i]=1e3*(K[i]-rack[i]);
    r[33]=force[THREAD];r[34]=force[GUIDE];r[35]=force[BAD];
    std::copy(pen,pen+12,r+36);
    r[51]=force[HEX];r[52]=force[FLOOR];r[53]=force[SEATING];r[54]=force[SUPPLY];
    r[55]=1e3*norm2(tip[0]-fixture[0],tip[1]-fixture[1]);
    r[56]=d->qvel[10];r[57]=d->qvel[16];
    r[58]=norm2(d->qvel[8],d->qvel[9]);r[59]=norm2(d->qvel[14],d->qvel[15]);
    r[60]=yaw;r[61]=d->qpos[6]+d->qpos[7];
    for(int j=0;j<8;j++){
        const double v=std::abs(d->qvel[j]),f=std::abs(d->qfrc_actuator[j]),q=d->qpos[j];
        const double excess=std::max(m->jnt_range[2*j]-q,q-m->jnt_range[2*j+1]);
        if(v>u[4+j]){u[4+j]=v;u[12+j]=u[3];}
        if(f>u[20+j]){u[20+j]=f;u[28+j]=u[3];}
        if(excess>u[36+j])u[36+j]=excess;
        r[62]=std::max(r[62],v/(j<3?5.5:(j<6?20.:.053)));
        r[63]=std::max(r[63],f/m->actuator_forcerange[2*j+1]);
    }
    u[3]+=1.;
}
}
extern "C" int observe_key(const mjModel*m,mjData*d,const int32_t*id,const int32_t*tags,int n,int width,double*out,double*u){
    if(mj_version()!=mjVERSION_HEADER||sizeof(mjtNum)!=8||width!=W||n<=0||m->nu!=8||m->nq!=22||m->nv!=20||m->neq||m->ntendon)return 1;
    std::memset(out,0,n*W*sizeof(double));
    for(int i=0;i<n;++i){
        mj_step(m,d);
        if(d->nisland>mjNISLAND)return 2;
        measure(m,d,id,tags,out+i*W,u);
    }
    return 0;
}
