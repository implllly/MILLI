// Discrete inextensible Kirchhoff chain. All states and torques use SI.
// Segment material axis = +X. Relative orientation is parent^-1 times child.
// U_i = 2 * [ GJ qx^2 + EI(qy^2 + qz^2) ] / h.
// Tangential increments use MuJoCo's body frame. Damping is integrated by MuJoCo.
#pragma once
#include <mujoco/mujoco.h>
#include <algorithm>
#include <cmath>
#include <cstring>
namespace harness {
constexpr int MAX_LINKS=72;
struct Properties{
    double length;    // centerline per link, m
    double bend;      // N m^2
    double twist;     // N m^2
};
struct Strain{
    double ub,ut,angle_sin_half2,twist_sin_half2,spin_squared,angle_index;
};
inline bool material(int n,const Properties &p,const double*q,const double*v,double*torque,Strain&u){
    u={};
    if(n<1||n>MAX_LINKS||!(p.length>0.&&p.bend>0.&&p.twist>0.))return false;
    // The first hinge models a half-cell next to a clamped cable exit.
    for(int i=0;i<n;i++,v+=3,q+=4,torque+=3){
        double w=q[0],x=q[1],y=q[2],z=q[3];
        const double scale=(i?1.:2.)/p.length;
        const double a=scale*p.twist,b=scale*p.bend,ax=a*x,by=b*y,bz=b*z;
        double si=y*y+z*z;
        u.ub+=2.*b*si;u.ut+=2.*a*x*x;
        double sq=si*(i?1.:4.);
        if(sq>u.angle_sin_half2){u.angle_sin_half2=sq;u.angle_index=i;}
        u.twist_sin_half2=std::max(u.twist_sin_half2,x*x*(i?1.:4.));
        double rate=v[0]*v[0]+v[1]*v[1]+v[2]*v[2];
        if(!std::isfinite(rate))return false;
        u.spin_squared=std::max(u.spin_squared,rate);
        // -dU/d(phi_body), dq/dphi = (w I + [qv]x)/2.
        torque[0]=-2.*(w*ax+by*z-bz*y);
        torque[1]=-2.*(w*by+bz*x-ax*z);
        torque[2]=-2.*(w*bz+ax*y-by*x);
    }
    return std::isfinite(u.ub+u.ut);
}
inline bool structure(const mjModel*m,int n,int joint,int q,int v){
    if(n<1||n>MAX_LINKS||joint<0||joint+n!=m->njnt||q<0||q+4*n!=m->nq||v<0||v+3*n!=m->nv)return false;
    for(int i=0;i<n;i++)if(m->jnt_type[joint+i]!=mjJNT_BALL||m->jnt_dofadr[joint+i]!=v+3*i||
        m->jnt_qposadr[joint+i]!=q+4*i||m->jnt_stiffness[joint+i]!=0.)return false;
    return true;
}
inline Properties properties(const double*par){return{par[0],par[1],par[2]};}
}
