// Discrete closed Cosserat rod. SI units. No world attachment and no command-dependent terms.
// Each material cross-section has six DOFs. Forces come in balanced edge pairs.
// Directors +x outward, +y tangent, +z surface mark in the stress-free state.
#pragma once
#include <mujoco/mujoco.h>
#include <cmath>
#include <algorithm>
#include <array>
#include <cstring>
#include <cstdint>
namespace seal {
using std::sqrt;
constexpr int NMAX=96;
constexpr double pi=3.14159265358979323846;
struct V{
    double x,y,z;
    V operator+(const V&b)const{return{x+b.x,y+b.y,z+b.z};}
    V operator-(const V&b)const{return{x-b.x,y-b.y,z-b.z};}
    V operator*(double a)const{return{x*a,y*a,z*a};}
    V&operator+=(const V&v){x+=v.x;y+=v.y;z+=v.z;return *this;}
    V&operator-=(const V&v){x-=v.x;y-=v.y;z-=v.z;return *this;}
    void store(double*p)const{p[0]=x;p[1]=y;p[2]=z;}
    double norm2()const{return x*x+y*y+z*z;}
};
inline V vec(const double*p){return{p[0],p[1],p[2]};}
inline V cross(V a,V b){return{a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};}
inline double dot(V a,V b){return a.x*b.x+a.y*b.y+a.z*b.z;}
struct Q{
    double w;V v;
    Q inv()const{return{w,v*(-1.)};}
    Q operator*(const Q&b)const{return{w*b.w-dot(v,b.v),v*b.w+b.v*w+cross(v,b.v)};}
    V rot(V a)const{return a+cross(v,a*w+cross(v,a))*2.;}
};
struct Section{
    V pos,velocity,omega,force,moment;
    Q orient,l,r;
    double stretch,rad;
};
struct Summary{
    double energy_ext,energy_shear,energy_bend,energy_twist,dissipation;
    double shortest,longest,max_shear2,angle2,twist2;
    double tension,peak_speed2,peak_spin2,minimum_rad,maximum_rad;
};
struct Rod{
    int n;
    double radius,r0,arc,rest,g,kbend,ktwist,kshear,ca,cb,eta,shape;
    Q half;
    Section a[NMAX];
    Summary s;
    Rod(int count,const double*p):n(count){
        radius=p[0];r0=p[1];double c10=p[2],c01=p[3];
        eta=p[4];shape=p[5];double shear_factor=p[6];
        arc=2.*pi*radius/n;rest=2.*radius*std::sin(pi/n);
        half={std::cos(.5*pi/n),{0.,0.,std::sin(.5*pi/n)}};
        g=2.*(c10+c01);
        double area=pi*r0*r0,I=area*r0*r0/4.;
        kbend=3.*g*I/arc;ktwist=2.*g*I/arc;
        kshear=.5*shear_factor*g*area*arc;
        ca=c10*area*arc;cb=c01*area*arc;
    }
    // The force is the exact derivative of the energy, tested with mj_integratePos.
    bool update(const double*q,const double*v){
        s={};s.shortest=1.e9;s.minimum_rad=1.e9;
        for(int i=0;i<n;i++){
            Section&u=a[i];const double*p=q+7*i,*k=v+6*i;
            u.pos=vec(p);u.orient={p[3],vec(p+4)};
            u.velocity=vec(k);u.omega=u.orient.rot(vec(k+3));
            u.force={};u.moment={};
            u.l=u.orient*half;u.r=u.orient*half.inv();
            s.peak_speed2=std::max(s.peak_speed2,u.velocity.norm2());
            s.peak_spin2=std::max(s.peak_spin2,u.omega.norm2());
        }
        for(int i=0;i<n;i++){
            int j=(i+1==n?0:i+1);
            Section&u=a[i];Section&w=a[j];
            V d=w.pos-u.pos;double h=sqrt(d.norm2());double x=h/rest;
            if(!(x>.35&&x<2.15))return false;
            u.stretch=x;double inv=1./x;
            s.shortest=std::min(s.shortest,x);s.longest=std::max(s.longest,x);
            V t=d*(1./h);
            V dv=w.velocity-u.velocity;double vt=dot(t,dv);
            V p=u.l.rot({0.,1.,0.}),b=w.r.rot({0.,1.,0.});
            V z=p+b;
            // Incompressible two-parameter Mooney-Rivlin, uniaxial branch.
            s.energy_ext+=ca*(x*x+2.*inv-3.)+cb*(2.*x+inv*inv-3.);
            double tension=2.*(ca+cb*inv)*(x-inv*inv)/rest;
            s.tension=std::max(s.tension,tension);
            double kd=6.*(ca+cb)*eta/(rest*rest);
            V f=t*(tension+kd*vt);
            s.dissipation+=kd*vt*vt;
            // Objective shear and its rate. A rigid velocity field incurs zero damping.
            V gp=t-p,gb=t-b;
            s.energy_shear+=.5*kshear*(gp.norm2()+gb.norm2());
            s.max_shear2=std::max(s.max_shear2,std::max(gp.norm2(),gb.norm2()));
            f+=(t*dot(t,z)-z)*(kshear/h);
            u.moment+=cross(p,t)*kshear;w.moment+=cross(b,t)*kshear;
            V transverse=dv-t*vt;
            V di=transverse-cross(u.omega,d),dj=transverse-cross(w.omega,d);
            double sd=kshear*eta/(h*h);
            f+=(di+dj)*sd;
            u.moment+=cross(d,di)*sd;w.moment+=cross(d,dj)*sd;
            s.dissipation+=sd*(di.norm2()+dj.norm2());
            u.force+=f;w.force-=f;
            // The reference half angles remove the initial curvature at each edge.
            // Potential 2 qv^T K qv. This is invariant to a quaternion sign flip.
            Q rel=u.l.inv()*w.r;
            V qv=rel.v,kv={qv.x*kbend,qv.y*ktwist,qv.z*kbend};
            s.energy_bend+=2.*kbend*(qv.x*qv.x+qv.z*qv.z);
            s.energy_twist+=2.*ktwist*qv.y*qv.y;
            s.angle2=std::max(s.angle2,qv.norm2());
            s.twist2=std::max(s.twist2,qv.y*qv.y);
            V torque=u.l.rot((kv*rel.w+cross(qv,kv))*2.);
            V spin=w.omega-u.omega;
            torque+=spin*(kbend*eta);
            u.moment+=torque;w.moment-=torque;
            s.dissipation+=kbend*eta*spin.norm2();
        }
        for(int i=0;i<n;i++){
            double l=.5*(a[i].stretch+a[i==0?n-1:i-1].stretch);
            double r=r0*(1.+shape*(1./sqrt(l)-1.));
            if(!(r>0.&&r<=r0*1.25))return false;
            a[i].rad=r;
            s.minimum_rad=std::min(s.minimum_rad,r);
            s.maximum_rad=std::max(s.maximum_rad,r);
        }
        return true;
    }
    void forces(double*out)const{
        for(int i=0;i<n;i++){
            a[i].force.store(out+6*i);
            a[i].orient.inv().rot(a[i].moment).store(out+6*i+3);
        }
    }
};
static_assert(sizeof(Summary)==15*sizeof(double));
} // namespace seal
