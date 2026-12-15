// Closed material force and time-coherent contact recorder. All pre-step values are in SI.
// The passive forces are rebuilt on each step and cleared for a standard MuJoCo state snapshot.
#include "rod.hpp"
using namespace seal;
enum class Kind:int {rubber=1,guide=2,top=4,root=8,base=16,feed=32,padp=64,padm=128,finger=256,press=512,mount=1024};
constexpr int WIDTH=96;
inline void peak(double&x,double a){x=std::max(x,a);}
inline void low(double&x,double a){x=std::min(x,a);}
inline int indexbit(int x){
    return x>0&&!(x&(x-1))?__builtin_ctz((unsigned int)x):13;
}
static void measure(const Rod&a,const V&center,double*r){
    std::memcpy(r+1,&a.s,sizeof(a.s));
    V com={};
    r[19]=r[21]=r[24]=r[26]=r[89]=1.e8;
    for(int i=0;i<a.n;i++){
        const auto &u=a.a[i],&v=a.a[i+1==a.n?0:i+1];
        com+=u.pos;
        V p=u.pos-center,b=v.pos-center;
        double rr=sqrt(p.x*p.x+p.y*p.y);
        low(r[19],rr);peak(r[20],rr);low(r[21],p.z);r[22]=i==0?p.z:std::max(r[22],p.z);
        V norm=u.orient.rot({0.,0.,1.}),director=u.orient.rot({0.,1.,0.});
        low(r[24],norm.z);
        double q=(p.x*b.y-p.y*b.x)/(a.radius*a.radius);
        r[25]+=.5*q;low(r[26],q);
        double half=.5*a.rest*1.33;
        peak(r[23],std::abs(p.z)+u.rad+std::abs(director.z)*half);
        low(r[89],rr-u.rad);peak(r[90],rr+u.rad);
        peak(r[91],std::abs(director.z));
    }
    (com*(1./a.n)).store(r+16);
}
static int forces(const mjModel*m,const mjData*d,const int32_t*tag,int g0,int n,double*r){
    bool touching[NMAX]={};
    for(int j=0;j<d->ncon;j++){
        const mjContact&hit=d->contact[j];
        int g=hit.geom[0],h=hit.geom[1],sign=1;
        if(g<0||h<0)return 2;
        int p=m->geom_contype[g],q=m->geom_contype[h];
        if(p>q){std::swap(p,q);std::swap(g,h);sign=-1;}
        double f[6]={};
        if(hit.efc_address>=0)mj_contactForce(m,d,j,f);
        const double *B=hit.frame;
        double z=sign*(f[0]*B[2]+f[1]*B[5]+f[2]*B[8]); // world z on h
        if(!std::isfinite(z)||!std::isfinite(f[0])||f[0]<-1.e-6)return 3;
        double gap=-hit.dist;
        if(gap>r[27]){r[27]=gap;r[28]=g;r[29]=h;}
        peak(r[92],f[0]);
        bool accident=false;
        if(p==1){
            int id=g-g0;
            if(id<0||id>=n)return 4;
            int k=indexbit(q);k=std::min(k,13);
            r[32+2*k]+=f[0];r[33+2*k]-=z;
            if(k==3&&f[0]>.00001)touching[id]=true;
            if(k==8&&tag[h]>0&&tag[h]<=8)r[59+tag[h]]+=f[0];
            if(k>=9)accident=true;
            peak(r[93],gap);
        }else if(q==256&&(p==2||p==4||p==8||p==16)){
            r[76]+=f[0];r[77]+=z;
            if(p==8||p==16)r[78]+=f[0];
        }else{
            accident=true;
        }
        if(accident){
            r[79]+=f[0];
            if(f[0]>r[80]){r[80]=f[0];r[81]=g;r[82]=h;}
        }
    }
    for(int j=0;j<n;j++)if(touching[j])r[83]++;
    r[84]=d->ncon;r[85]=d->nefc;
    // The engine publishes solver statistics only for the first mjNISLAND islands.
    int reported=std::min(int(mjNISLAND),std::max(int(d->nisland),int(d->nefc>0)));
    for(int i=0;i<reported;i++)peak(r[30],d->solver_niter[i]);
    r[31]=d->nisland;
    r[94]=d->nisland>mjNISLAND?1.:0.;
    return 0;
}
extern "C" int simulate(mjModel*m,mjData*d,const double*par,const int32_t*index,const int32_t*tag,const double*center,
                        int steps,int width,double*rows){
    if(width!=WIDTH||steps<1||mj_version()!=mjVERSION_HEADER)return -1;
    int n=index[0],b=index[1],g=index[2],q=index[3],v=index[4],petal=index[5];
    if(n<20||n>NMAX||q<0||q+7*n!=m->nq||v<0||v+6*n!=m->nv||g<0||g+n>m->ngeom||b<1||b+n>m->nbody)return -2;
    if(petal>=0&&petal+8>q)return -3;
    for(int i=0;i<n;i++)if(m->geom_bodyid[g+i]!=b+i||m->geom_contype[g+i]!=1||m->body_dofadr[b+i]!=v+i*6||
           m->geom_type[g+i]!=mjGEOM_CAPSULE)return -4;
    for(int i=0;i<n*6;i++)if(d->qfrc_applied[v+i]!=0.)return -5;
    Rod rod(n,par);
    double*F=d->qfrc_applied+v;
    for(int j=0;j<steps;j++){
        double*r=rows+j*width;
        std::memset(r,0,width*sizeof(double));
        r[0]=d->time;
        if(!rod.update(d->qpos+q,d->qvel+v))return 1;
        measure(rod,vec(center),r);
        if(petal>=0)for(int i=0;i<8;i++)r[68+i]=d->qpos[petal+i];
        for(int i=0;i<n;i++)m->geom_size[3*(g+i)]=rod.a[i].rad;
        rod.forces(F);
        mj_step(m,d);
        std::memset(F,0,6*n*sizeof(double));
        if(!(d->time>r[0])||!std::isfinite(d->qpos[q]))return 5;
        int status=forces(m,d,tag,g,n,r);if(status)return status;
    }
    return 0;
}
