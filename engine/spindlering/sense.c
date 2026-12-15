// Passive per-tick recorder. The position and contact samples share the same physical time.
// px is the complete list of inner segments of the bending ring in their bodies' local frames.
#include <mujoco/mujoco.h>
#include <math.h>
#include <stdint.h>
#include <string.h>
enum {
    BAND=1,LUG=2,PIN=4,LAND=8,TRAY=16,SHAFT=32,GROOVE=64,LIP=128,SHOULDER=256,
    INNER=512,OUTER=1024,SEAL=2048,MAT=4096,PAD=8192,FEED=16384,LEFT=32768,RIGHT=65536,
    FRAME=131072,TOP=262144,IDLE=524288,BLOCK=BAND|LUG,RACE=INNER|OUTER|SEAL,
    SPINDLE=SHAFT|GROOVE|LIP|SHOULDER|TOP,WIDTH=96};
static void peak(double *p,double x){if(x>*p)*p=x;}
static void tag(double *p,double x,int g,int h){if(x>*p){p[0]=x;p[1]=(double)g;p[2]=(double)h;}}
// For fixed axial face, the farthest radial point of each segment is an end.
// Use the projection on the edge for the closest point on the two faces.
// Every ring member rotates only about local z, so the axial envelope uses common thickness.
static void boundary(const mjData *d,const int32_t *a,const double *px,double *r){
    int spindle=a[13];
    const double *origin=d->xpos+3*spindle;
    double h=px[0],hi=0.,lo=1.e15,low=1.e15,high=-1.e15;
    double dx=1000.*(r[8]-origin[0]),dy=1000.*(r[9]-origin[1]);
    if(dx*dx+dy*dy>31.*31.){
        for(int k=80;k<84;k++)r[k]=1.e3;
        return;
    }
    for(int i=0;i<a[14];i++){
        const double *u=px+1+5*i;
        int b=(int)u[0];
        const double *x=d->xpos+3*b,*m=d->xmat+9*b;
        double X=1000.*(x[0]-origin[0])+m[0]*u[1]+m[1]*u[2];
        double Y=1000.*(x[1]-origin[1])+m[3]*u[1]+m[4]*u[2];
        double Z=1000.*(x[2]-origin[2])+m[6]*u[1]+m[7]*u[2];
        double U=m[0]*u[3]+m[1]*u[4],V=m[3]*u[3]+m[4]*u[4],W=m[6]*u[3]+m[7]*u[4];
        double denom=U*U+V*V;
        double q=Z+(W<0.?W:0.)-fabs(m[8])*h;
        double t=Z+(W>0.?W:0.)+fabs(m[8])*h;
        if(q<low)low=q;
        if(t>high)high=t;
        for(int sg=-1;sg<2;sg+=2){
            double A=X+sg*h*m[2],B=Y+sg*h*m[5];
            double l=denom>1.e-17?-(A*U+B*V)/denom:0.;
            l=l>1.?1.:(l>0.?l:0.);
            double C=A+l*U,D=B+l*V;
            double z=C*C+D*D;
            if(z<lo)lo=z;
            peak(&hi,A*A+B*B);
            peak(&hi,(A+U)*(A+U)+(B+V)*(B+V));
        }
    }
    r[80]=sqrt(lo);r[81]=sqrt(hi);r[82]=low;r[83]=high;
}
int collect(const mjModel *m,mjData *d,const int32_t *code,const int32_t *a,const double *px,int n,int width,double *out){
    if(mjVERSION_HEADER!=mj_version()||sizeof(mjtNum)!=8||width!=WIDTH||n<1||m->neq||m->nu!=16||m->ntendon!=2)return 1;
    if(a[0]+7>m->nq||a[1]<18||a[1]+7+a[2]!=a[0]||a[2]<6||a[2]>120)return 2;
    for(int i=3;i<=9;i++)if(a[i]<0||a[i]>=m->nsite)return 3;
    if(a[10]<0||a[10]+a[2]>m->njnt||a[13]<1||a[13]>=m->nbody||a[14]<4)return 4;
    for(int i=0;i<a[14];i++)if(px[1+i*5]<1.||px[1+i*5]>=m->nbody)return 5;
    for(int s=0;s<n;s++){
        double *r=out+s*width;
        memset(r,0,sizeof(double)*WIDTH);
        r[0]=d->time;
        memcpy(r+1,d->qpos+a[0],7*sizeof(double));
        memcpy(r+8,d->qpos+a[1],7*sizeof(double));
        memcpy(r+15,d->qpos+16,2*sizeof(double));
        memcpy(r+19,d->qpos+14,2*sizeof(double));
        for(int i=0;i<a[2];i++){
            double z=d->qpos[a[1]+7+i];
            r[74]+=.5*m->jnt_stiffness[a[10]+i]*z*z;
            if(z<r[75])r[75]=z;
            peak(r+76,z);
        }
        mj_step(m,d);
        const double *l=d->site_xpos+3*a[3],*v=d->site_xpos+3*a[4];
        for(int j=0;j<3;j++){
            r[60+j]=.5*(l[j]+v[j]);r[63+j]=d->site_xpos[3*a[5]+j];
            r[67+j]=d->site_xpos[3*a[6]+j]-d->site_xpos[3*a[8]+j];
            r[70+j]=d->site_xpos[3*a[7]+j]-d->site_xpos[3*a[9]+j];
        }
        r[66]=mju_dist3(l,v);
        r[73]=mju_dist3(d->site_xpos+3*a[8],d->site_xpos+3*a[9]);
        for(int j=0;j<2;j++)r[17+j]=-m->tendon_stiffness[j]*d->ten_length[j]-m->tendon_damping[j]*d->ten_velocity[j];
        boundary(d,a,px,r);
        for(int j=0;j<d->ncon;j++){
            const mjContact *c=d->contact+j;
            int g=c->geom[0],h=c->geom[1];
            if(g<0||h<0)return 6;
            int p=m->geom_contype[g],q=m->geom_contype[h],sgn=1;
            if(p>q){int f=p;p=q;q=f;f=g;g=h;h=f;sgn=-1;}
            double force[6]={0.};
            if(c->efc_address>=0)mj_contactForce(m,d,j,force);
            const double *F=c->frame;
            double z=sgn*(force[0]*F[2]+force[1]*F[5]+force[2]*F[8]); // signed force on h
            double normal=force[0],dist=-c->dist*1.e6;
            if(!isfinite(z)||!isfinite(normal))return 7;
            tag(r+53,dist,g,h);
            if((p|q)&(PIN|LAND))peak(r+77,dist);
            if((p|q)&RACE)peak(r+78,dist);
            if((p|q)&SPINDLE)peak(r+79,dist);
            int k=code[h],j0=code[g],bad=0;
            if(p==OUTER&&q==PAD&&k>=1&&k<=8){
                r[21+(k-1)/2]+=normal;r[25]-=z;r[87+k]+=normal;
                peak(r+36,normal);
            }else if(p==OUTER&&q==FEED&&k==13){
                r[26]+=normal;r[27]-=z;
            }else if(p==SHOULDER&&q==INNER&&j0>=10&&j0<13){
                r[28+j0-10]+=normal;r[31]+=z;
            }else if((p&(SHAFT|GROOVE|LIP))&&q==INNER){
                r[32]+=normal;r[33]+=z;
            }else if(p==INNER&&q==TOP){
                r[32]+=normal;r[33]-=z;
            }else if((p&BLOCK)&&q==INNER){
                r[34]+=normal;r[35]-=z;
            }else if((p&BLOCK)&&q==TRAY&&k==14){
                r[37]+=normal;r[38]-=z;
            }else if(p==LUG&&q==PIN&&k==j0&&k>=15&&k<=16){
                r[39+k-15]+=normal;r[41]-=z;
            }else if((p&BLOCK)&&q==LAND&&k==17){
                r[42]+=normal;r[43]-=z;
            }else if((p&BLOCK)&&q==GROOVE){
                r[44]+=normal;r[45]-=z;
            }else if((p&BLOCK)&&q==LIP){
                r[46]+=normal;r[47]-=z;
            }else if((p&BLOCK)&&(q&(TOP|SHAFT))){
                r[48]+=normal;r[49]-=z;
            }else bad=1;
            if(bad){
                tag(r+50,normal,g,h);
                r[84]+=normal;
            }
            if((p&BLOCK)&&q==GROOVE&&normal>.02){
                const double *org=d->xpos+3*a[13];
                double X=c->pos[0]-org[0],Y=c->pos[1]-org[1];
                r[85]+=normal*X;r[86]+=normal*Y;r[87]+=1.;
            }
        }
        for(int j=0;j<d->nisland;j++)peak(r+56,d->solver_niter[j]);
        for(int j=0;j<m->nu;j++)if(m->actuator_forcelimited[j]){
            int t=d->actuator_force[j]>=0.;
            double cap=m->actuator_forcerange[2*j+t];
            peak(r+57,fabs(d->actuator_force[j]/cap));
        }
        r[58]=d->ncon;r[59]=d->nefc;
    }
    return 0;
}