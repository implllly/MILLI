/* CPU batch stepping, one immutable record per MuJoCo substep.
   No state projection. Validated independently against Python metrology. */
#include <mujoco/mujoco.h>
#include <stdint.h>
#include <math.h>
#include <string.h>
_Static_assert(sizeof(mjtNum)==sizeof(double), "requires double precision MuJoCo");
enum {F1,F2,TOOTH,CORE,LAND,CAP,FEED,OTHER,HIT,REST,NCH};
typedef struct {
  int screw, plate, feeder, finger1, finger2, cap, root, wall0, lastwall;
  int jointv, tcp, jaw1, jaw2;
  int female0, female_last, liner0, liner_last;
} Roles;

static inline double sq(double x){return x*x;}
static inline double norm2(const double* x){return sq(x[0])+sq(x[1])+sq(x[2]);}
static inline int channel(int a,int b,const Roles* r,int g,int h,int* sign){
  if(a==r->screw || b==r->screw){
    int bot=(a==r->screw), body=bot?b:a, screw=bot?g:h, ext=bot?h:g;
    *sign=bot?-1:1;
    if(body==r->finger1)return F1;
    if(body==r->finger2)return F2;
    if(body==r->feeder)return FEED;
    if(body==r->plate){
      if(screw==r->cap)return CAP;
      if((ext<r->wall0 || ext>r->lastwall) && (ext<r->liner0 || ext>r->liner_last) && (ext<r->female0 || ext>r->female_last))return LAND;
      return screw==r->root?CORE:TOOTH;
    }
    return OTHER;
  }
  *sign=1;
  if((a==r->finger1 || a==r->finger2) && (b==r->plate || b==r->feeder)){
    *sign=-1;
    return HIT;
  }
  if((b==r->finger1 || b==r->finger2) && (a==r->plate || a==r->feeder))return HIT;
  return REST;
}
int sensor_version(void){return mj_version();}
int sensor_header(void){return mjVERSION_HEADER;}

/* Positions at start t, gap and velocities in fields marked V1 at tick end.
   a: metrics which outlive the control command. See sensors.py for field names.
   moment and net are *contact* loads, excluding gravity and actuator forces. */
int monitor(const mjModel *m, mjData *d, int count, const Roles* r,
            const double* cfg, double* a, double* p, double* s,
            double totals[NCH][9], double peaks[NCH][6], double* sense){
  if(count<1 || count>100000 || !m || !d || !r)return -1;
  const double dt=m->opt.timestep, clear=cfg[0], entry=cfg[1];
  const double *target=cfg+2;
  const int phase=(int)cfg[5];
  double *vel=d->qvel+r->jointv;
  for(int step=0;step<count;++step){
    double pre_velocity2=norm2(vel),pre_spin2=norm2(vel+3);
    double pre_gap=d->qpos[r->jaw1]+cfg[7]*d->qpos[r->jaw2]+cfg[8];
    mj_step(m,d);
    double x[NCH][8]={{0.}};
    double maxf[NCH]={0.};
    int seen=0, wall=0, supported=0, stray=0;
    const double *tcp=d->site_xpos+3*r->tcp, *com=d->xipos+3*r->screw;
    const double *head=d->xpos+3*r->screw, *rot=d->xmat+9*r->screw;
    const double tip[3]={head[0]-.0142*rot[2],head[1]-.0142*rot[5],head[2]-.0142*rot[8]};
    double depth=target[2]-tip[2];
    double xy=sq(tip[0]-target[0])+sq(tip[1]-target[1]);
    double capxy=sq(head[0]-target[0])+sq(head[1]-target[1]);
    double tool[6]={0.};
    double female_z=0.,female_tooth_z=0.;
    for(int k=0;k<d->ncon;++k){
      const mjContact* con=d->contact+k;
      int g=con->geom[0],h=con->geom[1];
      if(g<0 || h<0 || g>=m->ngeom || h>=m->ngeom)return -2;
      int sign;
      int j=channel(m->geom_bodyid[g],m->geom_bodyid[h],r,g,h,&sign);
      double *v=x[j];
      a[0]=fmax(a[0],-con->dist);
      v[7]=fmax(v[7],-con->dist);
      int ext=m->geom_bodyid[g]==r->screw?h:g;
      int female=(j==TOOTH || j==CORE) && ext>=r->female0 && ext<=r->female_last;
      if(female)s[13]=fmax(s[13],-con->dist);
      if((j==TOOTH || j==CORE) && ext>=r->liner0 && ext<=r->liner_last)s[14]=fmax(s[14],-con->dist);
      mjtNum w[6];
      mj_contactForce(m,d,k,w);
      if(j==REST && w[0]>1.e-5){stray=1;s[26]=fmax(s[26],w[0]);}
      if(j==F1)seen|=1;
      if(j==F2)seen|=2;
      if(j>=TOOTH && j<=CAP){
        wall=1;
        if(j==CAP)supported=1;
        a[1]=fmax(a[1],fabs(w[0]));
      }
      if(w[0]<=0.)continue;
      v[6]+=w[0];
      maxf[j]=fmax(maxf[j],w[0]);
      double f[3],tau[3];
      for(int l=0;l<3;++l){
        f[l]=sign*(con->frame[l]*w[0]+con->frame[l+3]*w[1]+con->frame[l+6]*w[2]);
        tau[l]=sign*(con->frame[l]*w[3]+con->frame[l+3]*w[4]+con->frame[l+6]*w[5]);
        v[l]+=f[l];
      }
      if(female){
        female_z+=f[2];
        if(j==TOOTH)female_tooth_z+=f[2];
      }
      for(int l=0;l<3;++l){
        int u=(l+1)%3,b=(l+2)%3;
        v[3+l]+=tau[l]+(con->pos[u]-com[u])*f[b]-(con->pos[b]-com[b])*f[u];
        if(j==F1 || j==F2 || j==HIT){
          double to_gripper=j==HIT?1.:-1.;
          tool[l]+=to_gripper*f[l];
          tool[3+l]+=to_gripper*(tau[l]+(con->pos[u]-tcp[u])*f[b]-(con->pos[b]-tcp[b])*f[u]);
        }
      }
    }
    /* A synthetic six-axis wrench at nominal TCP. The controller has no access
       to the per-geometry breakdown or ground truth pose through this array. */
    if(sense)memcpy(sense+step*6,tool,sizeof(tool));
    double err[3]={0.};
    for(int j=0;j<NCH;++j){
      double *v=x[j],*t=totals[j],*peak=peaks[j];
      if(j<HIT)for(int l=0;l<3;++l)err[l]+=v[l];
      for(int l=0;l<7;++l)t[l]+=v[l]*dt;
      double mag=sqrt(norm2(v));
      t[7]+=mag*dt;
      if(v[6]>1.e-5)t[8]+=dt;
      peak[0]=fmax(peak[0],v[7]);
      peak[1]=fmax(peak[1],v[6]);
      peak[2]=fmax(peak[2],mag);
      peak[3]=fmax(peak[3],sq(v[0])+sq(v[1]));
      peak[4]=fmax(peak[4],v[2]);
      peak[5]=fmax(peak[5],-v[2]);
    }
    for(int l=0;l<3;l++)err[l]-=d->qfrc_constraint[r->jointv+l];
    s[0]++;s[25]+=stray;
    s[1]=fmax(s[1],sqrt(norm2(err)));
    int iter=0;
    for(int k=0;k<mjNISLAND;++k)if(iter<d->solver_niter[k])iter=d->solver_niter[k];
    s[2]=fmax(s[2],iter);
    if(iter>=m->opt.iterations)s[3]++;
    int left=x[F1][6]>1.e-5,right=x[F2][6]>1.e-5;
    if(left && right){
      s[4]++;
      if(x[FEED][6]<1.e-5 && x[TOOTH][6]+x[CORE][6]+x[LAND][6]+x[CAP][6]<1.e-5)s[5]++;
    }
    if(x[CAP][2]>1.e-5)s[6]++;
    int above=tcp[2]>target[2]+.014;
    int seat=rot[8]>.9996573249755573 && fabs(depth-.012)<.00012 &&
             xy<sq(clear+.000025) && capxy<sq(clear+.000025);
    double end_gap=d->qpos[r->jaw1]+cfg[7]*d->qpos[r->jaw2]+cfg[8];
    int physical=seat && above && !left && !right && x[CAP][2]>1.e-5 && end_gap>.012 &&
                 pre_velocity2<sq(.002) && pre_spin2<sq(.2);
    s[7]=physical?s[7]+1.:0.;
    int strict=seat && above && !left && !right && x[CAP][2]>1.e-5 && pre_gap>.012 &&
               pre_velocity2<sq(.002) && pre_spin2<sq(.2);
    s[8]=strict?s[8]+1.:0.;
    /* Locating parts have no threaded section. Aligned, consecutive,
       vertically loaded flange support, evaluated at tick start. */
    if(r->female0<0 && !phase){
      s[27]=strict?s[27]+dt*x[CAP][2]:0.;
      s[28]=fmax(s[28],depth);
      s[29]=x[CAP][2];
    }
    if(r->female0>=0 && !phase){
      double lip2=sq(tip[0]-target[0]+depth*rot[2]/fmax(.1,rot[8]))+
                  sq(tip[1]-target[1]+depth*rot[5]/fmax(.1,rot[8]));
      if(female_z>1.e-5)s[9]++;
      s[10]+=female_z*dt;
      s[15]=fmax(depth,s[15]);
      s[16]=fmax(female_z,s[16]);
      if(female_tooth_z>1.e-5)s[17]++;
      s[18]=sqrt(lip2);s[19]=sqrt(capxy);s[20]=female_z;
      int free=pre_gap>.012 && !left && !right && above;
      int stable=free && depth>=.00597 && depth<=.0065 && rot[8]>.9996573249755573 &&
                capxy<sq(.00045) && xy<sq(clear+.000025) && lip2<sq(clear+.000025) &&
                pre_velocity2<sq(.002) && pre_spin2<sq(.2);
      s[12]=stable?s[12]+1.:0.;
      s[11]=stable && female_z>1.e-5 && female_tooth_z>1.e-5?s[11]+1.:0.;
      if(stable){
        s[21]+=dt*female_z;
        s[22]+=dt*female_tooth_z;
      }else{s[21]=0.;s[22]=0.;}
      if(x[TOOTH][6]+x[CORE][6]>1.e-5)s[23]++;
      if(female_tooth_z>1.e-5)s[24]=fmax(s[24],female_tooth_z);
    }
    /* v1 observer, exactly as implemented in precision.audit */
    if(a[10]>0){
      double delta[3]={tip[0]-a[12],tip[1]-a[13],tip[2]-a[14]};
      double speed=sqrt(norm2(delta))/dt;
      a[2]=fmax(speed,a[2]);
      if(speed>1.)a[5]=1.;
      if(depth>=entry && a[14]>target[2]-entry){
        a[6]++;
        if(xy<=sq(clear+.00010))a[7]=1.; else a[5]=1.;
      }
    }
    memcpy(a+12,tip,sizeof(tip));
    a[4]+=wall;
    if(seen==3)a[8]++;
    a[9]=fmax(a[9],1.-rot[8]);
    a[10]++;
    int settled=seat && end_gap>.012 && !seen && supported && norm2(vel)<sq(.002) && norm2(vel+3)<sq(.2);
    a[3]=settled?a[3]+1.:0.;
    a[11]=settled && above?a[11]+1.:0.;
    if(!phase)continue;
    /* Feeder grasp qualifies on individual force-bearing contacts. */
    left=maxf[F1]>1.e-5;
    right=maxf[F2]>1.e-5;
    int feed=maxf[FEED]>1.e-5;
    if(maxf[HIT]>1.e-5)p[0]=1.;
    if(phase==1 && feed && !left && !right)p[1]+=dt;
    if(phase==2 && left && right)p[2]++;
    if(phase==3 || phase==4){
      double gap=sqrt(sq(head[0]-tcp[0])+sq(head[1]-tcp[1])+sq(head[2]-tcp[2]));
      p[3]=fmax(p[3],gap);
      p[4]=fmax(p[4],tip[2]-cfg[6]);
      if(left && right && !feed){
        p[5]+=dt;
        p[6]+=dt;
        if(tip[2]>cfg[6]+.005)p[7]=1.;
        if(phase==4)p[8]=1.;
      }else{
        p[6]=0.;
        p[9]++;
      }
      if(gap>.003 || rot[8]<.94)p[10]=1.;
    }
  }
  mj_fwdPosition(m,d);
  return 0;
}
