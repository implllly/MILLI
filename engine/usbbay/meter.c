// A MuJoCo drive and contact monitor. No modification of positions, velocities or contact forces.
// Begin from the physical state of the previous sample. x0 and x1 are drive command endpoints.
#include <mujoco/mujoco.h>
#include <math.h>
#include <stdint.h>
#include <string.h>
#define CHANNEL 40
// tags 1..16 contact, 21..36 land, 41..46 shield, 51..56 catch, 60 stop, 61 plastic, 62 housing, 63 tongue.
int stroke(const mjModel *m, mjData *d, const int32_t *tag, int slide, int actuator,
           double x0, double x1, int n, int hop, int bits, double *out) {
   if (mj_version()!=mjVERSION_HEADER || sizeof(mjtNum)!=8 || hop<=0 || n<=0 || n%hop || bits>16) return -1;
   int q=m->jnt_qposadr[slide],v=m->jnt_dofadr[slide];
   double inv=1./hop, light=1.e-3;
   for (int i=0;i<n;i++) {
       double *r=out+(i/hop)*CHANNEL;
       double cmd=x0+((double)i+1)/n*(x1-x0);
       d->ctrl[actuator]=cmd*.001;
       double gap=d->qpos[q]*1.e3;
       double sp=d->qvel[v]*1000.;
       double pin[16]={0.},wrong=0.,shield=0.,catch_f=0.,wall=0.,stop=0.;
       r[0]=d->time;
       mj_step(m,d);
       for (int h=0;h<d->ncon;h++) {
           const mjContact *z=d->contact+h;
           int a=z->geom[0], b=z->geom[1];
           if (a<0||b<0)continue;
           int u=tag[a], w=tag[b];
           if(u>w){int temp=w;w=u;u=temp;}
           if(-z->dist*1e6>r[11]){r[11]=-z->dist*1e6;r[12]=a;r[13]=b;}
           if(z->efc_address<0)continue;
           double f[6]={0};mj_contactForce(m,d,h,f);
           if(u>0 && u<=16 && w>=21 && w<=36) {
               if(w-u==20)pin[u-1]+=f[0];else wrong+=f[0];
           }
           if((u>=41&&u<47)||(w>=41&&w<47))shield+=f[0];
           if((u>=51&&u<57)||(w>=51&&w<57))catch_f+=f[0];
           if(u==60||w==60)stop+=f[0];
           if(u==62||w==62)wall+=f[0];
       }
       r[1]=cmd;r[2]=gap;r[3]+=sp*inv;
       double drive=d->actuator_force[actuator];
       r[4]+=drive*inv;r[5]-=d->qfrc_constraint[v]*inv;
       r[6]+=shield*inv;r[7]+=catch_f*inv;r[8]+=stop*inv;r[9]+=wall*inv;r[10]=fmax(r[10],wrong);
       int active=0;
       double least=1e100;
       for(int p=0;p<bits;p++){
           if(pin[p]>light)active++;
           least=fmin(least,pin[p]);r[20+p]+=pin[p]*inv;
       }
       if(i%hop==0){r[14]=active;r[15]=least;r[16]=drive;r[17]=drive;}
       r[14]=fmin(r[14],active);r[15]=fmin(r[15],least);
       r[16]=fmin(r[16],drive);r[17]=fmax(r[17],drive);
       for(int p=0;p<mjNISLAND;p++)r[18]=fmax(r[18],d->solver_niter[p]);
       r[19]=fmax(r[19],d->ncon);
       r[36]=fmax(r[36],gap);
       r[37]=fmax(r[37],-d->qfrc_constraint[v]);r[38]=fmin(r[38],-d->qfrc_constraint[v]);
       r[39]=fmax(r[39],stop);
   }
   return 0;
}
