#include "../metrology/acone.h"
#include "watch.c"
#undef mj_step
int tracked(const mjModel *m,mjData *d,const int32_t *code,int n,double *out,int plug,int lid,int bend,int count,const double *axis,double *trace){
    if(!trace||ac_log!=NULL)return 201;
    ac_log=trace;
    int h=witness(m,d,code,n,out,plug,lid,bend,count,axis);
    ac_log=NULL;
    return h;
}
