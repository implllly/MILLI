#include "../metrology/acone.h"
#include "sense.c"
#undef mj_step
int tracked(const mjModel *m,mjData *d,const int32_t *code,const int32_t *a,const double *px,int n,int width,double *out,double *trace){
    if(!trace||ac_log!=NULL)return 201;
    ac_log=trace;
    int h=collect(m,d,code,a,px,n,width,out);
    ac_log=NULL;
    return h;
}
