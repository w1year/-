#ifndef LEG_TEACH_CONTROL_H
#define LEG_TEACH_CONTROL_H
/* First leg-only trial: follow the two measured poses without an IK branch jump.
 * This is a taught path, not a general calibrated leg-height controller. */
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
volatile uint32_t dm_leg_teach_phase; /* 0 idle, 1 captured, 2 path active, 3 fault */
volatile float dm_leg_teach_diag[8]; /* s, target L/R, actual L/R, base L/R, RC */
static float leg_teach_base[4],leg_teach_s;
static const float leg_teach_reference[4]={-.443318635f,-.360157669f,-.431111455f,-.282718092f};
static const float leg_teach_taught_delta[4]={.257496536f,.654611766f,.799572468f,-.038146973f};
static float leg_teach_delta[4],leg_teach_path_rate;
static bool leg_signed_pose(float a,float b,float *x,float *h)
{
    float p1=3.490658504f-a,p4=b-.3490658504f;
    float A=576.0f*(200.0f+150.0f*(cosf(p4)-cosf(p1)));
    float B=86400.0f*(sinf(p4)-sinf(p1));
    float C=(A*A+B*B)/(4.0f*288.0f*288.0f);
    float D=A*A+B*B-C*C;
    if(!isfinite(D)||D<0)return false;
    float p2=2.0f*atan2f(B+sqrtf(D),A+C);
    *x=150.0f*cosf(p1)+288.0f*cosf(p2)-100.0f;
    *h=150.0f*sinf(p1)+288.0f*sinf(p2);
    return isfinite(*x)&&isfinite(*h)&&*h>90.0f&&*h<140.0f;
}
static bool leg_teach_targets(float s,float out[4],float *lh,float *rh)
{
    if(!isfinite(s)||s<0||s>1)return false;
    for(unsigned i=0;i<4;i++){
        out[i]=leg_teach_base[i]+s*leg_teach_delta[i];
        if(!isfinite(out[i])||out[i]<dm_joint_config[i].minimum||out[i]>dm_joint_config[i].maximum)return false;
    }
    float lx,rx;
    if(!leg_signed_pose(out[0],out[1],&lx,lh)||!leg_signed_pose(out[3],out[2],&rx,rh))return false;
    return fabsf(*lh-*rh)<5.0f && fabsf(lx)<25.0f && fabsf(rx)<25.0f;
}
static bool leg_teach_prepare(const float q[4])
{
    dm_leg_teach_phase=0;leg_teach_s=0;
    float dot=0,norm=0,max_delta=0;
    for(unsigned i=0;i<4;i++){
        if(!isfinite(q[i]))return false;
        dot+=(q[i]-leg_teach_reference[i])*leg_teach_taught_delta[i];
        norm+=leg_teach_taught_delta[i]*leg_teach_taught_delta[i];
    }
    float projection=dot/norm;
    if(projection<-.05f||projection>.85f)return false;
    for(unsigned i=0;i<4;i++){
        float corridor=leg_teach_reference[i]+projection*leg_teach_taught_delta[i];
        if(fabsf(q[i]-corridor)>.08f)return false;
        leg_teach_base[i]=q[i];
        leg_teach_delta[i]=leg_teach_reference[i]+leg_teach_taught_delta[i]-q[i];
        if(fabsf(leg_teach_delta[i])>max_delta)max_delta=fabsf(leg_teach_delta[i]);
    }
    if(max_delta<.01f)return false;
    leg_teach_path_rate=.20f/max_delta;
    float out[4],lh,rh,prev_l=0,prev_r=0;
    for(unsigned n=0;n<=50;n++){
        if(!leg_teach_targets(n/50.0f,out,&lh,&rh))return false;
        if(n && (lh<prev_l-.05f||rh<prev_r-.05f))return false;
        prev_l=lh;prev_r=rh;
    }
    if(!leg_teach_targets(0,out,&lh,&rh))return false;
    if(lh<94.0f||rh<94.0f||lh>105.0f||rh>105.0f)return false;
    dm_leg_teach_diag[0]=0;dm_leg_teach_diag[1]=dm_leg_teach_diag[5]=lh;
    dm_leg_teach_diag[2]=dm_leg_teach_diag[6]=rh;dm_leg_teach_diag[7]=0;
    dm_leg_teach_phase=1;return true;
}
static bool leg_teach_update(int rc,float dt,bool settled,const float actual[4],float out[4])
{
    if(!isfinite(dt)||dt<=0||dt>.05f)return false;
    if(rc>660)rc=660;if(rc<-660)rc=-660;
    float u=(rc>80||rc<-80) ? copysignf((fabsf((float)rc)-80)/580.0f,(float)rc) : 0;
    /* Request mm/s, invert the monotonic taught path, then bound every joint step.
     * Use achieved command height each tick: no hidden target backlog at slew limits. */
    float next=leg_teach_s;
    if(settled && u!=0.0f){
        float prev[4],pl,pr,end[4],el,er;
        if(!leg_teach_targets(leg_teach_s,prev,&pl,&pr)||!leg_teach_targets(1,end,&el,&er))return false;
        float wanted=(pl+pr)*.5f+u*6.0f*dt;
        float base_h=(dm_leg_teach_diag[5]+dm_leg_teach_diag[6])*.5f,end_h=(el+er)*.5f;
        float desired;
        if(wanted<=base_h)desired=0;
        else if(wanted>=end_h)desired=1;
        else{
            float lo=0,hi=1;
            for(unsigned n=0;n<16;n++){
                float mid=(lo+hi)*.5f,probe[4],ml,mr;
                if(!leg_teach_targets(mid,probe,&ml,&mr))return false;
                if((ml+mr)*.5f<wanted)lo=mid;else hi=mid;
            }
            desired=(lo+hi)*.5f;
        }
        float step=leg_teach_path_rate*dt;
        if(desired>next+step)next+=step;else if(desired<next-step)next-=step;else next=desired;
    }
    if(next<0)next=0;if(next>1)next=1;
    float lh,rh,al,ar,x;
    if(!leg_teach_targets(next,out,&lh,&rh)||!leg_signed_pose(actual[0],actual[1],&x,&al)||
       !leg_signed_pose(actual[3],actual[2],&x,&ar))return false;
    leg_teach_s=next;dm_leg_teach_phase=2;
    dm_leg_teach_diag[0]=next;dm_leg_teach_diag[1]=lh;dm_leg_teach_diag[2]=rh;
    dm_leg_teach_diag[3]=al;dm_leg_teach_diag[4]=ar;dm_leg_teach_diag[7]=(float)rc;
    return true;
}
#endif
