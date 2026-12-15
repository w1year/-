#ifndef BODY_LEVEL_MONITOR_H
#define BODY_LEVEL_MONITOR_H
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
typedef struct {float roll_deg,pitch_deg,x[2],h[2],delta_h[2],delta_x,q[4];uint32_t mask;} body_level_proposal_t;
static float body_level_clip(float x,float limit){return x<-limit?-limit:(x>limit?limit:x);}
static bool body_level_make_proposal(const float actual[4],float roll,float pitch,float track,body_level_proposal_t *out)
{
    *out=(body_level_proposal_t){0};
    for(unsigned i=0;i<4;i++){
        out->q[i]=actual[i];
        if(!isfinite(actual[i])){out->mask=2U;return false;}
    }
    if(!isfinite(roll)||!isfinite(pitch)){out->mask=2U;return false;}
    roll-=BODY_LEVEL_ROLL_ZERO_RAD;pitch-=BODY_LEVEL_PITCH_ZERO_RAD;
    out->roll_deg=roll*57.295779513f;out->pitch_deg=pitch*57.295779513f;
    if(!leg_signed_pose(actual[0],actual[1],&out->x[0],&out->h[0])||!leg_signed_pose(actual[3],actual[2],&out->x[1],&out->h[1])){out->mask=2U;return false;}
    if(!isfinite(track)||track<100||track>1000){out->mask|=1U;return false;} /* 必须提供实测轮距；100至1000mm只是输入合理性检查 */
    float mean=(out->h[0]+out->h[1])*.5f;
    if(fabsf(roll)>.174532925f||fabsf(pitch)>.174532925f){out->mask|=16U;return false;} /* 首轮只观测正负10度内的小幅姿态扰动 */
    /* 实测方向：横滚正为左倾，因此候选左腿增高、右腿降低；俯仰正为后倾，候选支撑点向后移。
     * 以下只用于检查符号与几何，不是闭环控制律，也不修改电机指令。 */
    float dh=body_level_clip(BODY_LEVEL_OBSERVE_GAIN*.5f*track*tanf(roll),BODY_LEVEL_SIDE_DELTA_LIMIT_MM);
    out->delta_h[0]=dh;out->delta_h[1]=-dh;
    out->delta_x=body_level_clip(-BODY_LEVEL_OBSERVE_GAIN*mean*tanf(pitch),BODY_LEVEL_X_DELTA_LIMIT_MM);
    for(unsigned side=0;side<2;side++){
        unsigned ia=side?3U:0U,ib=side?2U:1U;float c[2][2];
        float x=out->x[side]+out->delta_x,h=out->h[side]+out->delta_h[side];
        if(h>DM_LEG_HEIGHT_CEILING_MM||!leg_height_candidates(x,h,c)){out->mask|=8U;return false;}
        unsigned ba=leg_height_branch[ia],bb=leg_height_branch[ib];
        out->q[ia]=c[0][ba];out->q[ib]=c[1][bb];
        float px,ph;
        if(!leg_signed_pose(out->q[ia],out->q[ib],&px,&ph)||fabsf(px-x)>.10f||fabsf(ph-h)>.10f){out->mask|=8U;return false;}
    }
    for(unsigned i=0;i<4;i++)if(!isfinite(out->q[i])||out->q[i]<dm_joint_command_min(i)||out->q[i]>dm_joint_config[i].maximum){out->mask|=8U;return false;}
    return true;
}
volatile uint32_t body_level_monitor_state,body_level_monitor_mask; /* state：0关闭、1等待条件、2候选几何有效；mask：1轮距缺失、2无效反馈、4腿高无余量、8逆解/角度、16姿态超过首轮范围 */
volatile float body_level_monitor_diag[12]; /* 横滚度、俯仰度、实际左右x与h、左右增高量、共同x修正、轮距、模式、仅观测标记 */
volatile float body_level_joint_candidate[4]; /* 候选关节角rad，仅诊断；不得当作已下发目标 */
static void body_level_monitor_tick(const float actual[4],float roll,float pitch)
{
    if(!BODY_LEVEL_MONITOR_MODE){body_level_monitor_state=0;return;}
    body_level_proposal_t p;bool ok=body_level_make_proposal(actual,roll,pitch,BODY_LEVEL_WHEEL_TRACK_MM,&p);
    body_level_monitor_mask=p.mask;body_level_monitor_state=ok?2U:1U;
    body_level_monitor_diag[0]=p.roll_deg;body_level_monitor_diag[1]=p.pitch_deg;
    body_level_monitor_diag[2]=p.x[0];body_level_monitor_diag[3]=p.x[1];body_level_monitor_diag[4]=p.h[0];body_level_monitor_diag[5]=p.h[1];
    body_level_monitor_diag[6]=p.delta_h[0];body_level_monitor_diag[7]=p.delta_h[1];body_level_monitor_diag[8]=p.delta_x;
    body_level_monitor_diag[9]=BODY_LEVEL_WHEEL_TRACK_MM;body_level_monitor_diag[10]=BODY_LEVEL_MONITOR_MODE;body_level_monitor_diag[11]=1;
    for(unsigned i=0;i<4;i++)body_level_joint_candidate[i]=p.q[i];
}
#endif
