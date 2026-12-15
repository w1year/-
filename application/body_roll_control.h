#ifndef BODY_ROLL_CONTROL_H
#define BODY_ROLL_CONTROL_H
/* V69 小幅双轴调平实验。轮式平衡使用实测虚拟腿角，四关节共用一组目标。 */
#define BODY_PITCH_LIMIT_MM 1.5f /* 两侧轮轴同向前后修正上限，毫米 */
#define BODY_PITCH_RATE_MM_S 1.0f /* 俯仰修正速度上限，毫米每秒 */
#define BODY_PITCH_GAIN_S 0.45f /* 俯仰误差到支撑点修正速度的比例，1/s */
#define BODY_PITCH_DEADBAND_DEG 0.30f /* 俯仰死区，度 */
volatile float body_pitch_diag[4]; /* 相对水平俯仰度、已提交位移mm、请求速度mm/s、限幅mm */
static float body_pitch_offset;
volatile float body_level_motion_diag[4]; /* 模式0暂停1静止2低速直行、轮控倾角参考、等待秒数、动态俯仰误差 */
static float body_level_drive_wait;

static bool body_level_creep_eligible(float request, float target, float measured,
                                     float yaw_rate, float pitch_rate, bool braking)
{
    return !braking && fabsf(request) >= 10.0f && fabsf(request) <= 70.0f &&
           fabsf(target - request) < 5.0f && target * measured > 0.0f &&
           fabsf(measured - target) <= 25.0f && fabsf(measured) <= 85.0f &&
           fabsf(yaw_rate) < 10.0f && fabsf(pitch_rate) < 18.0f;
}
#define BODY_ROLL_LIMIT_MM 60.0f /* 单侧差动高度最大幅度mm，左右相反 */
#define BODY_ROLL_RATE_MM_S 15.0f /* 单侧修正最大变化速度mm/s */
#define BODY_ROLL_GAIN_S 0.8f /* 横滚误差转高度修正速度的积分增益，1/s */
#define BODY_ROLL_DEADBAND_DEG 0.15f /* 横滚死区度，进入后保持已学习高度差 */
#define BODY_ROLL_PERIOD_MS 10U /* 独立横滚任务采样及计算周期，毫秒 */
#define BODY_ROLL_IMU_TIMEOUT_MS 50U /* 与底盘一致的IMU数据有效时间，毫秒 */
#define BODY_ROLL_SAMPLE_TIMEOUT_MS (2U*BODY_ROLL_PERIOD_MS) /* 规划器接收横滚任务结果的有效时间，毫秒 */

typedef struct {
    uint32_t tick;
    float error_deg,rate_mm_s;
    bool valid;
} body_roll_sample_t;

static float body_roll_requested_rate(float error)
{
    if (fabsf(error)<=BODY_ROLL_DEADBAND_DEG) return 0.0f;
    /* 45度已超过速度饱和点，限制正切输入以保持大扰动时的补偿方向。 */
    const float bounded=body_level_clip(error,45.0f);
    return body_level_clip(BODY_ROLL_GAIN_S*.5f*BODY_LEVEL_WHEEL_TRACK_MM*
                          tanf(bounded*.01745329252f),BODY_ROLL_RATE_MM_S);
}

volatile uint32_t body_roll_active,body_roll_mask; /* active：四关节联动已就绪；mask：1待就绪、2车轮平衡未接管、4几何、8限速/跟随、16姿态样本无效 */
volatile float body_roll_diag[6]; /* 横滚度、单侧高度修正mm、限幅mm、任务请求速度mm/s、实际左右高度mm */
static float body_roll_base[4],body_roll_offset,body_roll_common_offset;
static unsigned body_roll_branch[4];
static void body_roll_reset(void){
    body_roll_active=0;body_roll_mask=1;body_roll_offset=0;body_roll_common_offset=0;
    body_pitch_offset = 0.0f;
    body_level_drive_wait = 0.0f;
    for (unsigned i = 0; i < 4; ++i) body_level_motion_diag[i] = 0.0f;
    for (unsigned i = 0; i < 4; ++i) body_pitch_diag[i] = 0.0f;
    for(unsigned i=0;i<6;i++)body_roll_diag[i]=0;
}
static bool body_roll_targets(const float base[4], const float previous[4],
    float delta, float common, float pitch_x, bool opening, float out[4])
{
    for(unsigned side=0;side<2;side++){
        unsigned a=side?3:0,b=side?2:1;float x,h,c[2][2];
        if(!leg_signed_pose(base[a],base[b],&x,&h))return false;
        const float height_offset=common+(side ? -delta : delta);
        if (height_offset==0.0f && pitch_x==0.0f) {
            out[a]=base[a];out[b]=base[b];
            continue;
        }
        h+=height_offset;
        x += pitch_x;
        if(h>DM_LEG_HEIGHT_CEILING_MM||!leg_height_candidates(x,h,c))return false;
        unsigned branch_a=dm_leg_opening_active ? leg_height_branch[a] : body_roll_branch[a];
        unsigned branch_b=dm_leg_opening_active ? leg_height_branch[b] : body_roll_branch[b];
        if (opening) {
            /* 折叠区按上一周期已下发的关节角选支，避免调平后的目标在两个逆解之间突跳。 */
            branch_a=fabsf(c[0][0]-previous[a])<=fabsf(c[0][1]-previous[a]) ? 0U : 1U;
            branch_b=fabsf(c[1][0]-previous[b])<=fabsf(c[1][1]-previous[b]) ? 0U : 1U;
        }
        out[a]=c[0][branch_a];
        out[b]=c[1][branch_b];
        float px,ph;
        if(!leg_signed_pose(out[a],out[b],&px,&ph)||fabsf(px-x)>.10f||fabsf(ph-h)>.10f)return false;
    }
    for(unsigned i=0;i<4;i++)if(!isfinite(out[i])||out[i]<dm_joint_command_min(i)||out[i]>dm_joint_config[i].maximum)return false;
    return true;
}
static bool body_roll_rejoin_fold(const float actual[4],float target[4],float dt,float budget)
{
    float folded[4],lh,rh;
    if (!leg_teach_targets(leg_teach_s,folded,&lh,&rh)) return false;
    float distance=0.0f;
    for (unsigned i=0;i<4U;++i) distance=fmaxf(distance,fabsf(folded[i]-target[i]));
    if (distance<=.000001f) return false;
    float x,old_lh,old_rh;
    if (!leg_signed_pose(target[0],target[1],&x,&old_lh) ||
        !leg_signed_pose(target[3],target[2],&x,&old_rh)) return false;
    /* 沿当前目标到已验证展开轨迹之间的短距离回接，逐步检验给定与反馈。 */
    float fraction=fminf(1.0f,.5f*budget/distance);
    for (unsigned attempt=0;attempt<8U;++attempt,fraction*=.5f) {
        float q[4];
        bool valid=true;
        for (unsigned i=0;i<4U;++i) {
            q[i]=target[i]+fraction*(folded[i]-target[i]);
            if (!isfinite(q[i]) || q[i]<dm_joint_command_min(i) || q[i]>dm_joint_config[i].maximum ||
                fabsf(q[i]-actual[i])>budget) valid=false;
        }
        if (!valid || !leg_signed_pose(q[0],q[1],&x,&lh) || !leg_signed_pose(q[3],q[2],&x,&rh) ||
            lh>DM_LEG_HEIGHT_CEILING_MM || rh>DM_LEG_HEIGHT_CEILING_MM ||
            fabsf(lh-old_lh)>BODY_ROLL_RATE_MM_S*dt || fabsf(rh-old_rh)>BODY_ROLL_RATE_MM_S*dt) continue;
        for (unsigned i=0;i<4U;++i) target[i]=body_roll_base[i]=q[i];
        body_roll_offset=body_roll_common_offset=body_pitch_offset=0.0f;
        body_roll_diag[1]=body_pitch_diag[1]=0.0f;
        return true;
    }
    return false;
}

static void body_roll_update(const float actual[4],float target[4],const body_roll_sample_t *sample,
    float pitch,float dt,bool balanced,bool pitch_enabled,float wheel_lean_deg,bool moving_level,
    int height_rc,bool allow_height)
{
    float x,lh,rh;
    if(!isfinite(wheel_lean_deg)||!isfinite(dt)||dt<=0||dt>.05f||!isfinite(pitch)||
       !leg_signed_pose(actual[0],actual[1],&x,&lh)||!leg_signed_pose(actual[3],actual[2],&x,&rh)){body_roll_mask=4;return;}
    const float error=sample->error_deg;
    const bool roll_allowed=balanced && sample->valid;
    dm_leg_teach_diag[7]=(float)height_rc;
    float pitch_error = (pitch - BODY_LEVEL_PITCH_ZERO_RAD) * 57.295779513f;
    body_pitch_diag[0] = pitch_error;
    body_pitch_diag[2] = 0.0f;
    body_pitch_diag[3] = BODY_PITCH_LIMIT_MM;
    body_roll_diag[0]=error;body_roll_diag[2]=BODY_ROLL_LIMIT_MM;
    body_roll_diag[3]=roll_allowed ? sample->rate_mm_s : 0.0f;
    body_roll_diag[4]=lh;body_roll_diag[5]=rh;
    if(!body_roll_active){
        if(!roll_allowed){body_roll_mask=sample->valid ? 1U : 16U;return;}
        for(unsigned i=0;i<4;i++)body_roll_base[i]=target[i];
        for (unsigned side=0;side<2;++side) {
            unsigned a=side?3U:0U,b=side?2U:1U;
            float h,c[2][2];
            if(!leg_signed_pose(target[a],target[b],&x,&h)||!leg_height_candidates(x,h,c)){body_roll_mask=4;return;}
            body_roll_branch[a]=fabsf(c[0][0]-target[a])<=fabsf(c[0][1]-target[a]) ? 0U : 1U;
            body_roll_branch[b]=fabsf(c[1][0]-target[b])<=fabsf(c[1][1]-target[b]) ? 0U : 1U;
        }
        float check[4];
        if(!body_roll_targets(body_roll_base,target,0.0f,0.0f,0.0f,false,check)){body_roll_mask=4;return;}
        for(unsigned i=0;i<4;i++)if(fabsf(check[i]-target[i])>.0001f){body_roll_mask=4;return;}
        body_roll_active=1;
    }
    const bool pitch_allowed=roll_allowed && pitch_enabled && fabsf(error)<=5.0f && fabsf(pitch_error)<=5.0f;
    float height_s=leg_teach_s;
    float height_fraction=0.0f;
    if (allow_height && leg_height_motion_ready && leg_height_range>0.0f && fabsf((float)height_rc)>80.0f) {
        float stick=body_level_clip((float)height_rc,660.0f);
        height_fraction=copysignf((fabsf(stick)-80.0f)/580.0f,stick);
        height_s=fmaxf(0.0f,fminf(1.0f,leg_height_requested_progress(leg_teach_s,height_fraction,dt)));
    }
    dm_leg_height_motion_diag[0]=(height_s-leg_teach_s)*leg_height_range/dt;
    dm_leg_height_motion_diag[1]=0.0f;
    dm_leg_height_motion_diag[2]=0.0f;
    dm_leg_height_motion_diag[3]=leg_height_range;
    dm_leg_height_limit_mask=allow_height ? 0U : 4U;
    for (unsigned i=0;i<4;++i)
        dm_leg_height_motion_diag[2]=fmaxf(dm_leg_height_motion_diag[2],fabsf(target[i]-actual[i]));
    const uint32_t roll_status=roll_allowed ? 0U : (sample->valid ? 2U : 16U);
    if (roll_status && height_s==leg_teach_s){body_roll_mask=roll_status;return;}

    pitch_error -= wheel_lean_deg;
    body_level_motion_diag[3] = pitch_error;
    const float rate=roll_allowed ? sample->rate_mm_s : 0.0f;
    float next=body_level_clip(body_roll_offset+rate*dt,BODY_ROLL_LIMIT_MM),q[4];
    /* 正俯仰时减小x，增大atan2(h,x)，用于将平衡姿态向负俯仰移动。
     * 实际轮式平衡继续使用关节反馈计算虚拟腿角。 */
    /* 低速直行时允许稍快的俯仰修正；仍需通过统一关节限速检查。 */
    float pitch_rate_limit = moving_level ? 1.5f : BODY_PITCH_RATE_MM_S;
    float pitch_rate = 0.0f;
    if (pitch_allowed && fabsf(pitch_error) > BODY_PITCH_DEADBAND_DEG) {
        float effective_error = pitch_error - copysignf(BODY_PITCH_DEADBAND_DEG, pitch_error);
        pitch_rate = body_level_clip(-BODY_PITCH_GAIN_S * 0.5f * (lh + rh) *
                                    tanf(effective_error * 0.01745329252f), pitch_rate_limit);
    }
    body_pitch_diag[2] = pitch_rate;
    float next_pitch = body_level_clip(body_pitch_offset + pitch_rate * dt, BODY_PITCH_LIMIT_MM);
    /* 平均腿高与差动调平生成同一组目标。超界时先尝试只调平，再缩小步长。 */
    const float desired_s=height_s, desired_roll=next, desired_pitch=next_pitch;
    float base[4], base_lh=0.0f, base_rh=0.0f;
    const unsigned height_reductions=BASIC_LEG_HEIGHT_CONTROL && desired_s!=leg_teach_s ?
        (dm_leg_opening_active ? 18U : 12U) : 7U;
    const float height_budget=DM_LEG_MANUAL_FOLLOW_BUDGET_RAD*fmaxf(.10f,fabsf(height_fraction));
    const bool in_fold=dm_leg_opening_active && leg_teach_s*leg_height_range<=dm_leg_opening_height_mm;
    float applied_roll,applied_pitch,applied_common;
    for (unsigned attempt=0;;++attempt) {
        const bool opening=dm_leg_opening_active && height_s*leg_height_range<=dm_leg_opening_height_mm;
        applied_pitch=next_pitch;
        const bool changing_height=height_s!=leg_teach_s;
        const bool base_ok=!changing_height || leg_teach_targets(height_s,base,&base_lh,&base_rh);
        body_roll_mask=4;
        if (base_ok) {
            const float *level_base=changing_height ? base : body_roll_base;
            const float roll_step=next-body_roll_offset;
            const bool folding_height=changing_height && in_fold;
            const unsigned options=folding_height ? 2U : (roll_step!=0.0f && !changing_height ? 3U : 1U);
            for (unsigned option=0;option<options;option++) {
                if (folding_height && option==1U) {
                    /* 联动逆解卡在折叠点时，按原调平速率释放一部分已积累补偿，给展开轨迹让出余量。 */
                    const float span=fabsf(body_roll_offset)+fabsf(body_roll_common_offset);
                    const float fraction=span>0.0f ? fmaxf(0.0f,1.0f-BODY_ROLL_RATE_MM_S*dt/span) : 0.0f;
                    applied_roll=body_roll_offset*fraction;
                    applied_common=body_roll_common_offset*fraction;
                    applied_pitch=body_pitch_offset-body_level_clip(body_pitch_offset,pitch_rate_limit*dt);
                }else{
                    /* 优先保持平均腿高。某侧不可达时，试探只改变另一侧的联动方案。 */
                    const float step=option==0U ? roll_step : .5f*roll_step;
                    applied_roll=body_roll_offset+step;
                    float common=body_level_clip(body_roll_common_offset,fabsf(applied_roll));
                    if (option!=0U) common+=(option==1U ? 1.0f : -1.0f)*fabsf(step);
                    applied_common=body_level_clip(common,fabsf(applied_roll));
                }
                const float side_step=fabsf(applied_roll-body_roll_offset)+fabsf(applied_common-body_roll_common_offset);
                if (side_step>BODY_ROLL_RATE_MM_S*dt+.00001f) continue;
                if (!body_roll_targets(level_base,target,applied_roll,applied_common,applied_pitch,opening,q)) continue;
                body_roll_mask=0;
                const bool manual_step=BASIC_LEG_HEIGHT_CONTROL && changing_height;
                const float follow_budget=manual_step ? height_budget : DM_LEG_FOLLOW_BUDGET_RAD;
                for(unsigned i=0;i<4;i++){
                    if(!isfinite(actual[i])||(!manual_step && fabsf(q[i]-target[i])>.20f*dt+.000001f)||
                        fabsf(q[i]-actual[i])>follow_budget){body_roll_mask=8;break;}
                }
                if(body_roll_mask==0U)break;
            }
            if(body_roll_mask==0U)break;
        }
        if (attempt==height_reductions && in_fold && desired_s!=leg_teach_s &&
            body_roll_rejoin_fold(actual,target,dt,fminf(height_budget,DM_LEG_FOLLOW_BUDGET_RAD))) {
            dm_leg_height_limit_mask|=1U;
            return;
        }
        if (attempt>=height_reductions+7U) {
            if (desired_s!=leg_teach_s) dm_leg_height_limit_mask|=body_roll_mask==8U ? 2U : 1U;
            return;
        }
        /* 缩小联动步长后仍不可达，再单独尝试调平。 */
        unsigned reduction=attempt<height_reductions ? attempt+1U : attempt-height_reductions;
        float scale=1.0f/(float)(1U<<reduction);
        height_s=attempt<height_reductions ? leg_teach_s+scale*(desired_s-leg_teach_s) : leg_teach_s;
        next=body_roll_offset+scale*(desired_roll-body_roll_offset);
        next_pitch=body_pitch_offset+scale*(desired_pitch-body_pitch_offset);
    }
    if (height_s!=leg_teach_s) {
        for(unsigned i=0;i<4;i++)body_roll_base[i]=base[i];
        dm_leg_height_motion_diag[1]=(height_s-leg_teach_s)*leg_height_range/dt;
        leg_teach_s=height_s;
        dm_leg_teach_diag[0]=height_s;
        dm_leg_teach_diag[1]=base_lh;
        dm_leg_teach_diag[2]=base_rh;
    }
    if (height_s!=desired_s) dm_leg_height_limit_mask|=1U;
    dm_leg_teach_diag[3]=lh;
    dm_leg_teach_diag[4]=rh;
    for(unsigned i=0;i<4;i++)target[i]=q[i];
    body_pitch_offset=applied_pitch;
    body_pitch_diag[1]=applied_pitch;
    body_roll_offset=applied_roll;
    body_roll_diag[1]=applied_roll;
    body_roll_common_offset=applied_common;
    body_roll_mask=roll_status;
}
#endif
