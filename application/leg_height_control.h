#ifndef LEG_HEIGHT_CONTROL_H
#define LEG_HEIGHT_CONTROL_H
/* Grounded leg-only pilot. Signed FK and fixed assembly-branch IK.
 * Preserve wheel horizontal coordinates; equal height offset on both sides.
 * Reader telemetry names retain the previous pilot layout. */
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
volatile uint32_t dm_leg_teach_phase; /* 调腿状态：0未准备，1捕获起点，2运行调腿，3停止，4仅持位且调腿不可用 */
volatile float dm_leg_teach_diag[8]; /* 索引0归一化进度；1/2左右目标高mm；3/4左右实高mm；5/6左右起点高mm；7遥控量 */
volatile uint32_t dm_leg_height_limit_mask; /* 本周期限速位：1关节速度，2跟随误差预算，4静稳未通过 */
volatile float dm_leg_height_motion_diag[4]; /* 请求速度mm/s、实际目标变化速度mm/s、最大跟随误差rad、可用行程mm */
static float leg_teach_base[4],leg_teach_s; /* 四关节起点角rad；归一化调腿进度0至1，松杆保持 */
static float leg_height_x[2],leg_height_base[2],leg_height_range; /* 左右轮轴固定水平坐标mm、左右起点高度mm、共同调节行程mm；不是离地高度 */
volatile uint32_t dm_leg_height_block_reason; /* 调腿阻断原因：0可用，1剩余行程不足5mm，2未来轨迹无效或关节超限；不代替整车停止原因 */
static bool leg_height_motion_ready; /* 完整调腿轨迹通过检查才允许移动，否则保持捕获角 */
#define LEG_HEIGHT_OPENING_MM 0.50f /* 近折叠姿态连续展开过渡高度，mm；不允许先向下探 */
#define LEG_HEIGHT_OPENING_MAX_RAD 0.15f /* 过渡单关节最大增量rad；不得反向或扩大软件限位 */
volatile uint32_t dm_leg_opening_active; /* 本轮使用连续展开路径标志；松杆不自动完成路径 */
#define LEG_HEIGHT_OPENING_X_TOL_MM 0.15f /* 仅0.5mm展开过渡段允许的轮轴前后偏移mm；普通段仍为0.10mm，不改变机械关节限位 */
volatile float dm_leg_opening_bend[2]; /* 左右过渡曲线弯曲系数rad，自动寻找单调增高路径，端点不变 */
#define LEG_HEIGHT_EXTENDED_OPENING_MM 2.0f /* 更深折叠姿态的连续展开高度mm，只在原路径不通过时使用 */
#define LEG_HEIGHT_EXTENDED_MAX_RAD 0.45f /* 扩展过渡段单关节总位移上限rad，不改变0.20rad/s速度约束 */
#define LEG_HEIGHT_EXTENDED_X_TOL_MM 1.50f /* 仅扩展过渡段轮轴前后偏移上限mm；普通升降仍为0.10mm */
volatile uint32_t dm_leg_opening_strategy; /* 0原0.5mm过渡，1扩展2mm独立关节节奏 */
volatile float dm_leg_opening_height_mm=LEG_HEIGHT_OPENING_MM;
volatile float dm_leg_opening_x_tolerance_mm=LEG_HEIGHT_OPENING_X_TOL_MM;
volatile float dm_leg_opening_shape[4]; /* 各关节过渡曲线，正负1以内为二次系数，3/4为单调三/四次快起曲线 */
static float leg_height_opening_q[4]; /* 展开过渡终点关节角rad */
static unsigned leg_height_branch[4]; /* 各关节逆解装配分支，0或1，运行中不切换 */
static bool leg_signed_pose(float a,float b,float *x,float *h) /* a/b：同侧两关节角rad；x/h：输出相对上电机中点的轮轴水平位置/高度mm */
{
    float p1=3.490658504f-a,p4=b-.3490658504f; /* 机构角换算：3.490658504为200度，0.3490658504为20度，均用弧度 */
    float A=576.0f*(200.0f+150.0f*(cosf(p4)-cosf(p1))); /* 576为两倍下杆长；200为轴距；150为上杆长，长度单位mm */
    float B=86400.0f*(sinf(p4)-sinf(p1)); /* 86400为2乘288乘150，五连杆闭链几何中间量 */
    float C=(A*A+B*B)/(4.0f*288.0f*288.0f); /* 288为下杆长mm，C与A/B组成闭链求解方程 */
    float D=A*A+B*B-C*C; /* 闭链判别式，负数表示该关节姿态无实数几何解 */
    if(!isfinite(D)||D<0)return false;
    float p2=2.0f*atan2f(B+sqrtf(D),A+C); /* 闭链选定装配分支的下连杆角，rad */
    *x=150.0f*cosf(p1)+288.0f*cosf(p2)-100.0f; /* 150/288分别为上/下杆长mm；减100将原点移到两电机中点 */
    *h=150.0f*sinf(p1)+288.0f*sinf(p2); /* 轮轴相对电机轴心连线的有符号高度，mm */
    return isfinite(*x)&&isfinite(*h)&&*h>90.0f&&*h<DM_LEG_GEOMETRY_MAX_MM; /* 几何求解检查窗口90至180mm；目标上限175mm，不代表机械行程已实测 */
}

static bool leg_height_acos(float v,float *out) /* v：余弦值；out：反余弦角输出rad */
{
    if(!isfinite(v)||v < -1.00001f || v > 1.00001f)return false; /* 反余弦定义域允许1e-5浮点误差，超过则拒绝 */
    if(v<-1)v=-1;if(v>1)v=1;*out=acosf(v);return true; /* 将容许误差内余弦值夹到正负1，避免反余弦产生非数 */
}
static bool leg_height_candidates(float x,float h,float out[2][2]) /* x/h：目标轮轴坐标mm；out：两个关节各自两个装配分支的角度rad */
{
    float da=hypotf(x+100.0f,h),db=hypotf(100.0f-x,h),aa,ab; /* 左右电机轴到轮轴距离mm；100为半轴距 */
    if(h<=0 || da<1 || db<1 || /* 排除非正高度及小于1mm的退化距离 */
       !leg_height_acos((22500.0f+da*da-82944.0f)/(300.0f*da),&aa)|| /* 22500=150平方，82944=288平方，300=2乘150，余弦定理求关节角 */
       !leg_height_acos((22500.0f+db*db-82944.0f)/(300.0f*db),&ab))return false; /* 另一电机侧余弦定理；长度单位mm */
    for(unsigned b=0;b<2;b++){
        float sign=b ? -1.0f : 1.0f; /* 装配分支符号，0分支为正，1分支为负 */
        float qa=3.490658504f-atan2f(h,x+100.0f)-sign*aa; /* 第一关节逆解rad，200度为机构坐标偏置 */
        float qb=3.490658504f-atan2f(h,100.0f-x)-sign*ab; /* 第二关节逆解rad，100为半轴距mm */
        out[0][b]=atan2f(sinf(qa),cosf(qa));out[1][b]=atan2f(sinf(qb),cosf(qb)); /* 将两关节候选角归一化到负π至正π，避免整圈跳变 */
    }
    return true;
}
/* 扩展过渡中，3 和 4 表示单调的前段快、后段缓曲线。 */
static float leg_height_opening_fraction(float t,float shape)
{
    if (shape<=1.0f) return t+shape*t*(1.0f-t);
    float remaining=1.0f-t;
    float cubic=remaining*remaining*remaining;
    return 1.0f-(shape>=4.0f ? cubic*remaining : cubic);
}

static void leg_height_opening_angles(unsigned side,float t,float *qa,float *qb)
{
    unsigned ia=side ? 3U : 0U,ib=side ? 2U : 1U;
    if(dm_leg_opening_strategy==1U){
        *qa=leg_teach_base[ia]+(leg_height_opening_q[ia]-leg_teach_base[ia])*leg_height_opening_fraction(t,dm_leg_opening_shape[ia]);
        *qb=leg_teach_base[ib]+(leg_height_opening_q[ib]-leg_teach_base[ib])*leg_height_opening_fraction(t,dm_leg_opening_shape[ib]);
        return;
    }
    float bend=dm_leg_opening_bend[side]*t*(1.0f-t); /* 二次过渡项，起点和终点均为0，不跳变 */
    *qa=leg_teach_base[ia]+t*(leg_height_opening_q[ia]-leg_teach_base[ia])+bend;
    *qb=leg_teach_base[ib]+t*(leg_height_opening_q[ib]-leg_teach_base[ib])-bend;
}
static bool leg_teach_targets(float s,float out[4],float *lh,float *rh) /* s：0至1共同调腿进度；out：四关节目标rad；lh/rh：左右目标高度mm */
{
    if(!isfinite(s)||s<0||s>1)return false;
    for(unsigned side=0;side<2;side++){
        unsigned ia=side ? 3U : 0U,ib=side ? 2U : 1U; /* 左侧用电机1/2；右侧按电机4/3顺序输入同一几何模型 */
        float h=leg_height_base[side]+leg_height_range*s,c[2][2]; /* 目标高=各侧捕获起点高+共同调节增量，mm */
        if(dm_leg_opening_active && leg_height_range*s<=dm_leg_opening_height_mm){
            float lo=0,hi=1;
            for(unsigned n=0;n<16;n++){ /* 沿已预检的关节直线路径，二分求对应高度；保持两侧高度增量一致 */
                float t=(lo+hi)*.5f,px,ph;
                float qa,qb;leg_height_opening_angles(side,t,&qa,&qb);
                if(!leg_signed_pose(qa,qb,&px,&ph))return false;
                if(ph<h)lo=t;else hi=t;
            }
            float t=s==0 ? 0.0f : (lo+hi)*.5f;
            leg_height_opening_angles(side,t,&out[ia],&out[ib]);
        }else{
            if(!leg_height_candidates(leg_height_x[side],h,c))return false;
            out[ia]=s==0 ? leg_teach_base[ia] : c[0][leg_height_branch[ia]]; /* 起点严格保留实测角，不跳变 */
            out[ib]=s==0 ? leg_teach_base[ib] : c[1][leg_height_branch[ib]];
        }
        float px,ph;
        float x_tolerance=(dm_leg_opening_active && leg_height_range*s<=dm_leg_opening_height_mm) ? dm_leg_opening_x_tolerance_mm : .10f;
        if(!leg_signed_pose(out[ia],out[ib],&px,&ph)||fabsf(px-leg_height_x[side])>x_tolerance||fabsf(ph-h)>.10f)return false; /* 逆解回代校验：水平及高度误差各不得超过0.10mm */
        if(side)*rh=ph;else *lh=ph;
    }
    for(unsigned i=0;i<4;i++)if(!isfinite(out[i])||out[i]<dm_joint_command_min(i)||out[i]>dm_joint_config[i].maximum)return false; /* 四关节目标均须为有限数且在软件关节界限内 */
    return true;
}
static bool leg_height_opening_prepare_legacy(void)
{
    for(unsigned side=0;side<2;side++){
        unsigned ia=side ? 3U : 0U,ib=side ? 2U : 1U;
        float c[2][2],previous=leg_height_base[side];
        if(previous<94.0f||previous>96.0f)return false; /* 只用于模型近折叠区域，不对普通姿态强行改分支 */
        if(!leg_height_candidates(leg_height_x[side],previous+LEG_HEIGHT_OPENING_MM,c))return false;
        leg_height_opening_q[ia]=c[0][0];leg_height_opening_q[ib]=c[1][0];
        unsigned indices[2]={ia,ib};
        for(unsigned k=0;k<2;k++){
            unsigned i=indices[k];float delta=leg_height_opening_q[i]-leg_teach_base[i];
            if(!isfinite(delta)||delta<0||delta>LEG_HEIGHT_OPENING_MAX_RAD||
               leg_height_opening_q[i]<dm_joint_command_min(i)||leg_height_opening_q[i]>dm_joint_config[i].maximum)return false;
        }
        bool found=false;
        float da=leg_height_opening_q[ia]-leg_teach_base[ia],db=leg_height_opening_q[ib]-leg_teach_base[ib];
        for(unsigned candidate=0;candidate<=20;candidate++){ /* 先试原直线路径，再按0.005rad步距试正负弯曲，最大正负0.05rad */
            float bend=candidate==0 ? 0.0f : ((candidate+1U)/2U)*.005f*(candidate&1U ? -1.0f : 1.0f);
            if(fabsf(bend)>fminf(da,db))continue; /* 保证两个关节沿原方向单调展开，不反向探机械极限 */
            dm_leg_opening_bend[side]=bend;
            previous=leg_height_base[side];bool valid=true;
            for(unsigned n=0;n<=128;n++){
                float t=n/128.0f,qa,qb,x,h;leg_height_opening_angles(side,t,&qa,&qb);
                if(!leg_signed_pose(qa,qb,&x,&h)||h<leg_height_base[side]-.0002f||h<previous-.0002f||
                   (n==1U && h<leg_height_base[side]+.00003f)|| /* 首段必须实际增高，避免近平坦下探段让高度二分卡在起点 */
                   fabsf(x-leg_height_x[side])>LEG_HEIGHT_OPENING_X_TOL_MM||
                   qa<dm_joint_command_min(ia)||qa>dm_joint_config[ia].maximum||
                   qb<dm_joint_command_min(ib)||qb>dm_joint_config[ib].maximum){valid=false;break;}
                previous=h;
            }
            if(valid){found=true;break;}
        }
        if(!found)return false; /* 找不到不下探的路径仍保持V36只持位，不强行开放升降 */
    }
    for(unsigned i=0;i<4;i++)leg_height_branch[i]=0;
    dm_leg_opening_active=1;return true;
}
static bool leg_height_opening_prepare_extended(void)
{
    for(unsigned side=0;side<2;side++){
        unsigned ia=side ? 3U : 0U,ib=side ? 2U : 1U;
        float base=leg_height_base[side],c[2][2];
        /* 两侧可能只有一侧接近折叠，另一侧也需走同高度增量的过渡。 */
        if(base<94.0f||leg_height_range<LEG_HEIGHT_EXTENDED_OPENING_MM)return false;
        if(!leg_height_candidates(leg_height_x[side],base+LEG_HEIGHT_EXTENDED_OPENING_MM,c))return false;
        leg_height_opening_q[ia]=c[0][0];leg_height_opening_q[ib]=c[1][0];
        float da=leg_height_opening_q[ia]-leg_teach_base[ia],db=leg_height_opening_q[ib]-leg_teach_base[ib];
        if(!isfinite(da)||!isfinite(db)||da<0||db<0||da>LEG_HEIGHT_EXTENDED_MAX_RAD||db>LEG_HEIGHT_EXTENDED_MAX_RAD)return false;
        static const float shapes[]={-1.0f,-.75f,-.5f,-.375f,-.25f,0.0f,.25f,.375f,.5f,.75f,1.0f,3.0f,4.0f};
        bool found=false;float best=LEG_HEIGHT_EXTENDED_X_TOL_MM,best_a=0,best_b=0;
        for(unsigned a=0;a<sizeof(shapes)/sizeof(shapes[0]);a++)for(unsigned b=0;b<sizeof(shapes)/sizeof(shapes[0]);b++){
            dm_leg_opening_shape[ia]=shapes[a];dm_leg_opening_shape[ib]=shapes[b];
            bool valid=true;float previous=base,peak_x=0;
            for(unsigned n=0;n<=256;n++){
                float qa,qb,x,h;leg_height_opening_angles(side,n/256.0f,&qa,&qb);
                if(!leg_signed_pose(qa,qb,&x,&h)||h<base-.0002f||h<previous-.0002f||
                   (n>0U && h<previous+.00010f)|| /* 排除近水平段，避免浮点高度反解在微小增量处停滞 */
                   (n==1U&&h<base+.00003f)||qa<dm_joint_command_min(ia)||qa>dm_joint_config[ia].maximum||
                   qb<dm_joint_command_min(ib)||qb>dm_joint_config[ib].maximum){valid=false;break;}
                float dx=fabsf(x-leg_height_x[side]);if(dx>peak_x)peak_x=dx;
                if(peak_x>best){valid=false;break;}previous=h;
            }
            if(valid){found=true;best=peak_x;best_a=shapes[a];best_b=shapes[b];}
        }
        if(!found)return false;
        dm_leg_opening_shape[ia]=best_a;dm_leg_opening_shape[ib]=best_b;
    }
    for(unsigned i=0;i<4;i++)leg_height_branch[i]=0;
    dm_leg_opening_active=1;return true;
}
static bool leg_height_opening_prepare(void)
{
    dm_leg_opening_strategy=0;dm_leg_opening_height_mm=LEG_HEIGHT_OPENING_MM;dm_leg_opening_x_tolerance_mm=LEG_HEIGHT_OPENING_X_TOL_MM;
    if(leg_height_opening_prepare_legacy())return true; /* 保留已验证起点的原展开路径 */
    dm_leg_opening_strategy=1;dm_leg_opening_height_mm=LEG_HEIGHT_EXTENDED_OPENING_MM;dm_leg_opening_x_tolerance_mm=LEG_HEIGHT_EXTENDED_X_TOL_MM;
    return leg_height_opening_prepare_extended(); /* 所有几何与关节检查通过才开放，不会在使能时自动执行 */
}
static bool leg_height_path_valid(void)
{
    float out[4],lh,rh;
    for(unsigned n=0;n<=200;n++)if(!leg_teach_targets(n/200.0f,out,&lh,&rh))return false; /* 完整行程201点校验，仍保留所有角限位与几何回代检查 */
    return true;
}
static bool leg_teach_hold_only(uint32_t reason)
{
    dm_leg_height_block_reason=reason;
    leg_height_motion_ready=false;leg_height_range=0;dm_leg_opening_active=0;
#if BASIC_LEG_HEIGHT_CONTROL
    /* 当前姿态已经通过关节、几何和逆解一致性检查；未来调腿轨迹不合法时，仅保持该姿态。 */
    dm_leg_teach_phase=4;return true;
#else
    /* 独立腿部试验仍须完整轨迹有效，不能把持位当作调腿成功。 */
    return false;
#endif
}
static bool leg_teach_prepare(const float q[4]) /* q：本次启动捕获的四个机构关节角rad */
{
    dm_leg_teach_phase=0;leg_teach_s=0;leg_height_motion_ready=false;dm_leg_height_block_reason=0;dm_leg_opening_active=0;dm_leg_opening_bend[0]=dm_leg_opening_bend[1]=0;
    for(unsigned i=0;i<4;i++){
        if(!isfinite(q[i])||q[i]<dm_joint_command_min(i)||q[i]>dm_joint_config[i].maximum)return false;
        leg_teach_base[i]=q[i];
    }
    for(unsigned side=0;side<2;side++){
        unsigned ia=side ? 3U : 0U,ib=side ? 2U : 1U; /* 左侧用电机1/2；右侧按电机4/3顺序输入同一几何模型 */
        float x,h,c[2][2];
        if(!leg_signed_pose(q[ia],q[ib],&x,&h)||fabsf(x)>25||h<94||h>DM_LEG_HEIGHT_CEILING_MM)return false; /* 起点水平偏移不超过25mm，高度94至175mm；允许在升高后持位重启 */
        if(!leg_height_candidates(x,h,c))return false;
        leg_height_x[side]=x;leg_height_base[side]=h;
        leg_height_branch[ia]=fabsf(c[0][0]-q[ia])<=fabsf(c[0][1]-q[ia]) ? 0U : 1U; /* 选择与捕获关节角最近的装配分支，保持机构连续 */
        leg_height_branch[ib]=fabsf(c[1][0]-q[ib])<=fabsf(c[1][1]-q[ib]) ? 0U : 1U; /* 另一关节同样固定为最近分支 */
        if(fabsf(c[0][leg_height_branch[ia]]-q[ia])>.002f||fabsf(c[1][leg_height_branch[ib]]-q[ib])>.002f)return false;
    }
    if(fabsf(leg_height_base[0]-leg_height_base[1])>5)return false; /* 起点左右高度差最多5mm */
    leg_height_range=fminf(DM_LEG_MAX_DELTA_MM,fminf(DM_LEG_HEIGHT_CEILING_MM-leg_height_base[0],DM_LEG_HEIGHT_CEILING_MM-leg_height_base[1])); /* V41共同调节行程最多80mm，两侧高度均不超175mm */
    dm_leg_teach_diag[0]=0;dm_leg_teach_diag[1]=dm_leg_teach_diag[3]=dm_leg_teach_diag[5]=leg_height_base[0];
    dm_leg_teach_diag[2]=dm_leg_teach_diag[4]=dm_leg_teach_diag[6]=leg_height_base[1];dm_leg_teach_diag[7]=0;
    if(leg_height_range<5)return leg_teach_hold_only(1); /* 剩余行程不足5mm只禁止调腿，当前合法姿态仍可持位启动平衡 */
    if(!leg_height_path_valid()){
        if(!leg_height_opening_prepare()||!leg_height_path_valid())return leg_teach_hold_only(2); /* 仅连续展开及完整路径都通过时开放调腿，否则退回V36仅持位 */
    }
    leg_height_motion_ready=true;dm_leg_teach_phase=1;return true;
}
/* 手动升降向该方向可达端点请求；实际步长按反馈预算裁剪。 */
static float leg_height_requested_progress(float progress,float stick,float dt)
{
#if BASIC_LEG_HEIGHT_CONTROL
    (void)dt;
    if (stick>0.0f) return 1.0f;
    if (stick<0.0f) return 0.0f;
    return progress;
#else
    return progress+stick*DM_LEG_HEIGHT_RATE_MM_S*dt/leg_height_range;
#endif
}

static bool leg_teach_update(int rc,float dt,bool settled,const float actual[4],float out[4]) /* rc：腿长遥控量；dt：周期秒；settled：是否允许调腿；actual/out：实测/目标四关节角rad */
{
    if(!isfinite(dt)||dt<=0||dt>.05f)return false; /* 更新周期必须大于0且不超过0.05秒 */
    dm_leg_height_limit_mask=settled ? 0U : 4U;
    dm_leg_height_motion_diag[0]=0;dm_leg_height_motion_diag[1]=0;
    dm_leg_height_motion_diag[2]=0;dm_leg_height_motion_diag[3]=leg_height_range;
    if(!leg_height_motion_ready){
        if(!dm_leg_height_block_reason)return false; /* 尚未成功捕获起点时禁止任何输出 */
        for(unsigned i=0;i<4;i++){
            if(!isfinite(actual[i])||actual[i]<dm_joint_feedback_min(i)||actual[i]>dm_joint_config[i].maximum)return false;
        }
        float x,al,ar;
        if(!leg_signed_pose(actual[0],actual[1],&x,&al)||!leg_signed_pose(actual[3],actual[2],&x,&ar))return false;
        for(unsigned i=0;i<4;i++)out[i]=leg_teach_base[i]; /* 任意腿长杆输入均保持原捕获角，禁止尝试无效轨迹 */
        dm_leg_teach_diag[3]=al;dm_leg_teach_diag[4]=ar;dm_leg_teach_diag[7]=(float)rc;
        dm_leg_teach_phase=4;return true;
    }
    if(rc>660)rc=660;if(rc<-660)rc=-660; /* 遥控原始输入夹到正负660 */
    float u=(rc>80||rc<-80) ? copysignf((fabsf((float)rc)-80)/580.0f,(float)rc) : 0; /* 腿长遥控死区80；剩余580量程归一化到正负1 */
    float next=leg_teach_s,previous[4],lh,rh; /* next为候选进度；previous为当前四关节目标rad；lh/rh为高度mm */
    if(!leg_teach_targets(next,previous,&lh,&rh))return false;
    const float follow_budget=BASIC_LEG_HEIGHT_CONTROL ?
        DM_LEG_MANUAL_FOLLOW_BUDGET_RAD*fmaxf(.10f,fabsf(u)) : DM_LEG_FOLLOW_BUDGET_RAD;
    bool following=true;
    for(unsigned i=0;i<4;i++){
        if(!isfinite(actual[i])||actual[i]<dm_joint_feedback_min(i)||actual[i]>dm_joint_config[i].maximum)return false;
        float e=fabsf(previous[i]-actual[i]);
        if(e>dm_leg_height_motion_diag[2])dm_leg_height_motion_diag[2]=e;
        if(e>=follow_budget)following=false;
    }
    float desired=fmaxf(0.0f,fminf(1.0f,leg_height_requested_progress(next,u,dt)));
    dm_leg_height_motion_diag[0]=(desired-next)*leg_height_range/dt;
    if(!following)dm_leg_height_limit_mask|=2U;
    if(settled && following && desired!=next){
        float trial[4],tl,tr;
        if(!leg_teach_targets(desired,trial,&tl,&tr))return false;
        bool limited=false;
        for(unsigned i=0;i<4;i++){
            if(!BASIC_LEG_HEIGHT_CONTROL && fabsf(trial[i]-previous[i])>.20f*dt){limited=true;dm_leg_height_limit_mask|=1U;}
            if(fabsf(trial[i]-actual[i])>follow_budget){limited=true;dm_leg_height_limit_mask|=2U;} /* 电机未跟上时限制目标继续领先 */
        }
        if(limited){
            float lo=0,hi=1; /* 本周期关节步长缩放系数的二分上下界 */
            for(unsigned n=0;n<16;n++){ /* 二分16次寻找所有关节均满足限速的最大步长 */
                float f=(lo+hi)*.5f; /* 二分中点缩放系数，无单位 */
                if(!leg_teach_targets(next+(desired-next)*f,trial,&tl,&tr))return false;
                bool ok=true;
                for(unsigned i=0;i<4;i++)if((!BASIC_LEG_HEIGHT_CONTROL && fabsf(trial[i]-previous[i])>.20f*dt)||fabsf(trial[i]-actual[i])>follow_budget)ok=false;
                if(ok)lo=f;else hi=f;
            }
            next+=(desired-next)*lo;
        }else next=desired;
    }
    float al,ar,x;
    if(!leg_teach_targets(next,out,&lh,&rh)||!leg_signed_pose(actual[0],actual[1],&x,&al)||
       !leg_signed_pose(actual[3],actual[2],&x,&ar))return false;
    dm_leg_height_motion_diag[1]=(next-leg_teach_s)*leg_height_range/dt; /* 实际规划的腿高目标速度，mm/s，不是电机反馈实测速度 */
    leg_teach_s=next;dm_leg_teach_phase=2;
    dm_leg_teach_diag[0]=next;dm_leg_teach_diag[1]=lh;dm_leg_teach_diag[2]=rh;
    dm_leg_teach_diag[3]=al;dm_leg_teach_diag[4]=ar;dm_leg_teach_diag[7]=(float)rc;
    return true;
}
#endif
