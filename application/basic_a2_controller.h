#ifndef BASIC_A2_CONTROLLER_H
#define BASIC_A2_CONTROLLER_H
/* One owner computes and transmits A2 wheel speed. Gains have speed units. */
extern volatile uint8_t INS_calibration_state,basic_pro_leg_stop_request;
extern volatile uint32_t INS_sample_count,INS_sample_tick,leg_bench_not_ready_mask;
extern volatile uint8_t wheel_diag_raw[2][7][8];
volatile uint8_t basic_pro_state;
volatile uint32_t basic_pro_stop_reason,basic_pro_stop_tick,basic_pro_wait_mask;
volatile uint32_t basic_pro_run_started,basic_pro_run_count,basic_pro_leg_exit_mask;
volatile float basic_pro_diag[16],basic_pro_stop_diag[16];
volatile uint8_t basic_pro_stop_status[2][8];
volatile float basic_pro_neutral_deg=BASIC_PRO_NEUTRAL_DEG;
volatile float basic_a2_diag[8]; /* balance request/applied, drive applied, common, left/right dps, restore fault, run ms */
volatile uint8_t basic_a2_restore_fault;
static bool basic_a2_armed,basic_a2_fast;
static uint32_t basic_a2_last,basic_a2_fast_tick,basic_a2_restore_tick;
static float basic_a2_drive,basic_a2_trim,basic_a2_heading;
static float basic_a2_clip(float x,float lo,float hi){return x<lo?lo:(x>hi?hi:x);}
static void basic_a2_reset(void){basic_a2_drive=0;basic_a2_fast=false;}
static bool basic_a2_close(void)
{
    bool a=send_9025motor_off_command(1),b=send_9025motor_off_command(3);
    bool restored=wheel_basic_speed_restore();
    basic_a2_restore_fault=!(a && b && restored);
    basic_a2_diag[6]=basic_a2_restore_fault;
    return !basic_a2_restore_fault;
}
static void basic_a2_stop(uint32_t reason)
{
    basic_pro_stop_reason=reason;basic_pro_stop_tick=HAL_GetTick();
    basic_pro_leg_exit_mask=leg_bench_not_ready_mask;
    for(unsigned j=0;j<16;j++)basic_pro_stop_diag[j]=basic_pro_diag[j];
    for(unsigned i=0;i<2;i++)for(unsigned j=0;j<8;j++)basic_pro_stop_status[i][j]=wheel_diag_raw[i][1][j];
    basic_pro_leg_stop_request=1;basic_a2_armed=false;
    basic_pro_state=reason==1U?0U:3U;
    if(!basic_a2_close()){basic_a2_restore_fault=1;basic_pro_state=3;}
    wheel_basic_trace_freeze();basic_a2_reset();
}
static void basic_pro_tick(chassis_move_t *move)
{
    uint32_t now=HAL_GetTick();const RC_ctrl_t *rc=move->chassis_RC;
    bool online=remote_control_is_online()!=0;
    if(online && rc->rc.s[1]==1U){
        if(basic_pro_state==2U)basic_a2_stop(1);
        if(basic_a2_restore_fault){
            if((uint32_t)(now-basic_a2_restore_tick)>=500U){
                basic_a2_restore_tick=now;basic_a2_close();
            }
            if(basic_a2_restore_fault){basic_pro_state=3;basic_a2_armed=false;return;}
        }
        basic_pro_leg_stop_request=0;basic_a2_armed=true;basic_pro_state=0;
        basic_a2_reset();basic_a2_last=now;wheel_feedback_monitor_tick();return;
    }
    if(!online || rc->rc.s[1]!=3U){
        if(basic_pro_state==2U)basic_a2_stop(online?1U:2U);
        basic_a2_armed=false;basic_a2_last=now;wheel_feedback_monitor_tick();return;
    }
    if(basic_pro_state==3U || !basic_a2_armed){wheel_feedback_monitor_tick();return;}
    uint32_t wait=0;
    if(INS_calibration_state!=2U || !INS_sample_count || (uint32_t)(now-INS_sample_tick)>50U)wait|=1U;
    if(!leg_wheel_bench_ready())wait|=2U;
    if(!wheel_control_feedback_ready())wait|=4U;
    float angle=*move->carangle*57.295779513f;
    float rate=move->chassis_gyro_data[1]*57.295779513f;
    float roll=move->chassis_INS_angle[2]*57.295779513f;
    float yaw=move->chassis_INS_angle[0],yaw_rate=move->chassis_gyro_data[2]*57.295779513f;
    if(!isfinite(angle)||!isfinite(rate)||!isfinite(roll)||!isfinite(yaw)||!isfinite(yaw_rate))wait|=8U;
    uint32_t elapsed=now-basic_a2_last;
    float dt=elapsed>0U && elapsed<=50U ? elapsed*.001f:.01f;
    float trim=basic_a2_clip((float)rc->rc.ch[4]/660.0f,-1,1)*BASIC_PRO_MAX_TRIM_DEG;
    basic_a2_trim+=basic_a2_clip(trim-basic_a2_trim,-dt,dt);
    float neutral=basic_pro_neutral_deg+basic_a2_trim;
    if(!isfinite(neutral))wait|=8U;
    if(fabsf(angle-neutral)>12.0f || fabsf(roll)>10.0f)wait|=16U;
    basic_pro_wait_mask=wait;
    basic_pro_diag[0]=angle;basic_pro_diag[1]=neutral;basic_pro_diag[2]=angle-neutral;
    basic_pro_diag[3]=rate;basic_pro_diag[10]=roll;
    if(wait){
        if(basic_pro_state==2U)basic_a2_stop((wait&1U)?5U:((wait&8U)?6U:((wait&16U)?7U:((wait&2U)?3U:4U))));
        else{basic_pro_state=1;wheel_feedback_monitor_tick();}
        basic_a2_last=now;return;
    }
    int ls=move->motomeasure1->speed_rpm,rs=move->motomeasure2->speed_rpm;
    if(basic_pro_state!=2U){
        if(fabsf(angle-neutral)>3.0f || fabsf(rate)>8.6f || ls>10||ls<-10||rs>10||rs<-10){
            basic_pro_state=1;basic_pro_wait_mask|=32U;wheel_feedback_monitor_tick();return;
        }
        wheel_basic_trace_begin();
        bool ok=wheel_basic_speed_prepare();
        if(ok){
            angle=*move->carangle*57.295779513f;
            rate=move->chassis_gyro_data[1]*57.295779513f;
            roll=move->chassis_INS_angle[2]*57.295779513f;
            yaw=move->chassis_INS_angle[0];yaw_rate=move->chassis_gyro_data[2]*57.295779513f;
            ok=remote_control_is_online() && rc->rc.s[1]==3U && leg_wheel_bench_ready() &&
               wheel_control_feedback_ready() && isfinite(angle) && isfinite(rate) && isfinite(roll) &&
               isfinite(yaw) && isfinite(yaw_rate) && fabsf(angle-neutral)<=3 && fabsf(rate)<=8.6f && fabsf(roll)<=10;
        }
        if(ok){bool a=send_9025speed_control_command(1,0,BASIC_A2_IQ_LIMIT_RAW);
            bool b=send_9025speed_control_command(3,0,BASIC_A2_IQ_LIMIT_RAW);ok=a && b;}
        if(ok){bool a=send_9025motor_enable_command(1),b=send_9025motor_enable_command(3);ok=a && b;}
        if(!ok){basic_a2_stop(8);return;}
        basic_a2_reset();now=HAL_GetTick();basic_a2_last=now;
        basic_a2_heading=yaw;basic_pro_run_started=now;basic_pro_run_count++;
        basic_pro_state=2;basic_pro_stop_reason=0;
    }
    if(ls>300||ls<-300||rs>300||rs<-300){
        if(!basic_a2_fast){basic_a2_fast=true;basic_a2_fast_tick=now;}
        if((uint32_t)(now-basic_a2_fast_tick)>=100U){basic_a2_stop(9);return;}
    }else basic_a2_fast=false;
    if((uint32_t)(now-basic_pro_run_started)>=BASIC_A2_RUN_LIMIT_MS){basic_a2_stop(12);return;}
    basic_a2_last=now;
    float stick=basic_a2_clip((float)rc->rc.ch[1],-660,660);
    float drive=fabsf(stick)>10 ? copysignf((fabsf(stick)-10)/650,stick)*BASIC_A2_DRIVE_LIMIT_DPS:0;
    basic_a2_drive+=basic_a2_clip(drive-basic_a2_drive,-180*dt,180*dt);
    float balance_request=BASIC_A2_ANGLE_P*(angle-neutral)-BASIC_A2_RATE_D*rate;
    float balance=basic_a2_clip(balance_request,-BASIC_A2_BALANCE_LIMIT_DPS,BASIC_A2_BALANCE_LIMIT_DPS);
    float headroom=BASIC_A2_COMMAND_LIMIT_DPS-fabsf(balance);
    float applied_drive=basic_a2_clip(basic_a2_drive,-headroom,headroom);
    float common=balance+applied_drive;
    float steer=basic_a2_clip((float)rc->rc.ch[0],-660,660),yaw_target=0;
    if(fabsf(steer)>80)yaw_target=-copysignf((fabsf(steer)-80)/580,steer)*30;
    if(yaw_target!=0)basic_a2_heading=yaw;
    float diff=yaw-basic_a2_heading;
    float yaw_error=atan2f(sinf(diff),cosf(diff))*57.295779513f;
    float yaw_out=.2f*(yaw_rate-yaw_target)+(yaw_target==0?.5f*yaw_error:0);
    float yaw_room=fminf(BASIC_A2_YAW_LIMIT_DPS,BASIC_A2_COMMAND_LIMIT_DPS-fabsf(common));
    yaw_out=basic_a2_clip(yaw_out,-yaw_room,yaw_room);
    float left=common+yaw_out,right=-(common-yaw_out);
    basic_pro_diag[4]=((float)ls-rs)*.5f;basic_pro_diag[5]=basic_a2_drive;
    basic_pro_diag[6]=applied_drive;basic_pro_diag[7]=yaw_out;
    basic_pro_diag[8]=left;basic_pro_diag[9]=right;basic_pro_diag[11]=balance;
    basic_pro_diag[12]=0;basic_pro_diag[13]=0;basic_pro_diag[14]=yaw_rate;basic_pro_diag[15]=basic_a2_trim;
    basic_a2_diag[0]=balance_request;basic_a2_diag[1]=balance;basic_a2_diag[2]=applied_drive;
    basic_a2_diag[3]=common;basic_a2_diag[4]=left;basic_a2_diag[5]=right;
    basic_a2_diag[7]=(float)(uint32_t)(now-basic_pro_run_started);
    bool a=send_9025speed_control_command(1,(int32_t)(left*100),BASIC_A2_IQ_LIMIT_RAW);
    bool b=send_9025speed_control_command(3,(int32_t)(right*100),BASIC_A2_IQ_LIMIT_RAW);
    if(!a||!b){basic_a2_stop(8);return;}
    wheel_basic_status_poll();
}
#endif
