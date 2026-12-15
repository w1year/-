#ifndef DM_CONFIG_H
#define DM_CONFIG_H

#ifndef BASIC_A2_MODE
#define BASIC_A2_MODE 0 /* 旧A2速度指令平衡试验开关，0关闭；V35使用A1力矩控制 */
#endif
#define BASIC_A2_ANGLE_P (-25.0f) /* 旧A2角度比例增益，轮速(度/秒)/俯仰角(度)，V35不启用 */
#define BASIC_A2_RATE_D 3.0f /* wheel dps per pitch dps */ /* 旧A2角速度阻尼增益，轮速(度/秒)/俯仰角速度(度/秒)，V35不启用 */
#define BASIC_A2_COMMAND_LIMIT_DPS 240.0f /* 旧A2总轮速指令上限，度/秒，V35不启用 */
#define BASIC_A2_BALANCE_LIMIT_DPS 180.0f /* 旧A2平衡轮速分量上限，度/秒，V35不启用 */
#define BASIC_A2_DRIVE_LIMIT_DPS 120.0f /* 旧A2行驶轮速分量上限，度/秒，V35不启用 */
#define BASIC_A2_YAW_LIMIT_DPS 30.0f /* 旧A2转向轮速分量上限，度/秒，V35不启用 */
#define BASIC_A2_IQ_LIMIT_RAW 1024 /* 旧A2电流反馈原始值保护门限，不能直接当作安培，V35不启用 */
#define BASIC_A2_RUN_LIMIT_MS 8000U /* 旧A2单次运行时限，毫秒，V35不启用 */

#ifndef BASIC_LEG_HEIGHT_CONTROL
#define BASIC_LEG_HEIGHT_CONTROL 0 /* 平衡中调腿开关；头文件默认0，V35工程预定义为1 */
#endif
#define DM_LEG_HEIGHT_CEILING_MM 175.0f /* V41本轮几何高度上限mm；并非已验证的全机械行程 */
#define DM_LEG_GEOMETRY_MAX_MM 180.0f /* V41几何求解检查窗口上沿mm；目标仍不超过175mm，窗口不是机械限位 */
#define DM_LEG_FOLLOW_BUDGET_RAD 0.030f /* 自动调平和独立调腿试验的跟随预算，rad */
#define DM_LEG_MANUAL_FOLLOW_BUDGET_RAD (2.0f*DM_LEG_FOLLOW_BUDGET_RAD) /* 手动升降满杆跟随预算，rad */
#define BODY_LEVEL_MONITOR_MODE 1 /* 调平观测：1只计算候选角与诊断，不修改关节指令；尚未实现实车闭环使能 */
#define BODY_LEVEL_WHEEL_TRACK_MM 467.5f /* 用户估计轮距465至470mm，首轮使用中值467.5mm，后续可精测 */
#define BODY_LEVEL_ROLL_ZERO_RAD (-0.010704033688f) /* 2026-11-13 两次车架水平复测的零偏均值，约-0.6133度 */
#define BODY_LEVEL_PITCH_ZERO_RAD (0.014936479114f) /* 平台水平时实测C板俯仰安装偏角，弧度 */
#define BODY_LEVEL_OBSERVE_GAIN 0.35f /* 首轮候选几何修正比例，无量纲；仅观测，不是已验证闭环增益 */
#define BODY_LEVEL_SIDE_DELTA_LIMIT_MM 3.0f /* 单侧腿高候选修正幅度mm，左右相反；仅用于方向与几何检查 */
#define BODY_LEVEL_X_DELTA_LIMIT_MM 3.0f /* 两侧支撑点前后候选修正幅度mm，仅观测 */
#if BASIC_LEG_HEIGHT_CONTROL
#define DM_LEG_MAX_DELTA_MM 80.0f /* V41：从本次启动高度向上调节最多80mm，仍受绝对高度及关节界限约束 */
#else
#define DM_LEG_MAX_DELTA_MM 15.0f /* 从本次启动腿姿起点允许增加的腿高，毫米；上分支V35为10，下分支腿部单测为15 */
#define DM_LEG_HEIGHT_RATE_MM_S 6.0f /* 腿高目标变化速度，毫米/秒；上分支V35为4，下分支腿部单测为6，仍受关节限速 */
#endif
#ifndef DM_LEG_TEACH_ONLY
#define DM_LEG_TEACH_ONLY 0 /* 仅调腿而关闭轮子控制的试验开关，V35为0 */
#endif
#ifndef BASIC_PRO_MODE
#define BASIC_PRO_MODE 0 /* 基础平衡开关；头文件默认0，V35工程预定义为1 */
#endif
/* Restore the measured pro balance parameters; channel 4 trims neutral. */
#define BASIC_PRO_BALANCE_P (-225.0f) /* 平衡角度比例增益，A1力矩原始值/度；负号与实车方向配套 */
#define BASIC_PRO_BALANCE_D 600.0f /* 平衡角速度阻尼增益，A1力矩原始值/(弧度/秒) */
#define BASIC_PRO_NEUTRAL_DEG (-0.055797214f) /* 起身中立角，度 */
#define BASIC_PRO_BALANCE_TRIM_DEG (-2.90f) /* 轮控接管后叠加的抬尾补偿，度 */
#define BASIC_PRO_LEAN_SPEED_P 0.01f /* 无行驶输入时速度外环比例增益，倾角度/(轮速度/秒) */
#define BASIC_PRO_ACTIVE_LEAN_SPEED_P 0.040f /* 前进和倒车共用的速度外环比例增益，倾角度/(轮速度/秒) */
#define BASIC_PRO_RELEASE_LEAN_SLEW 16.0f /* 松杆制动阶段目标倾角变化率上限，度/秒 */
#define BASIC_PRO_REAR_CAPTURE_BRAKE_P 0.014f /* 仅后倾起身交接后短时收速的速度比例，倾角度/(度/秒)；原前倾和松杆仍0.012 */
#define BASIC_PRO_RELEASE_FAST_P 0.012f /* 高速松杆制动时速度外环比例增益，倾角度/(轮速度/秒) */
#define BASIC_PRO_LEAN_SPEED_I 0.028f /* 速度误差积分转目标倾角的增益，倾角度/轮速误差积分量 */
#define BASIC_PRO_IDLE_I_SETTLE_MS 500U /* 松杆、制动结束、姿态及调腿静稳后持续500ms，才保持速度积分 */
#define BASIC_PRO_IDLE_I_LIMIT_DEG 2.00f /* 静止保持阶段速度积分折算倾角上限度；非静稳时仍用原流程 */
#define BASIC_PRO_IDLE_MAX_SPEED_DPS 90.0f /* 允许进入静止积分保持的最大平均轮速度/秒，用于消除缓慢漂移 */
#define BASIC_PRO_MAX_LEAN_DEG 5.0f /* 前进坐标下目标倾角正向上限，度，相对中立角；倒车时镜像 */
#define BASIC_PRO_MIN_LEAN_DEG (-6.0f) /* 前进坐标下目标倾角负向下限，度，相对中立角；倒车时镜像 */
#define BASIC_PRO_MAX_ABS_LEAN_DEG 6.0f /* 速度积分状态限幅所用最大倾角幅值，度 */
#define BASIC_PRO_SPEED_P 1.5f /* 历史直接力矩速度环P参数，V35串级速度环未使用 */
#define BASIC_PRO_SPEED_I 0.03f /* 历史直接力矩速度环I参数，V35串级速度环未使用 */
#define BASIC_PRO_SPEED_OUTPUT_LIMIT 600.0f /* 历史直接力矩速度环输出限幅，原始值，V35未使用 */
#define BASIC_PRO_YAW_P 6.0f /* 未主动转向时偏航角速度阻尼增益，力矩原始值/(度/秒) */
#define BASIC_PRO_ACTIVE_YAW_P 8.0f /* 主动转向时偏航速度比例增益，力矩原始值/(度/秒) */
#define BASIC_PRO_STEER_I 2.0f /* raw/(degree/s * s) */ /* 主动转向积分增益，力矩原始值/偏航速度误差积分量 */
#define BASIC_PRO_STEER_I_LIMIT 180.0f /* 转向积分输出限幅，A1力矩原始值 */
#define BASIC_PRO_STEER_I_RELEASE_RATE 900.0f /* raw/s */ /* 松开转向杆后积分回零速率，力矩原始值/秒 */
#define BASIC_PRO_STEER_DEADBAND 80.0f /* 转向摇杆死区，遥控原始量，满量程约660 */
#define BASIC_PRO_HEADING_P 8.0f /* 松开转向杆后航向保持比例增益，力矩原始值/度 */
#define BASIC_PRO_HEADING_LIMIT 200.0f /* 航向保持输出限幅，A1力矩原始值 */
#define BASIC_PRO_YAW_I 0.015f /* 旧偏航积分参数；当前转向积分使用STEER_I，此项未使用 */
#define BASIC_PRO_YAW_OUTPUT_LIMIT 650.0f /* 航向、偏航速度及积分合成后的转向输出上限，原始值 */
#define BASIC_PRO_MAX_YAW_TARGET_DPS 90.0f /* 最大目标车体偏航角速度，度/秒 */
#define BASIC_PRO_MAX_TRIM_DEG 3.0f /* 遥控通道4可叠加的中立俯仰角微调范围，正负度 */
#define BASIC_PRO_START_P (-90.0f) /* 后倾支架起身阶段角度P增益，力矩原始值/度 */
#define BASIC_PRO_START_D 650.0f /* 后倾支架起身阶段角速度D增益，力矩原始值/(弧度/秒) */
#define BASIC_PRO_FRONT_START_P (-90.0f) /* 前倾支架起身阶段角度P增益，力矩原始值/度 */
#define BASIC_PRO_FRONT_START_D 650.0f /* 前倾支架起身阶段角速度D增益，力矩原始值/(弧度/秒) */
#define BASIC_PRO_FRONT_START_YAW_P 3.0f /* 前倾起身偏航阻尼增益，力矩原始值/(度/秒) */
#define BASIC_PRO_FRONT_START_YAW_LIMIT 120.0f /* 前倾起身转向修正最大原始力矩 */
#define BASIC_PRO_START_TILT_DEG 20.0f /* 允许起身的最大俯仰偏差，度，相对中立角 */
#define BASIC_PRO_START_ROLL_DEG 10.0f /* 允许起身的最大横滚绝对角，度 */
#define BASIC_PRO_START_TORQUE_LIMIT 1024.0f /* 起身阶段单轮力矩原始值预算上限，不能直接当作牛米 */
#define BASIC_PRO_START_TORQUE_SLEW 7500.0f /* 起身可用力矩预算增加速率，原始值/秒；不延迟制动与反向 */
#define BASIC_PRO_START_TIMEOUT_MS 3000U /* 抬起阶段最长时间，毫秒 */
#define BASIC_PRO_START_SETTLE_TIMEOUT_MS 2500U /* 接管后常规静稳时限，毫秒 */
#define BASIC_PRO_START_SETTLE_GRACE_MS 1500U /* 只在姿态与轮速接近静稳时使用的额外时间，毫秒 */
#define BASIC_PRO_START_TRAVEL_LIMIT_DEG 420.0f /* 起身到站稳前的双轮平均净转角上限，度 */


#ifndef DM_WHEEL_JOINT_TEST
#define DM_WHEEL_JOINT_TEST 1 /* 腿轮联合基础开关，V35为1，提供腿部持位及就绪判定 */
#endif
#ifndef DM_WHEEL_RETRACT_TEST
#define DM_WHEEL_RETRACT_TEST 0 /* 旧定时收腿试验开关，V35为0 */
#endif
#define DM_WHEEL_HOLD_SETTLE_MS 500U /* 腿部持位进入轮控就绪前的等待时间，毫秒 */

/* Set to 1 only after checking all four entries against the vehicle. */
#define DM_CALIBRATION_CONFIRMED 0 /* 旧完整腿控流程校准确认开关；V35走独立腿长流程，不能据此认定未校准 */
/* Feedback-only firmware: no enable or position command is allowed. */
#ifndef DM_FEEDBACK_ONLY
#define DM_FEEDBACK_ONLY (!DM_WHEEL_JOINT_TEST) /* 达妙腿电机仅反馈模式；V35表达式为0，允许使能和位置指令 */
#endif
#ifndef DM_HOLD_TEST
#define DM_HOLD_TEST DM_WHEEL_JOINT_TEST /* 腿部持位路径开关；V35为1，并非限时运行总开关 */
#endif
#define WHEEL_FEEDBACK_ONLY 1 /* 旧底盘路径仅反馈标志；V35基础平衡路径绕过该分支，轮子仍可主动控制 */
#ifndef BALANCE_SHADOW_TEST
#define BALANCE_SHADOW_TEST 0 /* 仅记录平衡计算的影子试验开关；旧试验参数，V35正常平衡不启用 */
#endif
#ifndef WHEEL_TORQUE_TEST
#define WHEEL_TORQUE_TEST 0 /* 轮子力矩试验开关；旧试验参数，V35正常平衡不启用 */
#endif
#ifndef WHEEL_BALANCE_BENCH
#define WHEEL_BALANCE_BENCH 0 /* 轮子姿态台架试验开关；旧试验参数，V35正常平衡不启用 */
#endif
/* Candidate assisted ground test: disabled by default. */
#ifndef WHEEL_GROUND_BENCH
#define WHEEL_GROUND_BENCH 0 /* 辅助接地台架试验开关；旧试验参数，V35正常平衡不启用 */
#endif
#if WHEEL_GROUND_BENCH && (!WHEEL_BALANCE_BENCH || !DM_WHEEL_JOINT_TEST || !DM_HOLD_TEST || DM_WHEEL_RETRACT_TEST)
#error Assisted ground mode requires fixed-pose joint IMU bench
#endif
#ifndef WHEEL_LOAD_TORQUE_TEST
#define WHEEL_LOAD_TORQUE_TEST 0 /* 承重力矩脉冲试验开关；旧试验参数，V35正常平衡不启用 */
#endif
#if WHEEL_LOAD_TORQUE_TEST && (!WHEEL_TORQUE_TEST || !DM_WHEEL_JOINT_TEST || WHEEL_BALANCE_BENCH || WHEEL_GROUND_BENCH)
#error Loaded torque pulse requires fixed-pose joint torque test without attitude control
#endif
#define WHEEL_BENCH_KP 80.0f /* 台架角度P增益；旧试验参数，V35正常平衡不启用 */
#define WHEEL_BENCH_KD 4.0f /* 台架角速度D增益；旧试验参数，V35正常平衡不启用 */
#define WHEEL_BENCH_MAX_RAW 256.0f /* 台架力矩原始值限幅；旧试验参数，V35正常平衡不启用 */
#define WHEEL_GROUND_START_MAX_PITCH_DEG 10.0f /* 台架启动最大俯仰角，度；旧试验参数，V35正常平衡不启用 */
#define WHEEL_BENCH_MAX_TILT_DEG 8.0f /* 台架俯仰保护门限，度；旧试验参数，V35正常平衡不启用 */
#define WHEEL_BENCH_MAX_ROLL_DEG 10.0f /* 台架横滚保护门限，度；旧试验参数，V35正常平衡不启用 */
#define WHEEL_BENCH_IMU_TIMEOUT_MS 50U /* 台架IMU超时，毫秒；旧试验参数，V35正常平衡不启用 */
#ifndef WHEEL_TEST_TORQUE_RAW
#define WHEEL_TEST_TORQUE_RAW (WHEEL_LOAD_TORQUE_TEST ? 256 : -48) /* 试验力矩指令原始值；旧试验参数，V35正常平衡不启用 */
#endif
#ifndef WHEEL_DRIVE_TEST
#define WHEEL_DRIVE_TEST 0 /* 轮子驱动单测开关；旧试验参数，V35正常平衡不启用 */
#endif
#define WHEEL_ACCEL_RAM_PROBE 0 /* 读取轮电机RAM加速度参数开关；旧试验参数，V35正常平衡不启用 */
#define WHEEL_ACCEL_TUNING_TEST 0 /* 轮电机加速度调参开关；旧试验参数，V35正常平衡不启用 */
#define WHEEL_PID_RAM_PROBE 0 /* 读取轮电机RAM速度PID开关；旧试验参数，V35正常平衡不启用 */
#ifndef WHEEL_PID_TUNING_TEST
#define WHEEL_PID_TUNING_TEST 0 /* 轮电机速度PID写入试验开关；旧试验参数，V35正常平衡不启用 */
#endif
#ifndef WHEEL_PID_TRIAL_KP
#define WHEEL_PID_TRIAL_KP 250U /* 试写驱动器RAM速度P值，不是当前平衡P；旧试验参数，V35正常平衡不启用 */
#endif
#ifndef WHEEL_PID_TRIAL_KI
#define WHEEL_PID_TRIAL_KI 5U /* 试写驱动器RAM速度I值，不是当前平衡I；旧试验参数，V35正常平衡不启用 */
#endif
#define WHEEL_SPEED_SEND_ONCE 0 /* 单次发送速度试验指令开关；旧试验参数，V35正常平衡不启用 */
#ifndef WHEEL_TEST_RAMP_MS
#define WHEEL_TEST_RAMP_MS (WHEEL_TORQUE_TEST ? 120U : 750U) /* 试验指令渐变时间，毫秒；旧试验参数，V35正常平衡不启用 */
#endif
#ifndef WHEEL_TEST_MOTOR_ID
#define WHEEL_TEST_MOTOR_ID 3U /* 单轮试验电机编号，1左轮、3右轮；旧试验参数，V35正常平衡不启用 */
#endif
#if WHEEL_TEST_MOTOR_ID == 1U
#define WHEEL_TEST_INDEX 0U /* 单轮试验反馈数组索引，0左轮、1右轮；旧试验参数，V35正常平衡不启用 */
#elif WHEEL_TEST_MOTOR_ID == 3U
#define WHEEL_TEST_INDEX 1U /* 单轮试验反馈数组索引，0左轮、1右轮；旧试验参数，V35正常平衡不启用 */
#else
#error Unsupported wheel test motor ID
#endif
#ifndef WHEEL_TEST_SPEED_CENTIDPS
#define WHEEL_TEST_SPEED_CENTIDPS 4500 /* 试验速度，百分之一度/秒，4500即45度/秒；旧试验参数，V35正常平衡不启用 */
#endif
#ifndef WHEEL_DUAL_TEST
#define WHEEL_DUAL_TEST 1 /* 双轮同步试验开关；旧试验参数，V35正常平衡不启用 */
#endif
#ifndef WHEEL_TEST_MAX_SPEED_DPS
#define WHEEL_TEST_MAX_SPEED_DPS ((WHEEL_GROUND_BENCH || WHEEL_LOAD_TORQUE_TEST) ? 150 : 75) /* 轮子试验超速保护门限，度/秒；旧试验参数，V35正常平衡不启用 */
#endif
#define WHEEL_TEST_MAX_TRAVEL_COUNTS (WHEEL_TORQUE_TEST ? 5461U : 21845U) /* 30 / 120 deg */ /* 试验编码器行程上限，65536计数/转，对应30度或120度；旧试验参数，V35正常平衡不启用 */
#ifndef WHEEL_TEST_IQ_LIMIT
#define WHEEL_TEST_IQ_LIMIT 64 /* 试验电流反馈原始值门限，不可直接当作安培；旧试验参数，V35正常平衡不启用 */
#endif
#ifndef WHEEL_TEST_DURATION_MS
#define WHEEL_TEST_DURATION_MS (WHEEL_LOAD_TORQUE_TEST ? 300U : (WHEEL_BALANCE_BENCH ? 2000U : (WHEEL_TORQUE_TEST ? 180U : 2000U))) /* 试验持续时限，毫秒；旧试验参数，V35正常平衡不启用 */
#endif
#if WHEEL_TORQUE_TEST && (!WHEEL_DUAL_TEST || WHEEL_PID_TUNING_TEST || (DM_WHEEL_JOINT_TEST && !WHEEL_BALANCE_BENCH && !WHEEL_LOAD_TORQUE_TEST))
#error Torque bench requires dual wheels, no speed PID tuning and disabled legs
#endif
#if BALANCE_SHADOW_TEST && (WHEEL_DRIVE_TEST || WHEEL_TORQUE_TEST || DM_WHEEL_JOINT_TEST || !WHEEL_FEEDBACK_ONLY || !DM_FEEDBACK_ONLY)
#error Shadow capture requires passive wheel and leg feedback only
#endif
#if WHEEL_BALANCE_BENCH && (!WHEEL_TORQUE_TEST || !WHEEL_DRIVE_TEST || (!DM_FEEDBACK_ONLY && !DM_WHEEL_JOINT_TEST) || BALANCE_SHADOW_TEST || (DM_WHEEL_JOINT_TEST && (!DM_HOLD_TEST || DM_WHEEL_RETRACT_TEST)))
#error Balance bench requires passive legs or fixed-pose joint hold
#endif
#if BASIC_LEG_HEIGHT_CONTROL && (!BASIC_PRO_MODE || DM_LEG_TEACH_ONLY)
#error Integrated leg height requires normal basic balance mode
#endif
#if BASIC_PRO_MODE && (!DM_WHEEL_JOINT_TEST || !DM_HOLD_TEST || DM_FEEDBACK_ONLY || WHEEL_DRIVE_TEST || WHEEL_BALANCE_BENCH || WHEEL_LOAD_TORQUE_TEST || WHEEL_GROUND_BENCH)
#error Basic pro mode requires fixed-pose legs with bench drive tests disabled
#endif

/* Manual forward rotation confirmed; output torque direction is untested. */
#define WHEEL_LEFT_FEEDBACK_SIGN 1.0f /* 左轮前进速度反馈符号，实车前进为正 */
#define WHEEL_RIGHT_FEEDBACK_SIGN (-1.0f) /* 右轮前进速度反馈符号，原始反馈前进为负，统一换为正 */
#define DM_HOLD_DURATION_MS ((WHEEL_BALANCE_BENCH && DM_WHEEL_JOINT_TEST) ? 14000U : 8000U) /* 旧定时持位试验时长，毫秒；V35连续平衡不受此8秒时限限制 */
#define DM_HOLD_ENABLE_GRACE_MS 150U /* 腿部使能后的反馈状态宽限时间，毫秒 */
#define DM_HOLD_MAX_ERROR_RAD 0.05f /* 持位目标与实际关节角的最大误差，rad */
#define DM_HOLD_MANUAL_MAX_ERROR_RAD (DM_HOLD_MAX_ERROR_RAD+DM_LEG_MANUAL_FOLLOW_BUDGET_RAD-DM_LEG_FOLLOW_BUDGET_RAD) /* 最近一次手动升降命令的跟随保护，rad */
#define DM_HOLD_MANUAL_CATCHUP_MS 150U /* 最后一次手动目标变化后允许关节追上的时间，ms */
#ifndef DM_HEIGHT_TEST
#define DM_HEIGHT_TEST (DM_WHEEL_JOINT_TEST && DM_WHEEL_RETRACT_TEST) /* 旧定时腿高试验开关，V35为0 */
#endif
#if DM_WHEEL_JOINT_TEST && DM_WHEEL_RETRACT_TEST
#define DM_HEIGHT_TEST_DELTA_MM (-5.0f) /* 旧定时腿高试验高度增量，毫米，负数表示收腿；V35不启用 */
#define DM_HEIGHT_RAMP_MS 4000U /* 旧定时腿高试验渐变时间，毫秒；V35不启用 */
#define DM_HEIGHT_TEST_DURATION_MS 9000U /* 旧定时腿高试验总时长，毫秒；V35不启用 */
#else
#define DM_HEIGHT_TEST_DELTA_MM (-20.0f) /* 旧定时腿高试验高度增量，毫米，负数表示收腿；V35不启用 */
#define DM_HEIGHT_RAMP_MS 20000U /* 旧定时腿高试验渐变时间，毫秒；V35不启用 */
#define DM_HEIGHT_TEST_DURATION_MS 23000U /* 旧定时腿高试验总时长，毫秒；V35不启用 */
#endif
/* Retraction only: natural droop is the extension hard stop.
 * No powered return. Physical operating limits remain unvalidated. */
#define DM_HEIGHT_TEST_MAX_JOINT_DELTA_RAD 0.12f /* 旧定时腿高试验单关节最大位移，弧度；V35不启用 */
#define DM_HEIGHT_TEST_TRACKING_ERROR_MM 2.0f /* 旧定时腿高试验高度跟随误差门限，毫米；V35不启用 */
#define DM_REMOTE_TIMEOUT_MS 100U /* 遥控数据超时时间，毫秒 */
#define DM_MONITOR_POLL_MS 10U /* 腿电机监测轮询间隔，毫秒 */
#define DM_CONTROL_PERIOD_MS 10U /* 腿控任务周期，毫秒，10毫秒对应100赫兹 */
#define DM_FEEDBACK_TIMEOUT_MS 100U /* 腿电机反馈有效时间窗口，毫秒 */
#define DM_TX_TIMEOUT_MS 5U /* CAN发送等待超时时间，毫秒 */
#if DM_LEG_TEACH_ONLY || BASIC_LEG_HEIGHT_CONTROL
#define DM_SPEED_LIMIT_RAD_S 0.30f /* 持位和自动调平时的位置速度字段，rad/s */
#else
#define DM_SPEED_LIMIT_RAD_S 0.1f /* 位置速度模式下发速度上限，弧度/秒；V35为0.30，几何规划另限0.20 */
#endif
#define DM_HEIGHT_RATE_MM_S_PER_RC 1.0f /* 旧完整腿控遥控量转腿高速度系数，V35腿长规划未使用 */
#define DM_HEIGHT_MIN_MM 155.0f /* 旧完整腿控高度下限，毫米，不是V35当前调腿下限 */
#define DM_HEIGHT_MAX_MM 350.0f /* 旧完整腿控高度上限，毫米，不是V35当前允许高度 */
#define DM_BASE_DISTANCE_MM 200.0f /* 同侧两个腿电机轴心间距，毫米 */
#define DM_UPPER_LINK_MM 150.0f /* 电机轴心到膝关节距离，毫米 */
#define DM_LOWER_LINK_MM 288.0f /* 膝关节到轮轴距离，毫米 */
/* Legacy kinematics coordinate: q = outward/downward link angle + 20 deg.
 * User's 45 deg pose therefore corresponds to q = 65 deg, not q = 45 deg.
 * Reference pose is approximate; verify with supported, low-speed testing.
 */
#define DM_REFERENCE_JOINT_RAD 1.134464014f /* 旧坐标系参考关节角，弧度，约65度，对应连杆约45度的标定姿态 */

/* IDs and mapping ranges read by the user on 2026-10-22.
 * Direction and offsets below use the user's outward/downward 45 deg pose.
 * Physical joint limits and approximate reference angles still need validation.
 * Measured: decreasing motor angle moves joints 1/2 toward the front,
 * and joints 3/4 toward the rear. This is not yet a joint-angle convention.
 * zero is the motor position corresponding to the original mechanism angle 0.
 * PMAX/VMAX/TMAX must match the drive registers, even in position-speed mode.
 */
/* Supported retracted pose measured on 2026-10-25; load capacity remains unverified. */
#define DM_JOINT_MIN_RAD (-0.50f) /* 软件关节角下限，弧度，不代表机械极限已全部验证 */
#define DM_START_CAPTURE_MIN_RAD (-0.65f) /* 启动捕获角下限rad，约-37.24度；仅接纳已摆出的姿态，不授权继续向更负方向运动 */
#define DM_START_FEEDBACK_MARGIN_RAD 0.003f /* 已捕获边界的反馈容差rad，约0.17度；不用于扩大指令范围 */
#define DM_JOINT_MAX_RAD 1.30f /* 软件关节角上限，弧度，不代表机械极限已全部验证 */
#define DM_JOINT_CONFIG_INITIALIZER { /* 四腿配置依次为左后1、左前2、右后3、右前4；电机位置=零偏+方向乘关节角 */ \
 {1 /* 左后电机控制ID；位置指令CAN标识为0x101 */, 0x11 /* 反馈CAN标识 */, -1.0f /* 方向符号 */, -0.259637986f /* 电机零偏，弧度 */, DM_JOINT_MIN_RAD /* 关节角下限，弧度 */, DM_JOINT_MAX_RAD /* 关节角上限，弧度 */, 12.5f /* 位置映射上限PMAX，弧度 */, 45.0f /* 速度映射上限VMAX，弧度/秒 */, 18.0f /* 力矩反馈映射上限TMAX，需与驱动器一致 */}, \
 {2 /* 左前电机控制ID；位置指令CAN标识为0x102 */, 0x12 /* 反馈CAN标识 */, 1.0f /* 方向符号 */, 0.223779986f /* 电机零偏，弧度 */, DM_JOINT_MIN_RAD /* 关节角下限，弧度 */, DM_JOINT_MAX_RAD /* 关节角上限，弧度 */, 12.5f /* 位置映射上限PMAX，弧度 */, 45.0f /* 速度映射上限VMAX，弧度/秒 */, 18.0f /* 力矩反馈映射上限TMAX，需与驱动器一致 */}, \
 {3 /* 右后电机控制ID；位置指令CAN标识为0x103 */, 0x13 /* 反馈CAN标识 */, 1.0f /* 方向符号 */, 0.219964986f /* 电机零偏，弧度 */, DM_JOINT_MIN_RAD /* 关节角下限，弧度 */, DM_JOINT_MAX_RAD /* 关节角上限，弧度 */, 12.5f /* 位置映射上限PMAX，弧度 */, 45.0f /* 速度映射上限VMAX，弧度/秒 */, 18.0f /* 力矩反馈映射上限TMAX，需与驱动器一致 */}, \
 {4 /* 右前电机控制ID；位置指令CAN标识为0x104 */, 0x14 /* 反馈CAN标识 */, -1.0f /* 方向符号 */, -0.230645986f /* 电机零偏，弧度 */, DM_JOINT_MIN_RAD /* 关节角下限，弧度 */, DM_JOINT_MAX_RAD /* 关节角上限，弧度 */, 12.5f /* 位置映射上限PMAX，弧度 */, 45.0f /* 速度映射上限VMAX，弧度/秒 */, 18.0f /* 力矩反馈映射上限TMAX，需与驱动器一致 */} }
#endif

