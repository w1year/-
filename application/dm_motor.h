#ifndef DM_MOTOR_H
#define DM_MOTOR_H
#include "can.h"
#include "dm_config.h"
#include <stdbool.h>

typedef struct {
    uint16_t id, feedback_id; /* id：控制电机编号1至4；feedback_id：反馈CAN标识0x11至0x14 */
    float direction, zero, minimum, maximum, pmax, vmax, tmax; /* direction：方向；zero：电机零偏rad；minimum/maximum：关节角界限rad；pmax/vmax/tmax：协议位置、速度、力矩映射范围 */
} dm_joint_config_t;
typedef struct {
    float position, velocity, torque; /* 电机反馈位置rad、速度rad/s、协议映射力矩；位置尚未转为机构关节角 */
    uint32_t timestamp; /* 最近反馈时间戳，毫秒 */
    uint8_t state, mos_temperature, rotor_temperature, received; /* 驱动状态、MOS温度、转子温度、是否收到反馈；温度单位摄氏度 */
} dm_feedback_t;

extern const dm_joint_config_t dm_joint_config[4]; /* 四个腿电机配置，数组索引0至3对应电机1至4 */
extern volatile uint32_t dm_tx_errors; /* 腿电机发送失败累计次数 */
/* Shared task-level CAN1 ownership spans enqueue, completion check and abort. */
bool can1_tx_acquire(uint8_t owner); /* owner：CAN1发送者编号；返回是否获得总线发送锁 */
void can1_tx_release(uint8_t owner); /* owner：需要释放发送锁的发送者编号 */
bool dm_feedback_read(unsigned i, dm_feedback_t *out); /* i：电机数组索引0至3；out：反馈快照输出地址 */
bool dm_receive(uint16_t id, const uint8_t data[8]); /* id：接收帧CAN标识；data：8字节原始反馈 */
bool dm_capture_startup_bounds(const float q[4]); /* 使能前一次性捕获合法起点；不移动电机、不设置零点 */
float dm_joint_command_min(unsigned i); /* 本轮允许的最小目标角：原下限或捕获角，不得继续向外探 */
float dm_joint_feedback_min(unsigned i); /* 仅反馈判定用的小容差，不授权指令越过捕获角 */
bool dm_position_for_height(unsigned i, float joint_position); /* 手动升降使用电机配置速度字段 */
bool dm_position(unsigned i, float joint_position); /* i：电机索引0至3；joint_position：目标机构关节角rad，内部转换零偏及方向 */
bool dm_special(unsigned i, uint8_t command); /* i：电机索引0至3；command：使能、失能等协议命令码 */
bool dm_feedback_ready(bool require_enabled); /* require_enabled：是否同时要求所有腿电机处于使能状态 */
float dm_joint_position(unsigned i, float motor_position); /* i：电机索引0至3；motor_position：电机原始位置rad；返回机构关节角rad */
#endif
