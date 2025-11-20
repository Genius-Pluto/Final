#ifndef __CAN_PROTOCOL_H__
#define __CAN_PROTOCOL_H__

#include <stdint.h>
#include <math.h>

#define CAN_ID_CHASSIS_GIMBAL_VEL 0x202  // 底盘→云台：角速度指令

typedef struct {
    int16_t yaw_vel; // 0.01rad/s → 实际值
    int16_t pitch_vel; // 俯仰角控制预留
    uint8_t enable;  // 使能标志
} __attribute__((packed)) ChassisGimbalVel_CANData;

// 底盘→云台：底盘四元数帧（ID=0x203）
#define CAN_ID_CHASSIS_QUAT       0x203  // 底盘→云台：四元数数据
typedef struct {
    int16_t qw; // 缩放因子：10000
    int16_t qx; // 缩放因子：10000
    int16_t qy; // 缩放因子：10000
    int16_t qz; // 缩放因子：10000
} __attribute__((packed)) ChassisQuat_CANData; // 8字节

// 云台→底盘：偏航角+俯仰角反馈帧（ID=0x204）
#define CAN_ID_GIMBAL_YAW_FEEDBACK 0x204 // 云台→底盘：姿态反馈
typedef struct {
    int16_t yaw_g;    // 云台相对底盘偏航角（0.001rad → 实际值）→ 2字节
    int16_t pitch_g;  // 云台相对底盘俯仰角（0.001rad → 实际值）→ 2字节
    uint8_t valid;    // 数据有效标志（1=双角度均有效）→ 1字节
} __attribute__((packed)) GimbalYaw_FeedbackData; // 总长度

// 工具函数
static inline int16_t float_to_int16(float val, float scale, int16_t min, int16_t max) {
    int32_t temp = val * scale;
    temp = (temp < min) ? min : (temp > max) ? max : temp;
    return (int16_t)temp;
}
static inline float int16_to_float(int16_t val, float scale) {
    return (float)val / scale;
}
// 四元数缩放因子
#define QUAT_SCALE_FACTOR  10000.0f
// 偏航角缩放因子
#define YAW_SCALE_FACTOR   1000.0f
// 角速度缩放因子（1/0.01rad/s）
#define VEL_SCALE_FACTOR 100.0f  

#define INT16_MIN_VAL  (-32768)
#define INT16_MAX_VAL  32767
#endif