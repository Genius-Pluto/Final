#ifndef M3508_DRV_H
#define M3508_DRV_H

#include "stdint.h"
#include "HW_can.hpp"

#ifdef __cplusplus
extern "C" {
#endif
// CAN控制指令ID（电调接收ID）
#define M3508_CTRL_ID_1_4  0x200  // 控制ID1~4的电调
#define M3508_CTRL_ID_5_8  0x1FF  // 控制ID5~8的电调（本项目用ID1~4，暂不使用）

// 电调反馈ID（0x200 + 电调ID）
#define M3508_FB_ID_BASE   0x200  // 反馈ID基址：ID1→0x201，ID2→0x202，ID3→0x203，ID4→0x204

// 电调控制参数范围（C620协议规定）
#define M3508_CURRENT_MIN  -20.0f  // 最小控制电流 (A)
#define M3508_CURRENT_MAX  20.0f   // 最大控制电流 (A)
#define M3508_CURRENT_SCALE 16384.0f  // 电流映射系数（-16384~16384对应-20~20A）

// 电机硬件参数
#define M3508_ENCODER_RES  8192     // 编码器分辨率
#define M3508_GEAR_RATIO   19.2    // 减速比

/* M3508电机数据结构体（适配C620反馈格式） */
typedef struct {
  uint16_t id;          // 电机ID（1~4，与电调ID一致）
  // 电调反馈原始数据（按C620协议定义）
  uint16_t mechanical_angle;  // 转子机械角度（0~8191）
  int16_t  rpm;               // 转子转速（rpm，来自电调反馈）
  int16_t  torque_current;    // 实际转矩电流（-16384~16384）
  uint8_t  temperature;       // 电机温度（℃）
  // 转换后物理量
  float angle;                // 机械角度（rad，0~2π）
  float speed;                // 电机输出轴速度（rad/s）
  float current;              // 实际电流（A）
  float torque;               // 输出扭矩（N·m，需根据电机参数校准）
  uint8_t state;              // 工作状态（0=正常，1=异常）
} M3508_Motor_t;


void m3508_motor_init(M3508_Motor_t *motor, uint16_t id);
void m3508_parse_feedback(M3508_Motor_t *motor, uint8_t *rx_data, uint32_t data_len);
void m3508_send_current_cmd(CAN_HandleTypeDef *hcan, const M3508_Motor_t *motor, float target_current);
void m3508_send_multi_current_cmd(CAN_HandleTypeDef *hcan, float current1, float current2, float current3, float current4);
int16_t m3508_current_to_raw(float current);
float m3508_raw_to_current(int16_t raw);


#ifdef __cplusplus
}
#endif

#endif  // M3508_DRV_H
