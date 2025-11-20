#ifndef OMNI_WHEEL_CALC_H
#define OMNI_WHEEL_CALC_H

#include "stdint.h"
#include "math.h"

/* 麦轮底盘参数（根据实际硬件调整） */
#define WHEEL_RADIUS       0.154f  // 轮子半径 (m)，文档中77.86mm
#define WHEEL_DISTANCE_X   0.198f  // 轮子中心到旋转中心X方向距离 (m)
#define WHEEL_DISTANCE_Y   0.2f  // 轮子中心到旋转中心Y方向距离 (m)
#define MAX_WHEEL_SPEED    5.0f      // 轮子最大速度 (rad/s)，与M3508匹配

/* 麦轮速度解算输入输出结构体 */
typedef struct {
  float vx;    // 底盘X轴速度 (m/s)，前向为正
  float vy;    // 底盘Y轴速度 (m/s)，左向为正
  float vw;    // 底盘旋转速度 (rad/s)，逆时针为正
} Chassis_Speed_Input_t;

typedef struct {
  float wheel1_speed;  // 左前轮速度 (rad/s)
  float wheel2_speed;  // 右前轮速度 (rad/s)
  float wheel3_speed;  // 左后轮速度 (rad/s)
  float wheel4_speed;  // 右后轮速度 (rad/s)
} Wheel_Speed_Output_t;

/**
 * @brief  麦轮底盘速度解算（正解：底盘速度→轮速）
 * @param  input: 底盘速度输入（vx/vy/vw）
 * @param  output: 轮速输出（4个轮子的目标速度）
 * @retval None
 */
void Omni_Wheel_Speed_Calc(const Chassis_Speed_Input_t *input, Wheel_Speed_Output_t *output);

#endif  // OMNI_WHEEL_CALC_H