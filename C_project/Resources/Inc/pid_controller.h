#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include "stdint.h"
#include "math.h"

/* PID控制模式枚举 */
typedef enum {
  PID_POSITION = 0,  // 位置式PID
  PID_INCREMENTAL    // 增量式PID
} PID_Mode_t;

/* PID控制器结构体 */
typedef struct {
  PID_Mode_t mode;        // 控制模式
  float kp;               // 比例系数
  float ki;               // 积分系数
  float kd;               // 微分系数
  float target;           // 目标值
  float feedback;         // 反馈值
  float output;           // 输出值
  float output_max;       // 输出最大值
  float output_min;       // 输出最小值
  float integral;         // 积分值
  float integral_max;     // 积分限幅
  float last_error;       // 上一次误差
  float last_last_error;  // 上上次误差
} PID_HandleTypeDef;

/* 函数声明 */
/**
 * @brief  PID控制器初始化
 * @param  pid: PID结构体指针
 * @param  mode: 控制模式（位置式/增量式）
 * @param  kp/ki/kd: PID参数
 * @param  output_max/min: 输出限幅
 * @param  integral_max: 积分限幅
 * @retval None
 */
void PID_Init(PID_HandleTypeDef *pid, PID_Mode_t mode, float kp, float ki, float kd,
              float output_max, float output_min, float integral_max);

/**
 * @brief  PID计算（单次更新）
 * @param  pid: PID结构体指针
 * @param  target: 目标值
 * @param  feedback: 反馈值
 * @retval float: PID输出值
 */
float PID_Calc(PID_HandleTypeDef *pid, float target, float feedback);

/**
 * @brief  PID控制器重置（清零积分、误差）
 * @param  pid: PID结构体指针
 * @retval None
 */
void PID_Reset(PID_HandleTypeDef *pid);

#endif  // PID_CONTROLLER_H