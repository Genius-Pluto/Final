#include "pid_controller.h"

/**
 * @brief  PID控制器初始化
 */
void PID_Init(PID_HandleTypeDef *pid, PID_Mode_t mode, float kp, float ki, float kd,
              float output_max, float output_min, float integral_max) {
  if (pid == NULL) return;

  pid->mode = mode;
  pid->kp = kp;
  pid->ki = ki;
  pid->kd = kd;
  pid->output_max = output_max;
  pid->output_min = output_min;
  pid->integral_max = integral_max;

  // 初始化状态变量
  pid->target = 0.0f;
  pid->feedback = 0.0f;
  pid->output = 0.0f;
  pid->integral = 0.0f;
  pid->last_error = 0.0f;
  pid->last_last_error = 0.0f;
}

/**
 * @brief  PID计算核心
 */
float PID_Calc(PID_HandleTypeDef *pid, float target, float feedback) {
  if (pid == NULL) return 0.0f;

  float error = target - feedback;  // 当前误差
  pid->target = target;
  pid->feedback = feedback;

  if (pid->mode == PID_POSITION) {
    // 位置式PID：output = kp*e + ki*∫e + kd*de/dt
    pid->integral += error;
    // 积分限幅
    if (pid->integral > pid->integral_max) pid->integral = pid->integral_max;
    else if (pid->integral < -pid->integral_max) pid->integral = -pid->integral_max;
    // PID输出
    pid->output = pid->kp * error + pid->ki * pid->integral + pid->kd * (error - pid->last_error);
  } else if (pid->mode == PID_INCREMENTAL) {
    // 增量式PID：Δoutput = kp*(e - e_last) + ki*e + kd*(e - 2e_last + e_last_last)
    float delta_output = pid->kp * (error - pid->last_error) + 
                         pid->ki * error + 
                         pid->kd * (error - 2 * pid->last_error + pid->last_last_error);
    pid->output += delta_output;
  }

  // 输出限幅
  if (pid->output > pid->output_max) pid->output = pid->output_max;
  else if (pid->output < pid->output_min) pid->output = pid->output_min;

  // 更新误差历史
  pid->last_last_error = pid->last_error;
  pid->last_error = error;

  return pid->output;
}

/**
 * @brief  PID控制器重置
 */
void PID_Reset(PID_HandleTypeDef *pid) {
  if (pid == NULL) return;

  pid->integral = 0.0f;
  pid->last_error = 0.0f;
  pid->last_last_error = 0.0f;
  pid->output = 0.0f;
}