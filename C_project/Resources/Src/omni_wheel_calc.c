#include "omni_wheel_calc.h"

/**
 * @brief  麦轮底盘速度解算（基于麦轮运动学模型）
 * @details 麦轮布局：左前(1)、右前(2)、左后(3)、右后(4)，夹角45°
 *          解算公式：轮速 = (vx*cosθ ± vy*sinθ ± vw*(Lx+Ly)) / R
 *          θ为轮子安装角，Lx/Ly为轮心到旋转中心距离，R为轮半径
 */
void Omni_Wheel_Speed_Calc(const Chassis_Speed_Input_t *input, Wheel_Speed_Output_t *output) {
  if (input == NULL || output == NULL) return;

  float L = WHEEL_DISTANCE_X + WHEEL_DISTANCE_Y;  // 轮心到旋转中心的对角线距离
  float inv_R = 1.0f / WHEEL_RADIUS;              // 轮子半径倒数

  // 麦轮速度正解
  output->wheel1_speed = (input->vx * cos(M_PI_4) + input->vy * sin(M_PI_4) + input->vw * L) * inv_R;
  output->wheel2_speed = (input->vx * cos(M_PI_4) - input->vy * sin(M_PI_4) - input->vw * L) * inv_R;
  output->wheel3_speed = (input->vx * cos(M_PI_4) - input->vy * sin(M_PI_4) + input->vw * L) * inv_R;
  output->wheel4_speed = (input->vx * cos(M_PI_4) + input->vy * sin(M_PI_4) - input->vw * L) * inv_R;

  // 轮速限幅
  #define LIMIT_SPEED(speed)  \
    if (speed > MAX_WHEEL_SPEED) speed = MAX_WHEEL_SPEED;  \
    else if (speed < -MAX_WHEEL_SPEED) speed = -MAX_WHEEL_SPEED;

  LIMIT_SPEED(output->wheel1_speed);
  LIMIT_SPEED(output->wheel2_speed);
  LIMIT_SPEED(output->wheel3_speed);
  LIMIT_SPEED(output->wheel4_speed);
}