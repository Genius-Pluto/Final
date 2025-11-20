#include "m3508_drv.hpp"
#include "arm_math.h"
#include "HW_can.hpp"

int16_t raw1 = 0;
int16_t raw2 = 0;
int16_t raw3 = 0;
int16_t raw4 = 0;

/**
************************************************************************
* @brief:      	m3508_motor_init: M3508电机初始化函数
* @param[in]:   motor:  指向M3508_Motor_t结构的指针
* @param[in]:   id:     电机ID（1~4，必须与电调ID一致）
* @retval:     	void
* @details:    	初始化电机ID和所有反馈数据缓存，清零状态变量
************************************************************************
**/
void m3508_motor_init(M3508_Motor_t *motor, uint16_t id) {
  if (motor == NULL || id > 4 || id < 1) return;
  
  motor->id = id;
  // 初始化原始数据
  motor->mechanical_angle = 0;
  motor->rpm = 0;
  motor->torque_current = 0;
  motor->temperature = 0;
  // 初始化物理量
  motor->angle = 0.0f;
  motor->speed = 0.0f;
  motor->current = 0.0f;
  motor->torque = 0.0f;
  motor->state = 0;
}

/**
************************************************************************
* @brief:      	m3508_parse_feedback: M3508电机反馈数据解析函数
* @param[in]:   motor:    指向M3508_Motor_t结构的指针
* @param[in]:   rx_data:  CAN接收数据缓冲区（8字节，C620标准反馈格式）
* @param[in]:   data_len: 数据长度（固定为8字节）
* @retval:     	void
* @details:    	按C620电调反馈协议解析数据：
*               DATA[0-1]：转子机械角度（高8位+低8位）
*               DATA[2-3]：转子转速（高8位+低8位，rpm）
*               DATA[4-5]：实际转矩电流（高8位+低8位）
*               DATA[6]：电机温度（℃）
*               DATA[7]：保留位
************************************************************************
**/
void m3508_parse_feedback(M3508_Motor_t *motor, uint8_t *rx_data, uint32_t data_len) {
  if (motor == NULL || rx_data == NULL || data_len != 8) return;

  motor->mechanical_angle = (uint16_t)((rx_data[0] << 8) | rx_data[1]);  // 机械角度（0~8191）
  motor->rpm = (int16_t)((rx_data[2] << 8) | rx_data[3]);                // 转速（rpm）
  motor->torque_current = (int16_t)((rx_data[4] << 8) | rx_data[5]);     // 转矩电流原始值
  motor->temperature = rx_data[6];                                       // 电机温度（℃）

  // 物理量角度
  motor->angle = motor->mechanical_angle * (2 * PI / M3508_ENCODER_RES);
  // 速度：电机输出轴速度（rad/s）= 转子转速（rpm）× 2π/60 ÷ 减速比
  motor->speed = motor->rpm * (2 * PI / 60.0f) / M3508_GEAR_RATIO;
  // 电流
  motor->current = m3508_raw_to_current(motor->torque_current);
  // 扭矩
  motor->torque = motor->current * 1.8f;
  // 状态判断（温度≥125℃为异常）
  motor->state = (motor->temperature >= 125) ? 1 : 0;
}

/**
************************************************************************
* @brief:      	m3508_current_to_raw: 电流值转换为电调接收的原始值
* @param[in]:   current: 目标电流（A，范围-20~20）
* @retval:     	int16_t: 电调接收的16位原始值（-16384~16384）
* @details:    	按C620协议映射：current = raw × 20 / 16384
************************************************************************
**/
int16_t m3508_current_to_raw(float current) {

  if (current > M3508_CURRENT_MAX) 
  current = M3508_CURRENT_MAX;
  else if (current < M3508_CURRENT_MIN) 
  current = M3508_CURRENT_MIN;

  return (int16_t)(current * M3508_CURRENT_SCALE / M3508_CURRENT_MAX);
}

/**
************************************************************************
* @brief:      	m3508_raw_to_current: 电调原始值转换为电流值
* @param[in]:   raw: 电调反馈的16位原始值（-16384~16384）
* @retval:     	float: 实际电流（A）
************************************************************************
**/
float m3508_raw_to_current(int16_t raw) {
  return raw * M3508_CURRENT_MAX / M3508_CURRENT_SCALE;
}

/**
************************************************************************
* @brief:      	m3508_send_current_cmd: 发送单个电机电流指令
* @param[in]:   hcan:         CAN句柄（C620电调接CAN2）
* @param[in]:   motor:        电机结构体（含ID）
* @param[in]:   target_current: 目标电流（A）
* @retval:     	void
* @details:    	按C620协议封装数据，通过0x200 ID发送到对应电调
************************************************************************
**/
void m3508_send_current_cmd(CAN_HandleTypeDef *hcan, const M3508_Motor_t *motor, float target_current) {
  if (hcan == NULL || motor == NULL || motor->id > 4 || motor->id < 1) return;

  uint8_t data[8] = {0};
  int16_t raw_current = m3508_current_to_raw(target_current);

  // 按C620协议分配数据（
  switch (motor->id) {
    case 1:
      data[0] = (raw_current >> 8) & 0xFF;
      data[1] = raw_current & 0xFF;
      break;
    case 2:
      data[2] = (raw_current >> 8) & 0xFF;
      data[3] = raw_current & 0xFF;
      break;
    case 3:
      data[4] = (raw_current >> 8) & 0xFF;
      data[5] = raw_current & 0xFF;
      break;
    case 4:
      data[6] = (raw_current >> 8) & 0xFF;
      data[7] = raw_current & 0xFF;
      break;
  }

  // 发送CAN指令（C620控制ID：0x200）
  CAN_Send_Msg(hcan, data, M3508_CTRL_ID_1_4, 8);
}

/**
************************************************************************
* @brief:      	m3508_send_multi_current_cmd: 同时发送4个电机电流指令
* @param[in]:   hcan:         CAN句柄
* @param[in]:   current1~4:   4个电机的目标电流（A，对应ID1~4）
* @retval:     	void  	
************************************************************************
**/
void m3508_send_multi_current_cmd(CAN_HandleTypeDef *hcan, float current1, float current2, float current3, float current4) {
  if (hcan == NULL) return;

  static uint8_t data[8] = {0};
  raw1 = m3508_current_to_raw(current1);
  raw2 = m3508_current_to_raw(current2);
  raw3 = m3508_current_to_raw(current3);
  raw4 = m3508_current_to_raw(current4);

  // 按C620协议封装4个电机的电流数据
  data[0] = (raw1 >> 8) & 0xFF;
  data[1] = raw1 & 0xFF;
  data[2] = (raw2 >> 8) & 0xFF;
  data[3] = raw2 & 0xFF;
  data[4] = (raw3 >> 8) & 0xFF;
  data[5] = raw3 & 0xFF;
  data[6] = (raw4 >> 8) & 0xFF;
  data[7] = raw4 & 0xFF;

  // 发送CAN指令（一次帧数据控制4个电机）
  CAN_Send_Msg(hcan, data, M3508_CTRL_ID_1_4, 8);
}