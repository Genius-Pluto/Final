#ifdef __cplusplus
extern "C" {
#endif
/*******************************************************************************
* @file      ：main_task.hpp
* @brief     :
* @history   :
*  Version     Date            Author          Note
*  V0.9.0      yyyy-mm-dd      <author>        1. <note>
*******************************************************************************
* @attention :
*******************************************************************************
*  Copyright (c) 2024 Hello World Team，Zhejiang University.
*  All Rights Reserved.
*******************************************************************************
*/
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_TASK_HPP__
#define __MAIN_TASK_HPP__

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"
#include "DT7.hpp"
#include "omni_wheel_calc.h"
#include "pid_controller.h"
#include "m3508_drv.hpp"

/* Exported macro ------------------------------------------------------------*/
#define RC_DEAD_ZONE        0.05f
#define CONTROL_PERIOD      10
#define MAX_CHASSIS_VX      1.0f
#define MAX_CHASSIS_VY      1.0f
#define MAX_CHASSIS_VW      1.5f
#define MAX_GIMBAl_VW       1.5f
#define MAX_MOTOR_CURRENT   15.0f
#define MIN_MOTOR_CURRENT   -15.0f
#define SPEED_TO_CURRENT_SCALE 2.5f

#define RC_LEFT_Y_CHANNEL   1
#define RC_LEFT_X_CHANNEL   0
#define RC_RIGHT_X_CHANNEL  3
#define RC_SW1_CHANNEL      4
#define RC_SW2_CHANNEL      5

#define YAW_ID 3
/* Exported constants --------------------------------------------------------*/
// 控制模式枚举
typedef enum {
  MODE_GYRO = 0,        // 小陀螺模式
  MODE_SEPARATE = 1,    // 分离模式
  MODE_FOLLOW = 2       // 跟随模式
} Ctrl_Mode_t;

/* Exported types ------------------------------------------------------------*/
// 底盘控制数据结构体
typedef struct {
  Chassis_Speed_Input_t speed_input;  // 底盘速度输入（vx/vy/vw）
  Wheel_Speed_Output_t  wheel_speed;  // 轮速输出（解算后）
  Ctrl_Mode_t           mode;         // 控制模式
  uint8_t               enabled;      // 电机使能标志（1=使能）
} Chassis_Ctrl_t;


/* Exported variables --------------------------------------------------------*/
extern uint32_t tick;
extern DT7 *rc_ptr;
extern M3508_Motor_t wheel1_motor;
extern M3508_Motor_t wheel2_motor;
extern M3508_Motor_t wheel3_motor;
extern M3508_Motor_t wheel4_motor;
extern PID_HandleTypeDef wheel1_pid;
extern PID_HandleTypeDef wheel2_pid;
extern PID_HandleTypeDef wheel3_pid;
extern PID_HandleTypeDef wheel4_pid;
extern Chassis_Ctrl_t chassis_ctrl;
/* Exported function prototypes ----------------------------------------------*/
void RobotInit(void);
void MainInit(void);
void MainTask(void);
void M3508_Motor_Init(void);
void PID_Controller_Init(void);
void RC_Parse_Chassis_Cmd(const DT7 *rc, Chassis_Ctrl_t *ctrl);
void Chassis_Control_Loop(const Chassis_Ctrl_t *ctrl, const GimbalYaw_FeedbackData *Gimbal_Feedback_data);
float Speed_To_Current(float speed);

#ifdef __cplusplus
}
#endif /* __cplusplus */
#endif /* __MAIN_TASK_HPP__ */

#ifdef __cplusplus
}
#endif