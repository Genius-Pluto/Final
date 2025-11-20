/**
*******************************************************************************
* @file      :imu_task.hpp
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
#ifndef HOMEWORK_TASKS_IMU_TASK_HPP_
#define HOMEWORK_TASKS_IMU_TASK_HPP_

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "can_protocol.h"
/* Exported macro ------------------------------------------------------------*/
/* Exported constants --------------------------------------------------------*/
/* Exported types ------------------------------------------------------------*/
/* Exported variables --------------------------------------------------------*/
extern float euler_angles[3];
extern uint8_t g_pose_valid;
extern uint8_t chassis_quat_valid;
extern float chassis_quat[4];
extern float g_yaw_g;
extern float g_pitch_b2c;
extern uint8_t g_pose_valid;
/* Exported function prototypes ----------------------------------------------*/
extern void ImuInit();
extern void ImuUpdate();
extern void Imu_Send_YawFeedback(void);
extern void Imu_Parse_ChassisQuat(ChassisQuat_CANData Chassis_Quat);
extern void Imu_Calc_RelativePose(void);

#endif /* HOMEWORK_TASKS_IMU_TASK_HPP_ */