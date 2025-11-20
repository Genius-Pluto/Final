/**
*******************************************************************************
* @file      :main_task.cpp
* @brief     :主任务文件（集成M3508+C620电调+麦轮解算+PID控制）
* @history   :
*  Version     Date            Author          Note
*******************************************************************************
* @attention :
*******************************************************************************
*  Copyright (c) 2024 Hello World Team，Zhejiang University.
*  All Rights Reserved.
********************************************************************************/

/* Includes ------------------------------------------------------------------*/
#include "main_task.hpp"
#include "system_user.hpp"

#include "DT7.hpp"
#include "HW_can.hpp"
#include "dm4310_drv.hpp"
#include "m3508_drv.hpp"  // 适配C620电调的M3508驱动
#include "omni_wheel_calc.h"
#include "pid_controller.h"
#include "iwdg.h"
#include "math.h"
#include "can_protocol.h"
#include "imu_task.hpp"
/* Private macro -------------------------------------------------------------*/
// 控制参数（适配C620电调）
#define RC_DEAD_ZONE        0.05f   // 遥控器死区
#define RC_WHEEL_DEAD_ZONE 0.05f //拨轮死区
#define CONTROL_PERIOD      10      // 控制周期 (ms)
#define MAX_CHASSIS_VX      1.0f    // 底盘最大前进速度 (m/s)
#define MAX_CHASSIS_VY      1.0f    // 底盘最大左右速度 (m/s)
#define MAX_CHASSIS_VW      1.5f    // 底盘最大旋转速度 (rad/s)
#define MAX_GIMBAL_VW       1.5f    // 云台最大旋转速度 (rad/s)
#define MAX_MOTOR_CURRENT   15.0f   // 电机最大电流 (A)，C620最大20A，留余量
#define MIN_MOTOR_CURRENT   -15.0f  // 电机最小电流 (A)
#define PITCH_MIN_RAD        0      // 云台pitch电机角度最小值
#define PITCH_MAX_RAD       M_PI/2  // 云台pitch电机角度最大值   
#define MAX_GIMBAL_YAW_VEL 2.0f
/* Private constants ---------------------------------------------------------*/
/* Private types -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
uint32_t tick = 0;
float pitch_target = 0.0f;
float yaw_rad;
float i1 = 0.0f, i2 = 0.0f, i3 = 0.0f, i4 = 0.0f; 
// PID控制器（速度→电流闭环，输出为电流指令A）
PID_HandleTypeDef wheel1_pid;
PID_HandleTypeDef wheel2_pid;
PID_HandleTypeDef wheel3_pid;
PID_HandleTypeDef wheel4_pid;

PID_HandleTypeDef gimbal_yaw_pid;
PID_HandleTypeDef chassis_follow_pid;

M3508_Motor_t wheel1_motor = {0};
M3508_Motor_t wheel2_motor = {0};
M3508_Motor_t wheel3_motor = {0};
M3508_Motor_t wheel4_motor = {0};

// 底盘控制数据
Chassis_Ctrl_t chassis_ctrl = {
  .speed_input = {0.0f, 0.0f, 0.0f},
  .wheel_speed = {0.0f, 0.0f, 0.0f, 0.0f},
  .mode = MODE_SEPARATE,
  .enabled = 1
};
ChassisGimbalVel_CANData chassis_gimbal_vel {
    0, // 0.01rad/s → 实际值
    0,// 预留
    1 // 使能标志
};

/* External variables --------------------------------------------------------*/
extern CAN_RxHeaderTypeDef rx_header1, rx_header2;
extern float chassis_quat[4];
/* Private function prototypes -----------------------------------------------*/
void M3508_Motor_Init(void);                          // M3508电机初始化
void PID_Controller_Init(void);                       // PID控制器初始化（速度→电流）
void RC_Parse_Chassis_Cmd(const DT7 *rc, Chassis_Ctrl_t *ctrl, ChassisGimbalVel_CANData *chassis_gimbal_vel); // 遥控器指令解析
void Chassis_Control_Loop(const Chassis_Ctrl_t *ctrl, float gimbal_yaw); // 底盘控制主循环
void Gimbal_Control_Loop(const Chassis_Ctrl_t *ctrl, ChassisGimbalVel_CANData *chassis_gimbal_vel); //云台控制主循环
void CAN_Send_ChassisQuat();
void Chassis_Map_Gimbal2Chassis(float *v_g, GimbalYaw_FeedbackData *Gimbal_Feedback_data, Chassis_Ctrl_t *ctrl);
void CAN_Send_Yaw_Feedback(ChassisGimbalVel_CANData *chassis_gimbal_vel);
float RC_Map(float x, float in_min, float in_max, float out_min, float out_max);
float constrainf(float x, float min, float max);
static const uint8_t kRxBufLen = kRcRxDataLen;
static uint8_t rx_buf[kRxBufLen];
DT7 *rc_ptr;

/**
 * @brief  机器人初始化（电机+PID）
 * @retval None
 */
void RobotInit(void) {
  rc_ptr = new DT7();
  M3508_Motor_Init();  
  PID_Controller_Init(); 
  ImuInit();
}

void M3508_Motor_Init(void) {
  m3508_motor_init(&wheel1_motor, 1);
  m3508_motor_init(&wheel2_motor, 2);
  m3508_motor_init(&wheel3_motor, 3);
  m3508_motor_init(&wheel4_motor, 4);
}

void PID_Controller_Init(void) {
  PID_Init(&wheel1_pid, PID_POSITION, 4.0f, 0.2f, 0.0f, MAX_MOTOR_CURRENT, MIN_MOTOR_CURRENT, 2.0f);
  PID_Init(&wheel2_pid, PID_POSITION, 4.0f, 0.2f, 0.0f, MAX_MOTOR_CURRENT, MIN_MOTOR_CURRENT, 2.0f);
  PID_Init(&wheel3_pid, PID_POSITION, 4.0f, 0.2f, 0.0f, MAX_MOTOR_CURRENT, MIN_MOTOR_CURRENT, 2.0f);
  PID_Init(&wheel4_pid, PID_POSITION, 4.0f, 0.2f, 0.0f, MAX_MOTOR_CURRENT, MIN_MOTOR_CURRENT, 2.0f);
  PID_Init(&gimbal_yaw_pid, PID_POSITION, 1.0f, 0.1f, 0.05f, MAX_GIMBAL_VW, 0.0f, 2.0f);
  PID_Init(&chassis_follow_pid, PID_POSITION, 8.0f, 2.0f, 0.0f, MAX_CHASSIS_VW, -MAX_CHASSIS_VW, 1.0f);
}

/**
 * @brief  主初始化
 * @retval None
 */
void MainInit(void) {
  RobotInit();

  // 开启CAN1和CAN2
  CanFilter_Init(&hcan1);
  HAL_CAN_Start(&hcan1);
  HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);

  CanFilter_Init(&hcan2);
  HAL_CAN_Start(&hcan2);
  HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO1_MSG_PENDING);

  // 开启遥控器接收
  HAL_UARTEx_ReceiveToIdle_DMA(&huart3, rx_buf, kRxBufLen);

  // 开启定时器（10ms周期）
  HAL_TIM_Base_Start_IT(&htim6);
}

/**
 * @brief  主任务（10ms周期，底盘控制核心）
 * @retval None
 */
void MainTask(void) {
  tick++;
  if(tick<1000){
    static uint8_t zero_cmd[8] = {0};
    CAN_Send_Msg(&hcan2,zero_cmd,0x200,8);
    mit_ctrl(&hcan1,3,0,0,0,0,0);
  }else{
    ImuUpdate();
    CAN_Send_ChassisQuat();
    CAN_Send_Yaw_Feedback(&chassis_gimbal_vel);
    Chassis_Control_Loop(&chassis_ctrl, &Gimbal_Feedback_data); // 底盘控制主循环
    Gimbal_Control_Loop(&chassis_ctrl, &chassis_gimbal_vel); // 云台控制主循环
  }
}

/**
 * @brief  定时器周期回调函数
 * @param  htim: 定时器句柄
 * @retval None
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
  if (htim == &htim6) {
    MainTask();
  }
}

/**
 * @brief  遥控器接收回调函数（刷新看门狗）
 * @param  huart: UART句柄
 * @param  Size: 接收数据长度
 * @retval None
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
  if (huart == &huart3) {
    if (Size == kRcRxDataLen) {
      HAL_IWDG_Refresh(&hiwdg);  // 刷新看门狗
      DT7_Decode(rc_ptr,rx_buf);    // 解析遥控器数据
      RC_Parse_Chassis_Cmd(rc_ptr, &chassis_ctrl, &chassis_gimbal_vel); // 解析遥控器指令
    }
    HAL_UARTEx_ReceiveToIdle_DMA(&huart3, rx_buf, kRxBufLen);
  }
}


void CAN_Send_ChassisQuat() {
     uint8_t send_buf[8];
    for (uint8_t i = 0; i < 4; i++) {
        int16_t data_16bit = float_to_int16(chassis_quat[i], QUAT_SCALE_FACTOR, INT16_MIN_VAL, INT16_MAX_VAL);
        send_buf[2 * i]     = (uint8_t)(data_16bit >> 8);  // 高8位
        send_buf[2 * i + 1] = (uint8_t)(data_16bit & 0xFF); // 低8位
    }
    CAN_Send_Msg(&hcan1, send_buf, CAN_ID_CHASSIS_QUAT, 8);
}

void CAN_Send_Yaw_Feedback(ChassisGimbalVel_CANData *chassis_gimbal_vel) {
    if (chassis_gimbal_vel == NULL) return; 

    uint8_t send_buf[8] = {0}; 
    chassis_gimbal_vel->pitch_vel = float_to_uint(pitch_target, 0.0f, M_PI/4, 16);

    // 1. 填充yaw_vel
    send_buf[0] = (uint8_t)(chassis_gimbal_vel->yaw_vel & 0xFF);        // 低8位
    send_buf[1] = (uint8_t)((chassis_gimbal_vel->yaw_vel >> 8) & 0xFF); // 高8位

    // 2. 填充pitch_vel
    send_buf[2] = (uint8_t)(chassis_gimbal_vel->pitch_vel & 0xFF);      // 低8位
    send_buf[3] = (uint8_t)((chassis_gimbal_vel->pitch_vel >> 8) & 0xFF); // 高8位

    send_buf[4] = chassis_gimbal_vel->enable;

    CAN_Send_Msg(&hcan1, send_buf, CAN_ID_CHASSIS_GIMBAL_VEL, 8);
}

void RC_Parse_Chassis_Cmd(const DT7 *rc, Chassis_Ctrl_t *ctrl, 
                          ChassisGimbalVel_CANData *chassis_gimbal_vel) {
    if (rc == NULL || ctrl == NULL || chassis_gimbal_vel == NULL ) {
        return;
    }

    float v[3] = {0.0f};  // 底盘速度数组

 
    // 纵向速度 vx
    float rc_lv = DT7_RcLv(rc);
    if (fabs(rc_lv) < RC_DEAD_ZONE) {
        rc_lv = 0.0f;
    }
    v[0] = rc_lv * MAX_CHASSIS_VX;

    // 横向速度 vy（
    float rc_lh = DT7_RcLh(rc);
    if (fabs(rc_lh) < RC_DEAD_ZONE) {
        rc_lh = 0.0f;
    }
    v[1] = rc_lh * MAX_CHASSIS_VY;

    // 底盘旋转角速度 vw
    float rc_wheel = DT7_RcWheel(rc);
    v[2] = rc_wheel * MAX_CHASSIS_VW;  

    // 云台Yaw角速度
    float rc_rh = DT7_RcRh(rc);
    if (fabs(rc_rh) < RC_DEAD_ZONE) {
        rc_rh = 0.0f;
    }
    float yaw_vel_rad = rc_rh * MAX_GIMBAL_YAW_VEL;  // Yaw最大角速度（rad/s）
    chassis_gimbal_vel->yaw_vel = float_to_int16(yaw_vel_rad, VEL_SCALE_FACTOR, INT16_MIN_VAL, INT16_MAX_VAL);

    // 云台Pitch位置
    float rc_rv = DT7_RcRv(rc);
    if (fabs(rc_rv) < RC_DEAD_ZONE) {
        rc_rv = 0.0f;
    }
    pitch_target = RC_Map(rc_rv, -1.0f, 1.0f, PITCH_MIN_RAD, PITCH_MAX_RAD);

    // 左拨杆
    SwitchState left_switch = DT7_RcLSwitch(rc);
    if (left_switch == kSwitchStateUp) {
        ctrl->enabled = 1;
    } else if (left_switch == kSwitchStateDown) {
        ctrl->enabled = 0;
        v[0] = v[1] = v[2] = 0.0f;
        chassis_gimbal_vel->pitch_vel = 0.0f;
        chassis_gimbal_vel->yaw_vel = 0;
    }

    SwitchState right_switch = DT7_RcRSwitch(rc);
    switch (right_switch) {
        case kSwitchStateUp:    // 小陀螺模式
            ctrl->mode = MODE_GYRO;
            break;
        case kSwitchStateMid:   // 分离模式
            ctrl->mode = MODE_SEPARATE;
            break;
        case kSwitchStateDown:  // 跟随模式
            ctrl->mode = MODE_FOLLOW;
            break;
        default:
            ctrl->mode = MODE_SEPARATE;
            break;
    }

    Chassis_Map_Gimbal2Chassis(v, &Gimbal_Feedback_data, ctrl);
}

void Chassis_Map_Gimbal2Chassis(float *v_g, GimbalYaw_FeedbackData *Gimbal_Feedback_data, Chassis_Ctrl_t *ctrl) {

    // 1. 计算旋转矩阵系数
    float yaw_rad = int16_to_float(Gimbal_Feedback_data->yaw_g, YAW_SCALE_FACTOR);
    float cos_yaw = cosf(yaw_rad);
    float sin_yaw = sinf(yaw_rad);

    // 2. 线速度映射
    ctrl->speed_input.vx = v_g[0] * cos_yaw - v_g[1] * sin_yaw;
    ctrl->speed_input.vy = v_g[0] * sin_yaw + v_g[1] * cos_yaw;

    // 3. 角速度映射
    ctrl->speed_input.vw = v_g[2];
}

void Chassis_Control_Loop(const Chassis_Ctrl_t *ctrl, const GimbalYaw_FeedbackData *Gimbal_Feedback_data) {
    if (ctrl == NULL) return;
    Chassis_Speed_Input_t final_speed_input = ctrl->speed_input;

    switch (ctrl->mode) {
        case MODE_GYRO:
            final_speed_input.vw += 0.5f;  // 小陀螺模式角速度放大
            break;
        
        case MODE_SEPARATE:
            // 分离模式
            break;
        
        case MODE_FOLLOW:
            // 跟随模式
            yaw_rad = int16_to_float(Gimbal_Feedback_data->yaw_g, YAW_SCALE_FACTOR);
            final_speed_input.vw = PID_Calc(&chassis_follow_pid, 0.0f, yaw_rad);
            break;
        
        default:
            final_speed_input = ctrl->speed_input;
            break;
    }

    Omni_Wheel_Speed_Calc(&final_speed_input, (Wheel_Speed_Output_t *)&ctrl->wheel_speed);

    if (ctrl->enabled) {
        i1 = PID_Calc(&wheel1_pid, ctrl->wheel_speed.wheel1_speed, wheel1_motor.speed);
        i2 = PID_Calc(&wheel2_pid, ctrl->wheel_speed.wheel2_speed, wheel2_motor.speed);
        i3 = PID_Calc(&wheel3_pid, ctrl->wheel_speed.wheel3_speed, wheel3_motor.speed);
        i4 = PID_Calc(&wheel4_pid, ctrl->wheel_speed.wheel4_speed, wheel4_motor.speed);

        m3508_send_multi_current_cmd(&hcan2, i1, i2, i3, i4);
    } else {
        m3508_send_multi_current_cmd(&hcan2, 0.0f, 0.0f, 0.0f, 0.0f);

        PID_Reset(&wheel1_pid);
        PID_Reset(&wheel2_pid);
        PID_Reset(&wheel3_pid);
        PID_Reset(&wheel4_pid);
        PID_Reset(&chassis_follow_pid); 
    }
}

void Gimbal_Control_Loop(const Chassis_Ctrl_t *ctrl,  ChassisGimbalVel_CANData *chassis_gimbal_vel) {
    chassis_gimbal_vel->pitch_vel -= ctrl->speed_input.vw ;
    float v1 = 0.0f;
    float target_yaw_vel = int16_to_float(chassis_gimbal_vel->yaw_vel, VEL_SCALE_FACTOR);
    float feedback_yaw_vel = YAW_ctrl.para.vel;
    v1 = PID_Calc(&gimbal_yaw_pid, target_yaw_vel, feedback_yaw_vel);
    mit_ctrl(&hcan1,3,0,0.0f,0.0f,0.0f,v1);
}


float RC_Map(float x, float in_min, float in_max, float out_min, float out_max) {
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

float constrainf(float x, float min, float max) {
    if (x < min) return min;
    else if (x > max) return max;
    else return x;
}