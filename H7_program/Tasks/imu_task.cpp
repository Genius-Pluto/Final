/**
*******************************************************************************
 * @file      :imu_task.cpp
* @brief     : IMU数据处理任务
* @history   :
*  Version     Date            Author          Note
*  V0.9.0      2024-09-08      Jinletian       1. Create this file.
*******************************************************************************
* @attention :
*******************************************************************************
*  Copyright (c) 2024 Hello World Team，Zhejiang University.
*  All Rights Reserved.
*******************************************************************************
*/
/* Includes ------------------------------------------------------------------*/
#include "imu_task.hpp"

#include "imu.hpp"
#include "mahony.hpp"
#include "spi.h"
#include "HW_fdcan.hpp"  // 用于FDCAN接收底盘四元数、发送偏航角反馈
#include "can_protocol.h"// 协议定义
#include "tick.hpp"      // 定时发送用

/* Private macro -------------------------------------------------------------*/
#define GIMBAL_QUAT_SEND_PERIOD 1 // 偏航角反馈发送周期（1ms=1000Hz）

/* Private constants ---------------------------------------------------------*/
/* Private types -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
hello_world::imu::BMI088 *bmi088_ptr = nullptr;
hello_world::ahrs::Mahony *mahony_ptr = nullptr;
float acc_data[3] = {0.0f}, gyro_data[3] = {0.0f}, temp = 0.0f;
float quat[4] = {1.0f, 0.0f, 0.0f, 0.0f};
/* External variables --------------------------------------------------------*/
float euler_angles[3]; // 云台自身欧拉角（相对大地）
ChassisQuat_CANData chassis_quat_rx = {0};
float chassis_quat[4] = {1.0f, 0.0f, 0.0f, 0.0f}; // 底盘四元数（相对大地）
uint8_t chassis_quat_valid = 0;
// 解算结果（云台相对底盘）
float g_yaw_g = 0.0f;    // 偏航角（rad）
float g_pitch_b2c = 0.0f; // 枪口俯仰角（rad）
uint8_t g_pose_valid = 0; // 姿态解算有效标志

/* Private function prototypes -----------------------------------------------*/
void Quat2Euler(float *quat, float *euler);

/**
 * @brief       IMU 初始化
 * @retval       None
 */
void ImuInit() {
  hello_world::imu::BMI088HWConfig default_params = {
      .hspi = &hspi2,
      .acc_cs_port = GPIOC,
      .acc_cs_pin = GPIO_PIN_0,
      .gyro_cs_port = GPIOC,
      .gyro_cs_pin = GPIO_PIN_3,
  };
  float rot_mat_flatten[9] = {1.0f, 0.0f, 0.0f, 0.0f, 1.0f,
                              0.0f, 0.0f, 0.0f, 1.0f};

  /**< Mahony 滤波器参数 */
  float mahony_kp = 0.5f;
  float mahony_ki = 0.0f;
  float mahony_init_quat[4] = {1.0f, 0.0f, 0.0f, 0.0f};
  float sample_freq = 1000.0f;
  bmi088_ptr = new hello_world::imu::BMI088(default_params, rot_mat_flatten);
  bmi088_ptr->imuInit();
  mahony_ptr = new hello_world::ahrs::Mahony(mahony_init_quat, sample_freq,
                                             mahony_kp, mahony_ki);
}

/**
 * @brief       IMU 更新
 * @retval       None
 */
void ImuUpdate() {
  if (bmi088_ptr == nullptr || mahony_ptr == nullptr) return;

  // 1. 读取云台自身BMI数据，解算自身四元数（相对大地）
  bmi088_ptr->getData(acc_data, gyro_data, &temp);
  mahony_ptr->update(acc_data, gyro_data);
  mahony_ptr->getQuat(quat);
  Quat2Euler(quat, euler_angles);

  // 2. 解算云台相对底盘的偏航角和俯仰角
  Imu_Calc_RelativePose();

}

/**
 * @brief       四元数转欧拉角
 * @param        q: 四元数，[w, x, y, z]
 * @param        euler: 欧拉角，[yaw, pitch, roll]，单位：rad
 * @retval       None
 */
void Quat2Euler(float *quat, float *euler) {
  arm_atan2_f32(quat[0] * quat[1] + quat[2] * quat[3],
                quat[0] * quat[0] + quat[3] * quat[3] - 0.5f, euler + 2);
  float sinp = 2 * (quat[0] * quat[2] - quat[3] * quat[1]);
  if (sinp > 1.0f)
    sinp = 1.0;
  else if (sinp < -1.0f)
    sinp = -1.0f;
  euler[1] = asinf(sinp);
  arm_atan2_f32(quat[0] * quat[3] + quat[1] * quat[2],
                quat[0] * quat[0] + quat[1] * quat[1] - 0.5f, euler + 0);
}

/**
 * @brief       四元数共轭（q_out = q_in*）
 * @param        q_out: 输出共轭四元数
 * @param        q_in: 输入原始四元数
 * @retval       None
 */
void Quaternion_Conjugate(float *q_out, const float *q_in) {
    q_out[0] = q_in[0];    // w不变
    q_out[1] = -q_in[1];   // x取反
    q_out[2] = -q_in[2];   // y取反
    q_out[3] = -q_in[3];   // z取反
}

/**
 * @brief       四元数乘法（q_out = q1 ⊗ q2）
 * @param        q_out: 输出结果四元数
 * @param        q1: 第一个四元数（左乘）
 * @param        q2: 第二个四元数（右乘）
 * @retval       None
 */
void Quaternion_Multiply(float *q_out, const float *q1, const float *q2) {
    q_out[0] = q1[0]*q2[0] - q1[1]*q2[1] - q1[2]*q2[2] - q1[3]*q2[3];
    q_out[1] = q1[0]*q2[1] + q1[1]*q2[0] + q1[2]*q2[3] - q1[3]*q2[2];
    q_out[2] = q1[0]*q2[2] - q1[1]*q2[3] + q1[2]*q2[0] + q1[3]*q2[1];
    q_out[3] = q1[0]*q2[3] + q1[1]*q2[2] - q1[2]*q2[1] + q1[3]*q2[0];
}

/**
 * @brief       解析底盘四元数（
 * @param        data: CAN接收数据缓冲区
 * @param        len: 数据长度
 * @retval       None
 */
extern void Imu_Parse_ChassisQuat(ChassisQuat_CANData Chassis_Quat) {

    // 2. int16_t→float（还原四元数，缩放因子10000）
    chassis_quat[0] = int16_to_float(Chassis_Quat.qw, QUAT_SCALE_FACTOR);
    chassis_quat[1] = int16_to_float(Chassis_Quat.qx, QUAT_SCALE_FACTOR);
    chassis_quat[2] = int16_to_float(Chassis_Quat.qy, QUAT_SCALE_FACTOR);
    chassis_quat[3] = int16_to_float(Chassis_Quat.qz, QUAT_SCALE_FACTOR);

    // 3. 四元数归一化（避免传输误差导致模长偏离1）
    float norm = sqrt(chassis_quat[0]*chassis_quat[0] + chassis_quat[1]*chassis_quat[1] +
                      chassis_quat[2]*chassis_quat[2] + chassis_quat[3]*chassis_quat[3]);
    if (norm > 0.0001f) {
        chassis_quat[0] /= norm;
        chassis_quat[1] /= norm;
        chassis_quat[2] /= norm;
        chassis_quat[3] /= norm;
    }

    // 4. 标记底盘四元数有效
    chassis_quat_valid = 1;
}

/**
 * @brief       四元数运算解算相对姿态（云台相对底盘）
 * @note        核心公式：q_b2c = q_gimbal ⊗ q_chassis*
 *              q_gimbal：云台相对大地四元数
 *              q_chassis*：底盘相对大地四元数的共轭
 *              q_b2c：云台相对底盘四元数→转欧拉角得到yaw_g/pitch_b2c
 * @retval       None
 */
extern void Imu_Calc_RelativePose(void) {

    if (!chassis_quat_valid) {
        g_pose_valid = 0;
        return;
    }

    // 1. 计算底盘四元数的共轭 q_chassis
    float q_chassis_conj[4];
    Quaternion_Conjugate(q_chassis_conj, chassis_quat);

    // 2. 云台相对底盘的四元数 
    float q_b2c[4];
    Quaternion_Multiply(q_b2c, q_chassis_conj, quat);

    // 3. 四元数归一化
    float norm = sqrt(q_b2c[0]*q_b2c[0] + q_b2c[1]*q_b2c[1] +
                      q_b2c[2]*q_b2c[2] + q_b2c[3]*q_b2c[3]);
    if (norm < 0.0001f) {
        g_pose_valid = 0;
        return;
    }
    q_b2c[0] /= norm;
    q_b2c[1] /= norm;
    q_b2c[2] /= norm;
    q_b2c[3] /= norm;

    // 4. 相对四元数转欧拉角
    float relative_euler[3]; // [yaw, pitch, roll]
    Quat2Euler(q_b2c, relative_euler);

    // 5. 赋值解算结果（限制角度范围：-π~π）
    g_yaw_g = relative_euler[0];
    if (g_yaw_g > M_PI) g_yaw_g -= 2*M_PI;
    else if (g_yaw_g < -M_PI) g_yaw_g += 2*M_PI;

    g_pitch_b2c = relative_euler[1];
    if (g_pitch_b2c > M_PI/2) g_pitch_b2c = M_PI/2; // 限制俯仰角范围（避免过度翻转）
    else if (g_pitch_b2c < -M_PI/2) g_pitch_b2c = -M_PI/2;

    // 6. 标记姿态有效
    g_pose_valid = 1;
}

/**
 * @brief       发送偏航角反馈到底盘（FDCAN1发送）
 * @retval       None
 */
extern void Imu_Send_YawFeedback(void) {
    GimbalYaw_FeedbackData feedback;
    uint8_t tx_buf[sizeof(GimbalYaw_FeedbackData)];

    feedback.yaw_g = float_to_int16(g_yaw_g, YAW_SCALE_FACTOR, -32767, 32767);
    feedback.pitch_g = float_to_int16(g_pitch_b2c, YAW_SCALE_FACTOR, INT16_MIN_VAL, INT16_MAX_VAL);
    feedback.valid = g_pose_valid ? 1 : 0;

    memcpy(tx_buf, &feedback, sizeof(GimbalYaw_FeedbackData));

    FDCAN_Send_Msg(&hfdcan1, tx_buf, CAN_ID_GIMBAL_YAW_FEEDBACK, sizeof(GimbalYaw_FeedbackData));
}

