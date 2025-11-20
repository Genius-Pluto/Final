#ifdef __cplusplus
extern "C" {
#endif
#ifndef _HW_CAN_H_
#define _HW_CAN_H_
/* ------------------------------ Include ------------------------------ */
#include "stm32f407xx.h"
#include "stm32f4xx.h"
#include "system_user.hpp"

#include "can_protocol.h"
#include "can.h"
#include "dm4310_drv.hpp"
/* ------------------------------ Macro Definition
 * ------------------------------ */

/* ------------------------------ Type Definition ------------------------------
 */

/* ------------------------------ Extern Global Variable
 * ------------------------------ */
extern GimbalYaw_FeedbackData Gimbal_Feedback_data;
extern Joint_Motor_t YAW_ctrl;

/* ------------------------------ Function Declaration (used in other .c files)
 * ------------------------------ */

void CanFilter_Init(CAN_HandleTypeDef *hcan);

void CAN_Send_Msg(CAN_HandleTypeDef *hcan, uint8_t *msg, uint32_t id,
                  uint8_t len);

#endif
#ifdef __cplusplus
}
#endif