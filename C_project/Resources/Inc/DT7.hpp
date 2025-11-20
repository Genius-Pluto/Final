/**
 *******************************************************************************
 * @file      : DT7.h
 * @brief     : DT7遥控器接收解析模块C语言实现
 * @history   :
 *  Version     Date            Author          Note
 *  V1.0.0      2023-12-05      Caikunzhen      1. 完成测试
 *******************************************************************************
 * @attention :
 *******************************************************************************
 *  Copyright (c) 2023 Hello World Team, Zhejiang University.
 *  All Rights Reserved.
 *******************************************************************************
 */
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef HW_COMPONENTS_DEVICES_REMOTE_CONTROL_DT7_H_
#define HW_COMPONENTS_DEVICES_REMOTE_CONTROL_DT7_H_

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif
/* Exported macro ------------------------------------------------------------*/
// 拨杆状态枚举
typedef enum {
    kSwitchStateUp = 1u,    // 上
    kSwitchStateMid = 3u,   // 中
    kSwitchStateDown = 2u   // 下
} SwitchState;

/* Exported constants --------------------------------------------------------*/
#define kRcRxDataLen 18u    // 遥控器接收数据长度

/* Exported types ------------------------------------------------------------*/
// 键盘按键联合体（与原C++版本位域布局一致）
typedef union {
    uint16_t data;
    struct {
        uint16_t W : 1;
        uint16_t S : 1;
        uint16_t A : 1;
        uint16_t D : 1;
        uint16_t SHIFT : 1;
        uint16_t CTRL : 1;
        uint16_t Q : 1;
        uint16_t E : 1;
        uint16_t R : 1;
        uint16_t F : 1;
        uint16_t G : 1;
        uint16_t Z : 1;
        uint16_t X : 1;
        uint16_t C : 1;
        uint16_t V : 1;
        uint16_t B : 1;
    };
} KeyUnion;

// DT7设备结构体（替代C++类）
typedef struct {
    // 私有成员（C语言无访问控制，通过命名和接口隐藏）
    float rc_lv;         // 遥控器左摇杆竖直值，[-1, 1]
    float rc_lh;         // 遥控器左摇杆水平值，[-1, 1]
    float rc_rv;         // 遥控器右摇杆竖直值，[-1, 1]
    float rc_rh;         // 遥控器右摇杆水平值，[-1, 1]
    float rc_wheel;      // 遥控器拨轮值，[-1, 1]
    
    SwitchState rc_l_switch;  // 遥控器左拨杆值
    SwitchState rc_r_switch;  // 遥控器右拨杆值
    
    bool mouse_l_btn;    // 鼠标左键是否按下
    bool mouse_r_btn;    // 鼠标右键是否按下
    int16_t mouse_x;     // 鼠标x轴数值
    int16_t mouse_y;     // 鼠标y轴数值
    int16_t mouse_z;     // 鼠标z轴数值
    
    KeyUnion key;        // 键盘按键
    
} DT7;

/* Exported function prototypes ----------------------------------------------*/

/**
 * @brief  解析遥控器接收数据
 * @param  self ：DT7实例指针
 * @param  rx_data ：接收数据缓冲区（长度必须为kRcRxDataLen）
 */
void DT7_Decode(DT7* self, const uint8_t rx_data[kRcRxDataLen]);

/**
 * @brief  获取左摇杆竖直值
 * @param  self ：DT7实例指针
 * @return float ：[-1, 1]范围的数值
 */
float DT7_RcLv(const DT7* self);

/**
 * @brief  获取左摇杆水平值
 * @param  self ：DT7实例指针
 * @return float ：[-1, 1]范围的数值
 */
float DT7_RcLh(const DT7* self);

/**
 * @brief  获取右摇杆竖直值
 * @param  self ：DT7实例指针
 * @return float ：[-1, 1]范围的数值
 */
float DT7_RcRv(const DT7* self);

/**
 * @brief  获取右摇杆水平值
 * @param  self ：DT7实例指针
 * @return float ：[-1, 1]范围的数值
 */
float DT7_RcRh(const DT7* self);

/**
 * @brief  获取拨轮值
 * @param  self ：DT7实例指针
 * @return float ：[-1, 1]范围的数值
 */
float DT7_RcWheel(const DT7* self);

/**
 * @brief  获取左拨杆状态
 * @param  self ：DT7实例指针
 * @return SwitchState ：拨杆状态枚举值
 */
SwitchState DT7_RcLSwitch(const DT7* self);

/**
 * @brief  获取右拨杆状态
 * @param  self ：DT7实例指针
 * @return SwitchState ：拨杆状态枚举值
 */
SwitchState DT7_RcRSwitch(const DT7* self);

/**
 * @brief  获取鼠标X轴数值
 * @param  self ：DT7实例指针
 * @return int16_t ：鼠标X轴原始数值
 */
int16_t DT7_MouseX(const DT7* self);

/**
 * @brief  获取鼠标Y轴数值
 * @param  self ：DT7实例指针
 * @return int16_t ：鼠标Y轴原始数值
 */
int16_t DT7_MouseY(const DT7* self);

/**
 * @brief  获取鼠标Z轴数值
 * @param  self ：DT7实例指针
 * @return int16_t ：鼠标Z轴原始数值
 */
int16_t DT7_MouseZ(const DT7* self);

/**
 * @brief  获取鼠标左键状态（可重置）
 * @param  self ：DT7实例指针
 * @param  reset ：true-读取后重置状态，false-仅读取不重置
 * @return bool ：true-按下，false-未按下
 */
bool DT7_MouseLBtn(DT7* self, bool reset);

/**
 * @brief  获取鼠标右键状态（可重置）
 * @param  self ：DT7实例指针
 * @param  reset ：true-读取后重置状态，false-仅读取不重置
 * @return bool ：true-按下，false-未按下
 */
bool DT7_MouseRBtn(DT7* self, bool reset);

/**
 * @brief  获取W键状态（可重置）
 * @param  self ：DT7实例指针
 * @param  reset ：true-读取后重置状态，false-仅读取不重置
 * @return bool ：true-按下，false-未按下
 */
bool DT7_KeyW(DT7* self, bool reset);

/**
 * @brief  获取S键状态（可重置）
 * @param  self ：DT7实例指针
 * @param  reset ：true-读取后重置状态，false-仅读取不重置
 * @return bool ：true-按下，false-未按下
 */
bool DT7_KeyS(DT7* self, bool reset);

/**
 * @brief  获取A键状态（可重置）
 * @param  self ：DT7实例指针
 * @param  reset ：true-读取后重置状态，false-仅读取不重置
 * @return bool ：true-按下，false-未按下
 */
bool DT7_KeyA(DT7* self, bool reset);

/**
 * @brief  获取D键状态（可重置）
 * @param  self ：DT7实例指针
 * @param  reset ：true-读取后重置状态，false-仅读取不重置
 * @return bool ：true-按下，false-未按下
 */
bool DT7_KeyD(DT7* self, bool reset);

/**
 * @brief  获取SHIFT键状态（可重置）
 * @param  self ：DT7实例指针
 * @param  reset ：true-读取后重置状态，false-仅读取不重置
 * @return bool ：true-按下，false-未按下
 */
bool DT7_KeyShift(DT7* self, bool reset);

/**
 * @brief  获取CTRL键状态（可重置）
 * @param  self ：DT7实例指针
 * @param  reset ：true-读取后重置状态，false-仅读取不重置
 * @return bool ：true-按下，false-未按下
 */
bool DT7_KeyCtrl(DT7* self, bool reset);

/**
 * @brief  获取Q键状态（可重置）
 * @param  self ：DT7实例指针
 * @param  reset ：true-读取后重置状态，false-仅读取不重置
 * @return bool ：true-按下，false-未按下
 */
bool DT7_KeyQ(DT7* self, bool reset);

/**
 * @brief  获取E键状态（可重置）
 * @param  self ：DT7实例指针
 * @param  reset ：true-读取后重置状态，false-仅读取不重置
 * @return bool ：true-按下，false-未按下
 */
bool DT7_KeyE(DT7* self, bool reset);

/**
 * @brief  获取R键状态（可重置）
 * @param  self ：DT7实例指针
 * @param  reset ：true-读取后重置状态，false-仅读取不重置
 * @return bool ：true-按下，false-未按下
 */
bool DT7_KeyR(DT7* self, bool reset);

/**
 * @brief  获取F键状态（可重置）
 * @param  self ：DT7实例指针
 * @param  reset ：true-读取后重置状态，false-仅读取不重置
 * @return bool ：true-按下，false-未按下
 */
bool DT7_KeyF(DT7* self, bool reset);

/**
 * @brief  获取G键状态（可重置）
 * @param  self ：DT7实例指针
 * @param  reset ：true-读取后重置状态，false-仅读取不重置
 * @return bool ：true-按下，false-未按下
 */
bool DT7_KeyG(DT7* self, bool reset);

/**
 * @brief  获取Z键状态（可重置）
 * @param  self ：DT7实例指针
 * @param  reset ：true-读取后重置状态，false-仅读取不重置
 * @return bool ：true-按下，false-未按下
 */
bool DT7_KeyZ(DT7* self, bool reset);

/**
 * @brief  获取X键状态（可重置）
 * @param  self ：DT7实例指针
 * @param  reset ：true-读取后重置状态，false-仅读取不重置
 * @return bool ：true-按下，false-未按下
 */
bool DT7_KeyX(DT7* self, bool reset);

/**
 * @brief  获取C键状态（可重置）
 * @param  self ：DT7实例指针
 * @param  reset ：true-读取后重置状态，false-仅读取不重置
 * @return bool ：true-按下，false-未按下
 */
bool DT7_KeyC(DT7* self, bool reset);

/**
 * @brief  获取V键状态（可重置）
 * @param  self ：DT7实例指针
 * @param  reset ：true-读取后重置状态，false-仅读取不重置
 * @return bool ：true-按下，false-未按下
 */
bool DT7_KeyV(DT7* self, bool reset);

/**
 * @brief  获取B键状态（可重置）
 * @param  self ：DT7实例指针
 * @param  reset ：true-读取后重置状态，false-仅读取不重置
 * @return bool ：true-按下，false-未按下
 */
bool DT7_KeyB(DT7* self, bool reset);

#ifdef __cplusplus
}
#endif

#endif /* HW_COMPONENTS_DEVICES_REMOTE_CONTROL_DT7_H_ */