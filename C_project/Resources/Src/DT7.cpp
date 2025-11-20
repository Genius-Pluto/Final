/**
 *******************************************************************************
 * @file      : DT7.c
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
#include "DT7.hpp"
#include <stdlib.h>

/* Private macro -------------------------------------------------------------*/
/* Private constants ---------------------------------------------------------*/
// 遥控器解析偏移量和比例系数（与原C++完全一致）
static const uint16_t kRcOffset = 1024u;
static const float kRcRatio = 1.0f / 660.0f;

/* Private types -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
/* External variables --------------------------------------------------------*/
/* Private function prototypes -----------------------------------------------*/

/**
 * @brief  创建DT7实例
 * @return DT7* ：创建成功返回实例指针，失败返回NULL
 */
DT7* DT7_Create(void) {
    DT7* self = (DT7*)malloc(sizeof(DT7));
    if (self == NULL) {
        return NULL;
    }
    
    // 初始化成员变量（默认值，与原C++一致）
    self->rc_lv = 0.0f;
    self->rc_lh = 0.0f;
    self->rc_rv = 0.0f;
    self->rc_rh = 0.0f;
    self->rc_wheel = 0.0f;
    
    self->rc_l_switch = kSwitchStateMid;
    self->rc_r_switch = kSwitchStateMid;
    
    self->mouse_l_btn = false;
    self->mouse_r_btn = false;
    self->mouse_x = 0;
    self->mouse_y = 0;
    self->mouse_z = 0;
    
    self->key.data = 0x0000u;
    
    return self;
}

/**
 * @brief       将接收到的数据解包（与原C++ decode逻辑完全一致）
 * @param        self: DT7实例指针
 * @param        rx_data: 接收到的数据（长度必须为kRcRxDataLen）
 * @retval       None
 * @note        完全保留原C++的位运算、数据解析顺序和系数
 */
void DT7_Decode(DT7* self, const uint8_t rx_data[kRcRxDataLen]) {
    if (self == NULL || rx_data == NULL) {
        return;
    }
    
    uint16_t tmp;

    // 解析右摇杆水平值（rc_rh）
    tmp = (rx_data[0] | (rx_data[1] << 8)) & 0x07FF;
    self->rc_rh = (tmp - kRcOffset) * kRcRatio;
    
    // 解析右摇杆竖直值（rc_rv）
    tmp = ((rx_data[1] >> 3) | (rx_data[2] << 5)) & 0x07FF;
    self->rc_rv = (tmp - kRcOffset) * kRcRatio;
    
    // 解析左摇杆水平值（rc_lh）
    tmp = ((rx_data[2] >> 6) | (rx_data[3] << 2) | (rx_data[4] << 10)) & 0x07FF;
    self->rc_lh = (tmp - kRcOffset) * kRcRatio;
    
    // 解析左摇杆竖直值（rc_lv）
    tmp = ((rx_data[4] >> 1) | (rx_data[5] << 7)) & 0x07FF;
    self->rc_lv = (tmp - kRcOffset) * kRcRatio;
    
    // 解析拨轮值（rc_wheel）
    tmp = rx_data[16] | (rx_data[17] << 8);
    self->rc_wheel = (tmp - kRcOffset) * kRcRatio;

    // 解析左拨杆状态（rc_l_switch）
    self->rc_l_switch = (SwitchState)(((rx_data[5] >> 4) & 0x000C) >> 2);
    
    // 解析右拨杆状态（rc_r_switch）
    self->rc_r_switch = (SwitchState)((rx_data[5] >> 4) & 0x0003);

    // 解析鼠标数据
    self->mouse_x = rx_data[6] | (rx_data[7] << 8);
    self->mouse_y = rx_data[8] | (rx_data[9] << 8);
    self->mouse_z = rx_data[10] | (rx_data[11] << 8);
    self->mouse_l_btn = (rx_data[12] != 0) ? true : false;  // 非0即为按下
    self->mouse_r_btn = (rx_data[13] != 0) ? true : false;  // 非0即为按下

    // 解析键盘数据
    self->key.data = rx_data[14] | (rx_data[15] << 8);
}

// --------------------------  getter函数实现  --------------------------
float DT7_RcLv(const DT7* self) {
    return (self != NULL) ? self->rc_lv : 0.0f;
}

float DT7_RcLh(const DT7* self) {
    return (self != NULL) ? self->rc_lh : 0.0f;
}

float DT7_RcRv(const DT7* self) {
    return (self != NULL) ? self->rc_rv : 0.0f;
}

float DT7_RcRh(const DT7* self) {
    return (self != NULL) ? self->rc_rh : 0.0f;
}

float DT7_RcWheel(const DT7* self) {
    return (self != NULL) ? self->rc_wheel : 0.0f;
}

SwitchState DT7_RcLSwitch(const DT7* self) {
    return (self != NULL) ? self->rc_l_switch : kSwitchStateMid;
}

SwitchState DT7_RcRSwitch(const DT7* self) {
    return (self != NULL) ? self->rc_r_switch : kSwitchStateMid;
}

int16_t DT7_MouseX(const DT7* self) {
    return (self != NULL) ? self->mouse_x : 0;
}

int16_t DT7_MouseY(const DT7* self) {
    return (self != NULL) ? self->mouse_y : 0;
}

int16_t DT7_MouseZ(const DT7* self) {
    return (self != NULL) ? self->mouse_z : 0;
}

bool DT7_MouseLBtn(DT7* self, bool reset) {
    if (self == NULL) return false;
    bool tmp = self->mouse_l_btn;
    if (reset) self->mouse_l_btn = false;
    return tmp;
}

bool DT7_MouseRBtn(DT7* self, bool reset) {
    if (self == NULL) return false;
    bool tmp = self->mouse_r_btn;
    if (reset) self->mouse_r_btn = false;
    return tmp;
}

// --------------------------  键盘按键函数实现  --------------------------
#define KEY_GETTER_IMPL(key_name, member) \
bool DT7_Key##key_name(DT7* self, bool reset) { \
    if (self == NULL) return false; \
    bool tmp = self->key.member; \
    if (reset) self->key.member = false; \
    return tmp; \
}

// 生成所有键盘按键的getter函数（与原C++按键对应）
KEY_GETTER_IMPL(W, W)
KEY_GETTER_IMPL(S, S)
KEY_GETTER_IMPL(A, A)
KEY_GETTER_IMPL(D, D)
KEY_GETTER_IMPL(Shift, SHIFT)
KEY_GETTER_IMPL(Ctrl, CTRL)
KEY_GETTER_IMPL(Q, Q)
KEY_GETTER_IMPL(E, E)
KEY_GETTER_IMPL(R, R)
KEY_GETTER_IMPL(F, F)
KEY_GETTER_IMPL(G, G)
KEY_GETTER_IMPL(Z, Z)
KEY_GETTER_IMPL(X, X)
KEY_GETTER_IMPL(C, C)
KEY_GETTER_IMPL(V, V)
KEY_GETTER_IMPL(B, B)