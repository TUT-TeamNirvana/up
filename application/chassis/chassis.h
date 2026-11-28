/**
  ****************************(C) COPYRIGHT 2024 Polarbear****************************
  * @file       chassis.c/h
  * @brief      底盘模块对外开放的接口函数
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Sep-18-2024     Penguin         1. done
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2024 Polarbear****************************
  */

#ifndef CHASSIS_H
#define CHASSIS_H

#include <stdbool.h>
#include "robot_param.h"

#if CHASSIS_TYPE != CHASSIS_NONE

// void ChassisSetCali(void);
// void ChassisCmdCali(void);

#define rc_deadband_limit(input, output, dealine)          \
    {                                                      \
        if ((input) > (dealine) || (input) < -(dealine)) { \
            (output) = (input);                            \
        } else {                                           \
            (output) = 0;                                  \
        }                                                  \
    }

typedef enum __ChassisState {
    CHASSIS_STATE_NORNAL,  // 底盘正常状态
    CHASSIS_STATE_ERROR    // 底盘错误状态
} ChassisState_e;

/**
 * @brief 获取底盘状态（未启用）
 */
uint8_t ChassisGetStatus(void);

/**
 * @brief 获取底盘控制周期 (ms)
 */
uint32_t ChassisGetDuration(void);

/**
 * @brief 获取底盘坐标系下的速度vx (m/s)
 */
float ChassisGetSpeedVx(void);

/**
 * @brief 获取底盘坐标系下的速度vy (m/s)
 */
float ChassisGetSpeedVy(void);

/**
 * @brief 获取底盘坐标系下的速度wz (rad/s)
 */
float ChassisGetSpeedWz(void);

/**
 * @brief 跟随模式下读取四轮编码器反解得到的底盘实际角速度。
 * @param[out] yaw_rate_rad_s 底盘坐标系Yaw角速度，逆时针为正。
 * @return 数据在线、时效有效且当前处于跟随模式时返回true。
 */
bool ChassisReadFollowYawRate(float *yaw_rate_rad_s);

#endif  // CHASSIS_TYPE
#endif  // CHASSIS_H
/*------------------------------ End of File ------------------------------*/
