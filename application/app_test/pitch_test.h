#ifndef STANDARDROBOTPP_MASTER_PITCH_TEST_H
#define STANDARDROBOTPP_MASTER_PITCH_TEST_H

#include "motor.h"

/*
 * 云台双轴位置保持测试：
 *   Pitch：灵族电机，目标固定为电机编码器 0 rad；
 *   Yaw：DJI GM6020，目标为上电后首次收到的有效位置反馈。
 */
#define GIMBAL_POSITION_HOLD_TEST_ENABLE 0
#define PITCH_LIMIT_TEST_ENABLE 0

#define PITCH_TEST_TELEMETRY_PERIOD_MS 20U
#define PITCH_TEST_TARGET_RAD 0.0f

/* Yaw GM6020：位置环输出为速度(rad/s)，速度环输出为 0x1FF 原始控制量。 */
#define YAW_HOLD_ANGLE_KP 20.0f
#define YAW_HOLD_ANGLE_KI 0.003f
#define YAW_HOLD_ANGLE_KD 0.35f
#define YAW_HOLD_ANGLE_MAX_OUTPUT 13.0f
#define YAW_HOLD_ANGLE_MAX_IOUT 0.05f

#define YAW_HOLD_SPEED_KP 20000.0f
#define YAW_HOLD_SPEED_KI 1.0f
#define YAW_HOLD_SPEED_KD 0.0f
#define YAW_HOLD_SPEED_MAX_OUTPUT 30000.0f
#define YAW_HOLD_SPEED_MAX_IOUT 7000.0f

/* Pitch 灵族：位置环输出为速度(rad/s)，速度环输出为电流(A)。 */
#define PITCH_HOLD_ANGLE_KP 25.0f
#define PITCH_HOLD_ANGLE_KI 0.0f
#define PITCH_HOLD_ANGLE_KD 3.0f
#define PITCH_HOLD_ANGLE_MAX_OUTPUT 15.0f
#define PITCH_HOLD_ANGLE_MAX_IOUT 1.0f

#define PITCH_HOLD_SPEED_KP 1.01f
#define PITCH_HOLD_SPEED_KI 0.0f
#define PITCH_HOLD_SPEED_KD 0.0f
#define PITCH_HOLD_SPEED_MAX_OUTPUT 1.0f
#define PITCH_HOLD_SPEED_MAX_IOUT 1.0f

void GimbalPositionHoldTestControlStep(Motor_s *yaw_6020, Motor_s *pitch_lingzu);
void GimbalPositionHoldTestUsbTaskStep(void);
void PitchTestUsbTaskStep(void);

#endif  // STANDARDROBOTPP_MASTER_PITCH_TEST_H
