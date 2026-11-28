/**
  ****************************(C) COPYRIGHT 2024 Polarbear****************************
  * @file       gimbal_yaw_pitch.c/h
  * @brief      yaw_pitch云台控制器。
  * @note       包括初始化，目标量更新、状态量更新、控制量计算与直接控制量的发送
  * @history
  *  Version    Date            Author          Modification
  *   V1.1.0    2024-11-3     Harry_Wong        1. 完成云台所有基本控制
  *   V1.1.1    2024-11-11    Harry_Wong        1.为云台随动添加了yaw轴偏转角度的API
  *   V1.1.2    2024-11-25    Harry_Wong        1.云台模式设置逻辑重构，准备函数给底盘表明是否处于初始化模式
  *   V1.1.3    2024-12-16    Harry_Wong        1.云台的imu获取方式被更改为函数传递，防止Subcribe（）函数停用造成影响 
                                                2.云台在遥控器断联情况下直接发送0电流，防止赛场上出现意外情况影响稳定性
  *   V1.2.0    2025-2-25     Harry_Wong        1.向上位机发送数据进行了优化，采用了电机角度差值控制：（电机实际角度 - 电机中值角度）* 电机旋转方向 （距离中间的偏移角度）
                                                2.添加了Gimbal_direct_ecd_to_imu（）函数 接受上位机返回的目标角度，并且跟发送角度做差得到角度期望偏移值并映射成为云台imu的期望角度值
                                                3. Reference（） AUTO_AIM 模式下的reference计算方法进行了更改：将返回值进行Gimbal_direct_ecd_to_imu（）运算得到结果作为云台的目标角度
                                                4. 删除了 imu_base 变量 ，现在云台已经不需要在第一次校准的时候记录imu初始值了
                                                5.Console() INIT 模式下的PID计算优化：所有云台的旋转计算参考值已经更改为imu相关数据，尽可能的减轻调教负担
  @verbatim
  ==============================================================================
  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2024 Polarbear****************************
**/

#include "gimbal_yaw_pitch_direct.h"
#include "CAN_cmd_damiao.h"
#include "dual_yaw_can.h"
#if (GIMBAL_TYPE == GIMBAL_YAW_PITCH_DIRECT) && !GIMBAL_YAW_DOUBLE_ENABLE
Gimbal_s gimbal_direct;
PID_t gimbal_direct_pid;
static uint32_t yaw_last_state_command_ms;
static bool yaw_enable_confirmed;
static IMUHeading_t yaw_imu;
static BigYawCommand_t yaw_command_snapshot;
static float yaw_relative_angle;
static float yaw_platform_heading;
static float yaw_platform_rate;
static float yaw_auto_target;
static uint32_t yaw_init_settled_ms;
static bool yaw_imu_valid;
static bool yaw_command_valid;
static bool yaw_auto_target_valid;

_Static_assert(GIMBAL_DIRECT_YAW_ID >= 1U && GIMBAL_DIRECT_YAW_ID <= DM_NUM,
               "Gimbal yaw DM-J4310 ID is outside the receive cache");
_Static_assert(GIMBAL_DIRECT_YAW_CAN == 1U || GIMBAL_DIRECT_YAW_CAN == 2U,
               "Gimbal yaw CAN must be 1 or 2");
_Static_assert(GIMBAL_DIRECT_YAW_FEEDBACK_ID <= 0x7FFU,
               "Gimbal yaw feedback ID must be an 11-bit standard CAN ID");
_Static_assert(GIMBAL_DIRECT_YAW_MODE == DM_MODE_SPEED,
               "Gimbal yaw DM-J4310 must use native speed mode");
_Static_assert(MAX_OUT_GIMBAL_YAW_ANGLE <= DM_V_MAX,
               "Gimbal yaw speed command exceeds the DM-J4310 range");
_Static_assert(GIMBAL_DIRECT_YAW_RC_MAX_SPEED > 0.0f &&
               GIMBAL_DIRECT_YAW_RC_MAX_SPEED <= DM_V_MAX,
               "Gimbal yaw RC speed exceeds the DM-J4310 range");
_Static_assert(GIMBAL_DIRECT_YAW_RC_DEADZONE >= 0.0f &&
               GIMBAL_DIRECT_YAW_RC_DEADZONE < GIMBAL_DIRECT_YAW_RC_MAX_INPUT,
               "Gimbal yaw RC deadzone is outside the input range");
_Static_assert(GIMBAL_DIRECT_YAW_INIT_MAX_SPEED > 0.0f &&
               GIMBAL_DIRECT_YAW_INIT_MAX_SPEED <= DM_V_MAX,
               "Gimbal yaw init speed is outside the DM4310 range");
_Static_assert(GIMBAL_DIRECT_YAW_AIM_MAX_SPEED > 0.0f &&
               GIMBAL_DIRECT_YAW_AIM_MAX_SPEED <= DM_V_MAX,
               "Gimbal yaw aim speed is outside the DM4310 range");
_Static_assert(GIMBAL_DIRECT_YAW_PLATFORM_SIGN == 1 ||
               GIMBAL_DIRECT_YAW_PLATFORM_SIGN == -1,
               "Gimbal yaw platform sign must be +1 or -1");

static float WrapYaw(float value)
{
  return remainderf(value, 2.0f * M_PI);
}

static float LimitYawSpeed(float value, float maximum)
{
  return fp32_constrain(value, -maximum, maximum);
}


/*--------------------------------Internal functions---------------------------------------*/
/**以下函数均不会被外部调用，请注意！**/

/*----------------angle_solution--------------------*/

/**
 * @brief          解算imu和电机角度的差值（用于更新云台的限位范围）,确认新的电机中值对应的imu值
 * @param[in]      none
 * @retval         none
 */

void Angle_solution(void)
{
  float motor_feedback=gimbal_direct.pitch.fdb.pos,imu_feedback=gimbal_direct.feedback_pos.pitch,motor_mid=GIMBAL_DIRECT_PITCH_MID,imu_mid=0.0;
  float motor_delta=GIMBAL_DIRECT_PITCH_DIRECTION*(motor_feedback-motor_mid),imu_delta=imu_feedback-imu_mid;
  gimbal_direct.angle_zero_for_imu=imu_delta-motor_delta;
}

/*----------------Gimbal_direct_init_judge--------------------*/
/**
 * @brief          判断是否需要继续初始化云台校准
 * @param[in]      none
 * @retval         bool 解释是否需要继续初始化
 */

bool Gimbal_direct_init_judge (void)
{
  const uint32_t now = HAL_GetTick();
  const bool yaw_aligned = !gimbal_direct.yaw.offline &&
      fabsf(yaw_relative_angle) <= GIMBAL_DIRECT_YAW_INIT_TOLERANCE_RAD &&
      fabsf(gimbal_direct.yaw.direction * gimbal_direct.yaw.fdb.vel) <=
          GIMBAL_DIRECT_YAW_INIT_STOP_RATE;
  if (!yaw_aligned) yaw_init_settled_ms = now;
  return yaw_aligned &&
      (uint32_t)(now - yaw_init_settled_ms) >= GIMBAL_DIRECT_YAW_INIT_SETTLE_MS;
}


/*----------------Gimbal_direct_ecd_to_imu--------------------*/
/**
 * @brief          ecd角度值转换成imu角度值
 * @param[in]      axis 用于知道读取哪一个轴的角度转换
 * @param[in]      value 用于准换的值
 * @retval         float imu映射角度值
 */

 float Gimbal_direct_ecd_to_imu(uint8_t axis,float value)
 {
  if (axis == AX_PITCH)
  {
    return value - CmdGimbalJointState(AX_PITCH) + gimbal_direct.feedback_pos.pitch;
  }

  else if (axis == AX_YAW)
  {
    return value - CmdGimbalJointState(AX_YAW) + gimbal_direct.feedback_pos.yaw;
  }

  else 
  {
    return 0.0f;
  }
 }


/*-------------------------The end of internal functions--------------------------------------*/

/* ---------------- GetGimbalDeltaYawMid -------------------- */

/**
 * @brief          (rad) 获取yaw轴和中值的差值
 * @param[in]      none
 * @retval         float
 */
float GetGimbalDeltaYawMid(void)
{
  return loop_fp32_constrain(gimbal_direct.yaw.fdb.pos-GIMBAL_DIRECT_YAW_MID,-M_PI,M_PI);
}

/* ---------------- GetGimbalInitJudgeReturn -------------------- */

/**
 * @brief          对外宣称自己是否继续校准
 * @param[in]      none
 * @retval         bool 解释是否需要继续初始化
 */
bool GetGimbalInitJudgeReturn(void)
{
  return gimbal_direct.init_continue && yaw_command_valid;
}

/* --------------------- CmdGimbalJointState ------------------- */

/**
 * @brief          返回云台的imu基准值
 * @param[in]      uint8_t 轴id
 * @retval         云台的基准值返回 （float)
 */
float CmdGimbalJointState(uint8_t axis)
{
  if ( axis == AX_PITCH )
  {
    return loop_fp32_constrain(gimbal_direct.pitch.direction * (gimbal_direct.pitch.fdb.pos - GIMBAL_DIRECT_PITCH_MID),-M_PI,M_PI);
  }
  else if ( axis == AX_YAW )
  {
    return loop_fp32_constrain(gimbal_direct.yaw.direction * (gimbal_direct.yaw.fdb.pos - GIMBAL_DIRECT_YAW_MID),-M_PI,M_PI); 
  }
  else 
  {
    return 0.0;
  }
}


/*-------------------- Init --------------------*/

/**
 * @brief          初始化
 * @param[in]      none
 * @retval         none
 */
void GimbalInit(void) 
{
  //step1 获取所有所需变量指针
   yaw_command_snapshot=(BigYawCommand_t){0};
   gimbal_direct.rc = NULL;
   //step2 置零所有值
   gimbal_direct.reference.pitch=0;
   gimbal_direct.reference.yaw=0;

   gimbal_direct.feedback_pos.pitch=0;
   gimbal_direct.feedback_pos.yaw=0;

   gimbal_direct.feedback_vel.pitch=0;
   gimbal_direct.feedback_vel.yaw=0;
   gimbal_direct.yaw.set.vel=0;

   gimbal_direct.upper_limit.pitch=GIMBAL_UPPER_LIMIT_PITCH;

   gimbal_direct.lower_limit.pitch=GIMBAL_LOWER_LIMIT_PITCH;
   //step3 PID数据清零，设置PID参数
   static const fp32 gimbal_yaw_angle[3]={KP_GIMBAL_YAW_ANGLE,KI_GIMBAL_YAW_ANGLE,KD_GIMBAL_YAW_ANGLE};
   static const fp32 gimbal_yaw_velocity[3]={KP_GIMBAL_YAW_VELOCITY,KI_GIMBAL_YAW_VELOCITY,KD_GIMBAL_YAW_VELOCITY};
   
   static const fp32 gimbal_pitch_angle[3]={KP_GIMBAL_PITCH_ANGLE,KI_GIMBAL_PITCH_ANGLE,KD_GIMBAL_PITCH_ANGLE};
   static const fp32 gimbal_pitch_velocity[3]={KP_GIMBAL_PITCH_VELOCITY,KI_GIMBAL_PITCH_VELOCITY,KD_GIMBAL_PITCH_VELOCITY};

   PID_init(&gimbal_direct_pid.yaw_angle,PID_POSITION,gimbal_yaw_angle,MAX_OUT_GIMBAL_YAW_ANGLE,MAX_IOUT_GIMBAL_YAW_ANGLE);
   PID_init(&gimbal_direct_pid.yaw_velocity,PID_POSITION,gimbal_yaw_velocity,MAX_OUT_GIMBAL_YAW_VELOCITY,MAX_IOUT_GIMBAL_YAW_VELOCITY);

   PID_init(&gimbal_direct_pid.pitch_angle,PID_POSITION,gimbal_pitch_angle,MAX_OUT_GIMBAL_PITCH_ANGLE,MAX_IOUT_GIMBAL_PITCH_ANGLE);
   PID_init(&gimbal_direct_pid.pitch_velocity,PID_POSITION,gimbal_pitch_velocity,MAX_OUT_GIMBAL_PITCH_VELOCITY,MAX_IOUT_GIMBAL_PITCH_VELOCITY);

   //step4 初始化电机
   MotorInit(&gimbal_direct.yaw,GIMBAL_DIRECT_YAW_ID,GIMBAL_DIRECT_YAW_CAN,GIMBAL_DIRECT_YAW_MOTOR_TYPE,GIMBAL_DIRECT_YAW_DIRECTION,GIMBAL_DIRECT_YAW_REDUCTION_RATIO,GIMBAL_DIRECT_YAW_MODE);
   yaw_last_state_command_ms=HAL_GetTick()-GIMBAL_DIRECT_YAW_STATE_COMMAND_PERIOD_MS;
   yaw_enable_confirmed=false;
   yaw_imu=(IMUHeading_t){0};
   yaw_relative_angle=0.0f;
   yaw_platform_heading=0.0f;
   yaw_platform_rate=0.0f;
   yaw_auto_target=0.0f;
   yaw_init_settled_ms=HAL_GetTick();
   yaw_imu_valid=false;
   yaw_command_valid=false;
   yaw_auto_target_valid=false;

   //step5 初始化云台初始化校准相关变量
   gimbal_direct.init_start_time=0;
   gimbal_direct.init_timer=0;
   gimbal_direct.init_continue=false;

   //step6 模式设置初始化
   gimbal_direct.mode=GIMBAL_ZERO_FORCE;
   gimbal_direct.last_mode = GIMBAL_ZERO_FORCE;
   gimbal_direct.mode_before_rc_err = GIMBAL_ZERO_FORCE;
}
/*-------------------- Set mode --------------------*/

/**
 * @brief          设置模式
 * @param[in]      none
 * @retval         none
 */
void GimbalSetMode(void)
{
  GimbalMode_e next = gimbal_direct.mode;
  const bool driver_fault = !gimbal_direct.yaw.offline &&
      gimbal_direct.yaw.fdb.state != DM_STATE_DISABLE &&
      gimbal_direct.yaw.fdb.state != DM_STATE_ENABLE;
  if (!yaw_command_valid || !yaw_imu_valid || driver_fault) {
    next = GIMBAL_DBUS_ERR;
  } else if (gimbal_direct.mode == GIMBAL_ZERO_FORCE ||
             gimbal_direct.mode == GIMBAL_DBUS_ERR ||
             gimbal_direct.mode == GIMBAL_INIT) {
    /* 上电、遥控重连或驱动器恢复后均重新完成相对零位校准。 */
    next = GIMBAL_INIT;
    gimbal_direct.init_continue = Gimbal_direct_init_judge();
    if (gimbal_direct.init_continue) next = GIMBAL_GAP;
  } else {
    /* HOLD/AIM/SCAN均携带同一参考系下的航向目标；SCAN由上板持续更新目标。 */
    next = GIMBAL_AUTO_AIM;
  }

  if (next != gimbal_direct.mode) {
    PID_clear(&gimbal_direct_pid.yaw_angle);
    if (next != GIMBAL_AUTO_AIM) yaw_auto_target_valid = false;
    if (next == GIMBAL_INIT) yaw_init_settled_ms = HAL_GetTick();
  }
  gimbal_direct.mode = next;
}
/*-------------------- Observe --------------------*/
 
/**
 * @brief          更新状态量
 * @param[in]      none
 * @retval         none
 */
void GimbalObserver(void) 
{
  //电机相关数据更新
  GetMotorMeasure(&gimbal_direct.yaw);

  /* 下板只控制大Yaw；Pitch/小Yaw由上C板负责。 */
  gimbal_direct.feedback_pos.pitch=GetImuAngle(AX_PITCH);
  gimbal_direct.feedback_vel.pitch=GetImuVelocity(AX_PITCH);
  yaw_imu_valid=IMU_ReadHeading(&yaw_imu);
  yaw_command_valid=BoardLinkGetBigYawCommand(&yaw_command_snapshot);

  const bool yaw_motor_valid=!gimbal_direct.yaw.offline &&
      isfinite(gimbal_direct.yaw.fdb.pos) &&
      isfinite(gimbal_direct.yaw.fdb.vel);
  yaw_relative_angle=yaw_motor_valid ? WrapYaw(GIMBAL_DIRECT_YAW_PLATFORM_SIGN *
      (gimbal_direct.yaw.fdb.pos-GIMBAL_DIRECT_YAW_MID)) : 0.0f;
  const float chassis_heading=yaw_imu_valid ?
      CHASSIS_IMU_YAW_SIGN*yaw_imu.yaw_rad : 0.0f;
  const float chassis_rate=yaw_imu_valid ?
      CHASSIS_IMU_YAW_SIGN*yaw_imu.yaw_rate_rad_s : 0.0f;
  yaw_platform_heading=WrapYaw(chassis_heading+yaw_relative_angle);
  yaw_platform_rate=chassis_rate+
      (yaw_motor_valid ? GIMBAL_DIRECT_YAW_PLATFORM_SIGN*gimbal_direct.yaw.fdb.vel : 0.0f);
  gimbal_direct.feedback_pos.yaw=yaw_platform_heading;
  gimbal_direct.feedback_vel.yaw=yaw_platform_rate;

  if (yaw_command_valid) {
    yaw_auto_target=WrapYaw(yaw_command_snapshot.heading_target_rad);
    yaw_auto_target_valid=true;
  } else {
    yaw_auto_target_valid=false;
  }

  BigYawFeedback_t feedback={
      .heading_rad=yaw_platform_heading,
      .relative_angle_rad=yaw_relative_angle,
      .platform_rate_rad_s=yaw_platform_rate,
      .sample_ms=HAL_GetTick()};
  if (yaw_motor_valid) feedback.flags|=BIG_YAW_MOTOR_ONLINE;
  if (yaw_motor_valid && yaw_imu_valid) feedback.flags|=BIG_YAW_FEEDBACK_VALID;
  if (yaw_motor_valid && yaw_imu_valid && gimbal_direct.init_continue)
      feedback.flags|=BIG_YAW_READY;
  BoardLinkPublishBigYawFeedback(&feedback);

  if (gimbal_direct.mode == GIMBAL_INIT) //初始化校准模式时钟更新
  {
    if (gimbal_direct.last_mode != GIMBAL_INIT)
    {
      gimbal_direct.init_start_time=xTaskGetTickCount();
    }

    gimbal_direct.init_timer=xTaskGetTickCount()-gimbal_direct.init_start_time;
  }
  else
  {
      gimbal_direct.init_timer=0;
  }

  if (gimbal_direct.mode == GIMBAL_DBUS_ERR && gimbal_direct.last_mode != GIMBAL_DBUS_ERR )
  {
    gimbal_direct.mode_before_rc_err=gimbal_direct.last_mode;
  }

  gimbal_direct.last_mode=gimbal_direct.mode; //上一运行模式更新


}

/*-------------------- Reference --------------------*/

/**
 * @brief          更新目标量
 * @param[in]      none
 * @retval         none
 */
void GimbalReference(void) 
{
  if (gimbal_direct.mode == GIMBAL_INIT)
  {
    gimbal_direct.reference.pitch=gimbal_direct.feedback_pos.pitch;
    /* INIT只回机械相对零位：目标平台航向随底盘单圈IMU航向移动。 */
    gimbal_direct.reference.yaw=WrapYaw(
        yaw_platform_heading-yaw_relative_angle);
  }

  else if (gimbal_direct.mode == GIMBAL_GAP)
  {
    gimbal_direct.reference.pitch=gimbal_direct.feedback_pos.pitch;
    gimbal_direct.reference.yaw=gimbal_direct.feedback_pos.yaw;
  }

  else if (gimbal_direct.mode==GIMBAL_IMU)
  {
    gimbal_direct.reference.pitch=gimbal_direct.feedback_pos.pitch;
    gimbal_direct.reference.yaw=gimbal_direct.feedback_pos.yaw;
  }

  else if (gimbal_direct.mode == GIMBAL_AUTO_AIM)
  {
    gimbal_direct.reference.pitch=gimbal_direct.feedback_pos.pitch;
    gimbal_direct.reference.yaw=yaw_auto_target_valid ?
        yaw_auto_target:yaw_platform_heading;
  }
}

/*-------------------- Console --------------------*/

/**
 * @brief          计算控制量
 * @param[in]      none
 * @retval         none
 */
void GimbalConsole(void) 
{
  if (gimbal_direct.mode == GIMBAL_ZERO_FORCE || gimbal_direct.mode == GIMBAL_DBUS_ERR)
  {
    gimbal_direct.pitch.set.curr=0;
    gimbal_direct.yaw.set.curr=0;
    gimbal_direct.yaw.set.vel=0;
  }
  else if (gimbal_direct.mode == GIMBAL_IMU || gimbal_direct.mode== GIMBAL_GAP ||
           gimbal_direct.mode == GIMBAL_AUTO_AIM || gimbal_direct.mode == GIMBAL_INIT)
  {
    gimbal_direct.pitch.set.vel=0;
    gimbal_direct.pitch.set.curr=0;

    if (gimbal_direct.mode == GIMBAL_IMU)
    {
      gimbal_direct.yaw.set.vel=0;
    }
    else if (gimbal_direct.mode == GIMBAL_INIT)
    {
      /* INIT只闭环大Yaw相对底盘的机械零位，不建立多圈角。 */
      const fp32 delta_yaw=WrapYaw(-yaw_relative_angle);
      gimbal_direct.yaw.set.vel=GIMBAL_DIRECT_YAW_PLATFORM_SIGN *
          LimitYawSpeed(PID_calc(&gimbal_direct_pid.yaw_angle,0,delta_yaw),
                        GIMBAL_DIRECT_YAW_INIT_MAX_SPEED);
    }
    else if (gimbal_direct.mode == GIMBAL_AUTO_AIM &&
             yaw_imu_valid && yaw_auto_target_valid)
    {
      const fp32 delta_yaw=WrapYaw(
          gimbal_direct.reference.yaw-yaw_platform_heading);
      const fp32 world_rate=LimitYawSpeed(
          PID_calc(&gimbal_direct_pid.yaw_angle,0,delta_yaw),
          GIMBAL_DIRECT_YAW_AIM_MAX_SPEED);
      const fp32 chassis_rate=CHASSIS_IMU_YAW_SIGN*yaw_imu.yaw_rate_rad_s;
      /* 航向环输出平台对地角速度；减去底盘角速度后换算为电机原始方向。 */
      gimbal_direct.yaw.set.vel=GIMBAL_DIRECT_YAW_PLATFORM_SIGN *
          LimitYawSpeed(world_rate-chassis_rate,GIMBAL_DIRECT_YAW_AIM_MAX_SPEED);
    }
    else
    {
      gimbal_direct.yaw.set.vel=0;
    }
    gimbal_direct.yaw.set.curr=0;
  }
}
  

/*-------------------- Cmd --------------------*/

/**
 * @brief          发送控制量
 * @param[in]      none
 * @retval         none
 */
void GimbalSendCmd(void) 
{
    /* CAN2只承载上下板通信；Pitch/小Yaw电机由上C板发送控制帧。 */

    const uint32_t now=HAL_GetTick();
    const bool force_disabled =
        gimbal_direct.mode == GIMBAL_ZERO_FORCE ||
        gimbal_direct.mode == GIMBAL_DBUS_ERR;
    const bool driver_fault =
        !gimbal_direct.yaw.offline &&
        gimbal_direct.yaw.fdb.state != DM_STATE_DISABLE &&
        gimbal_direct.yaw.fdb.state != DM_STATE_ENABLE;

    /*
     * 与已验证的DMJ4310NativeSpeedTest保持一致：反馈离线或尚未使能时
     * 仍周期发送使能帧，打破“先有反馈才能使能”的启动闭锁。
     */
    if (!force_disabled && !driver_fault &&
        (gimbal_direct.yaw.offline ||
         gimbal_direct.yaw.fdb.state == DM_STATE_DISABLE))
    {
        gimbal_direct.yaw.set.vel=0;
        /* 已确认使能后若反馈突然掉线，持续发零速，避免保留最后速度。 */
        if (gimbal_direct.yaw.offline && yaw_enable_confirmed)
            (void)DmSpeedCtrlChecked(&gimbal_direct.yaw);
        if (!gimbal_direct.yaw.offline &&
            gimbal_direct.yaw.fdb.state == DM_STATE_DISABLE)
            yaw_enable_confirmed=false;
        if ((uint32_t)(now-yaw_last_state_command_ms) >=
            GIMBAL_DIRECT_YAW_STATE_COMMAND_PERIOD_MS)
        {
            if (DmEnableChecked(&gimbal_direct.yaw) == HAL_OK)
                yaw_last_state_command_ms=now;
        }
        return;
    }

    /* 只有收到在线的ENABLE反馈后，才发送原生速度目标。 */
    if (!force_disabled && !driver_fault &&
        !gimbal_direct.yaw.offline &&
        gimbal_direct.yaw.fdb.state == DM_STATE_ENABLE)
    {
        yaw_enable_confirmed=true;
        (void)DmSpeedCtrlChecked(&gimbal_direct.yaw);
        return;
    }

    /* 仅主动无力、遥控掉线或在线反馈出的明确驱动器故障允许失能。 */
    gimbal_direct.yaw.set.vel=0;
    if (!gimbal_direct.yaw.offline &&
        gimbal_direct.yaw.fdb.state == DM_STATE_ENABLE)
        (void)DmSpeedCtrlChecked(&gimbal_direct.yaw);
    if ((uint32_t)(now-yaw_last_state_command_ms) >=
        GIMBAL_DIRECT_YAW_STATE_COMMAND_PERIOD_MS)
    {
        if (DmDisableChecked(&gimbal_direct.yaw) == HAL_OK)
            yaw_enable_confirmed=false;
        yaw_last_state_command_ms=now;
    }
}



#endif  // GIMBAL_YAW_PITCH
