#include <assert.h>
#include <stdio.h>
#include <string.h>
#define CHASSIS_DIAG_LOG 0
#include "../../application/chassis/chassis_omni.c"

static bool gimbal_ready = true;
bool GetGimbalInitJudgeReturn(void) { return gimbal_ready; }
void PID_clear(pid_type_def *pid) { memset(pid, 0, sizeof(*pid)); }

static void Ready(void)
{
    memset(&status, 0, sizeof(status));
    config_ok = 1U;
    status.initialized = status.remote_online = status.motors_online = status.imu_ready = 1U;
    status.armed = 1U;
    armed_imu_epoch = imu_snapshot.epoch = 7U;
    timing_fault = 0U;
    resume_after_link = false;
    gimbal_ready = true;
    chassis.mode = CHASSIS_NO_FOLLOW;
    chassis.yaw_delta = 0.0f;
    navigation_snapshot.vx_m_s = 1.0f; /* Stick remains off-center throughout reconnection. */
}

int main(void)
{
    Ready();
    status.remote_online = 0U;
    ChassisSetMode();
    assert(chassis.mode == CHASSIS_LOCK && !status.armed && resume_after_link);
    ChassisSetMode();
    assert(resume_after_link);
    status.remote_online = 1U;
    gimbal_ready = false;
    ChassisSetMode();
    assert(chassis.mode == CHASSIS_LOCK && resume_after_link);
    gimbal_ready = true;
    ChassisSetMode();
    assert(status.armed && chassis.mode == CHASSIS_NO_FOLLOW && !resume_after_link);

    Ready();
    status.remote_online = 0U; ChassisSetMode();
    status.remote_online = 1U;
    imu_snapshot.epoch++;
    ChassisSetMode();
    assert(!status.armed && !resume_after_link && status.reason == CHASSIS_STOP_IMU);
    imu_snapshot.epoch = armed_imu_epoch;
    ChassisSetMode();
    assert(!status.armed && status.reason == CHASSIS_STOP_WAIT_NEUTRAL);

    Ready();
    status.remote_online = 0U; ChassisSetMode();
    status.remote_online = 1U; status.motors_online = 0U;
    ChassisSetMode();
    assert(!resume_after_link && status.reason == CHASSIS_STOP_MOTOR);
    status.motors_online = 1U; ChassisSetMode();
    assert(!status.armed && status.reason == CHASSIS_STOP_WAIT_NEUTRAL);
    navigation_snapshot.vx_m_s = 0.0f; ChassisSetMode();
    assert(status.armed);
    navigation_snapshot.mode = BOARD_MODE_SPIN;
    ChassisSetMode();
    assert(chassis.mode == CHASSIS_SPIN && chassis.spin_flag);
    navigation_snapshot.mode = BOARD_MODE_NORMAL;
    ChassisSetMode();
    assert(chassis.mode == CHASSIS_NO_FOLLOW && spin_exit_pending);
    navigation_snapshot.mode = BOARD_MODE_FOLLOW;
    ChassisSetMode();
    assert(chassis.mode == CHASSIS_FOLLOW && !chassis.spin_flag);
    puts("PASS chassis: stop/reconnect without centering; IMU/motor faults retain rearm protection");
    return 0;
}
