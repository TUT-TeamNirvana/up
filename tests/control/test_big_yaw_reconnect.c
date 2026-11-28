#include <assert.h>
#include <stdio.h>
#define BIG_YAW_DIAG_LOG 0
#include "hardware.h"
#include "../../application/gimbal/double_yaw_control.c"

static uint32_t tick = 1000U;
static bool peer = true, command_valid = true;
uint32_t HAL_GetTick(void) { return tick; }
uint32_t __get_PRIMASK(void) { return 0U; }
void __disable_irq(void) {}
void __set_PRIMASK(uint32_t mask) { (void)mask; }
void GetMotorMeasure(Motor_s *motor) { (void)motor; }
bool IMU_ReadHeading(IMUHeading_t *out)
{ *out = (IMUHeading_t){.ready = 1}; return true; }
bool BoardLinkPeerOnline(void) { return peer; }
void BoardLinkPublishBigYawFeedback(const BigYawFeedback_t *feedback) { (void)feedback; }
bool BoardLinkGetBigYawCommand(BigYawCommand_t *out)
{ *out = (BigYawCommand_t){.heading_target_rad = 0.5f, .valid = command_valid}; return command_valid; }

int main(void)
{
    big_yaw_motor.offline = false;
    big_yaw_motor.fdb.state = DM_STATE_ENABLE;
    big_yaw_motor.fdb.pos = BIG_YAW_MECHANICAL_ZERO_XOUT_RAD;
    debug.initialized = debug.configured = true;
    debug.home_state = BIG_YAW_HOME_READY;
    last_control_ms = tick - 10U;
    GimbalObserver(); GimbalConsole();
    assert(debug.armed && debug.home_state == BIG_YAW_HOME_READY);
    peer = command_valid = false;
    tick += 10U;
    GimbalObserver(); GimbalConsole();
    assert(!debug.armed && big_yaw_motor.set.vel == 0.0f);
    assert(debug.home_state == BIG_YAW_HOME_READY);
    peer = command_valid = true;
    tick += 10U;
    GimbalObserver(); GimbalConsole();
    assert(debug.armed && debug.home_state == BIG_YAW_HOME_READY);
    assert(fabsf(debug.reference_rad - debug.heading_rad) <= BIG_YAW_REFERENCE_RATE_RAD_S * 0.0101f);
    puts("PASS big yaw: link loss zeroes velocity, preserves home, resumes with reference slew");
    return 0;
}
