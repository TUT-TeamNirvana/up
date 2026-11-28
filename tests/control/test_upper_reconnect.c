#include <assert.h>
#include <stdio.h>
#define DOUBLE_YAW_DIAG_LOG 0
#include "hardware.h"
#include "../../application/gimbal/double_yaw_control.c"

static int16_t yaw_stick;
static uint8_t left_switch = RC_SW_MID, right_switch = RC_SW_MID;
static uint16_t keys;
bool RC_ReadSnapshot(RC_ctrl_t *out)
{
    memset(out, 0, sizeof(*out));
    out->rc.s[RC_SW_LEFT] = left_switch;
    out->rc.s[RC_SW_RIGHT] = right_switch;
    out->key.v = keys;
    out->rc.ch[RC_CH_RIGHT_HORIZONTAL] = yaw_stick;
    return true;
}
void PID_clear(pid_type_def *pid) { memset(pid, 0, sizeof(*pid)); }

int main(void)
{
    double_yaw.home_state = DOUBLE_YAW_HOME_READY;
    double_yaw.timing_ok = true;
    double_yaw.dt = 0.01f;
    double_yaw.estimated_angle = double_yaw.encoder_angle = 0.2f;
    double_yaw.feedback.heading = 0.4f;
    double_yaw.feedback.seen = double_yaw.status.seen = true;
    double_yaw.feedback.flags = DOUBLE_YAW_BIG_READY;
    GimbalReference();
    assert(double_yaw.active && double_yaw.command_valid);
    assert(fabsf(double_yaw.manual_heading - 0.6f) < 0.0001f);
    assert(double_yaw.navigation.mode == BOARD_MODE_FOLLOW && double_yaw.navigation.wz_rad_s > 0.0f);
    right_switch = RC_SW_UP;
    GimbalReference();
    assert(double_yaw.navigation.mode == BOARD_MODE_SPIN && double_yaw.navigation.wz_rad_s == CHASSIS_SPIN_WZ);
    left_switch = RC_SW_DOWN;
    right_switch = RC_SW_DOWN;
    GimbalReference();
    assert(double_yaw.navigation.mode == BOARD_MODE_NORMAL && double_yaw.navigation.wz_rad_s == 0.0f);
    left_switch = RC_SW_UP;
    keys = KEY_PRESSED_OFFSET_W | KEY_PRESSED_OFFSET_Q;
    GimbalReference();
    assert(double_yaw.navigation.vx_m_s > 0.0f && double_yaw.navigation.wz_rad_s > 0.0f);
    right_switch = RC_SW_UP;
    GimbalReference();
    assert(double_yaw.navigation.vx_m_s == 0.0f && double_yaw.navigation.wz_rad_s == 0.0f);
    left_switch = right_switch = RC_SW_MID;
    keys = 0U;
    yaw_stick = 300;
    GimbalReference();
    const float right_heading = double_yaw.manual_heading;
    yaw_stick = -300;
    GimbalReference();
    assert(right_heading < 0.6f && double_yaw.manual_heading > right_heading);
    yaw_stick = 0;
    double_yaw.manual_heading = -2.0f;
    double_yaw.status.seen = double_yaw.feedback.seen = false;
    GimbalReference();
    assert(!double_yaw.active && !double_yaw.command_valid && !double_yaw.navigation.valid);
    assert(double_yaw.home_state == DOUBLE_YAW_HOME_READY);
    double_yaw.status.seen = double_yaw.feedback.seen = true;
    GimbalReference();
    assert(double_yaw.active && double_yaw.command_valid);
    assert(fabsf(double_yaw.manual_heading - 0.6f) < 0.0001f);
    double_yaw.home_state = DOUBLE_YAW_HOME_CENTER;
    double_yaw.status.seen = false;
    GimbalReference();
    assert(double_yaw.home_state == DOUBLE_YAW_HOME_WAIT);
    puts("PASS upper yaw: link loss revokes commands; reconnect captures current pose without rehoming");
    return 0;
}
