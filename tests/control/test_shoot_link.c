#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "hardware.h"
#include "../../application/shoot/shoot_fric_trigger.c"

static bool referee_valid, peer_online = true;
static BoardRefereeState_t referee;
static RC_ctrl_t rc;
uint32_t HAL_GetTick(void) { return 1000U; }
uint8_t toe_is_error(uint8_t index) { (void)index; return 0U; }
bool BoardLinkPeerOnline(void) { return peer_online; }
bool BoardLinkGetRefereeState(BoardRefereeState_t *out)
{ *out = referee; return referee_valid; }
void PID_clear(pid_type_def *pid) { memset(pid, 0, sizeof(*pid)); }
float theta_format(float value) { return remainderf(value, 2.0f * SHOOT_PI); }

int main(void)
{
    rc.rc.s[SHOOT_MODE_CHANNEL] = RC_SW_MID;
    SHOOT.rc = &rc;
    ShootEnable(true);
    ShootHandleException();
    assert(SHOOT.runtime.enabled && SHOOT.runtime.heat_allowed && !SHOOT.runtime.referee_seen);
    peer_online = false;
    ShootHandleException();
    assert(!SHOOT.runtime.enabled && SHOOT.runtime.mode == LOAD_STOP);
    peer_online = true;
    ShootEnable(true);
    referee_valid = true;
    referee.shooter_heat_limit = 200.0f;
    referee.shooter_heat = 190.0f;
    ShootHandleException();
    assert(SHOOT.runtime.referee_seen && !SHOOT.runtime.heat_allowed);
    referee.shooter_heat = 0.0f;
    ShootHandleException();
    assert(SHOOT.runtime.heat_allowed);
    referee_valid = false;
    ShootHandleException();
    assert(!SHOOT.runtime.heat_allowed);
    puts("PASS shooter: no-referee manual mode, board-link stop, remote heat and stale-data protection");
    return 0;
}
