#ifndef PC_USB_LINK_H
#define PC_USB_LINK_H
#include "pc_vision.h"

typedef struct {
    bool target_valid, nav_valid;
    PcTarget target;
    PcNavigation navigation;
    PcAimResult aim;
    uint32_t target_received_ms, nav_received_ms;
} PcUsbSnapshot;
typedef struct {
    uint32_t rx_bytes, rx_overflows, target_frames, nav_frames;
    uint32_t crc_errors, invalid_frames, tx_started, tx_busy, tx_not_ready;
    uint32_t aim_ok, aim_failed;
} PcUsbDebug;
extern volatile PcUsbDebug g_pc_usb_debug;
/* CDC回调只入队；所有CRC和弹道计算均在USB任务中进行。 */
void PcUsbReceiveISR(const uint8_t *bytes, uint32_t len);
void PcUsbDisconnectISR(void);
void PcUsbInit(void);
void PcUsbTaskStep(void);
/* 未来上板应用通过快照读取；返回时再次检查过期时间。当前没有控制模块调用。 */
void PcUsbRead(PcUsbSnapshot *out);
/* 提供真实云台姿态后才回传，不能用底盘IMU冒充云台。 */
void PcUsbSetState(const PcState *state);
#if ROBOT_BOARD_ROLE == BOARD_ROLE_GIMBAL && !PC_LINK_ENABLE
void VisionMonitorReceiveISR(const uint8_t *bytes, uint32_t len);
void VisionMonitorDisconnectISR(void);
void VisionMonitorRearmErrorISR(void);
void VisionMonitorLineCodingISR(uint32_t baud);
bool VisionMonitorStep(void);
#endif
#endif
