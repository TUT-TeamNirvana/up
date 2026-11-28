#include "bsp_can.h"
#include <stddef.h>

#define CAN2_TX_MAX_PENDING_MS 20U
#define CAN1_TX_MAX_PENDING_MS 20U
static uint32_t can1_queued_ms[3];
static uint32_t can2_queued_ms[3];
volatile uint32_t can2_tx_expired;

void CAN2_ServiceTx(void)
{
    const uint32_t now = HAL_GetTick();
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    for (unsigned i = 0U; i < 3U; ++i) {
        const uint32_t mailbox = 1U << i;
        if (HAL_CAN_IsTxMessagePending(&hcan2, mailbox) &&
            (uint32_t)(now - can2_queued_ms[i]) >= CAN2_TX_MAX_PENDING_MS &&
            HAL_CAN_AbortTxRequest(&hcan2, mailbox) == HAL_OK) {
            can2_queued_ms[i] = now;
            can2_tx_expired++;
        }
    }
    __set_PRIMASK(mask);
}

HAL_StatusTypeDef can_filter_init(void)
{
    CAN_FilterTypeDef can_filter_st = {0};
    can_filter_st.SlaveStartFilterBank = 14;
    can_filter_st.FilterActivation = ENABLE;
    can_filter_st.FilterMode = CAN_FILTERMODE_IDMASK;
    can_filter_st.FilterScale = CAN_FILTERSCALE_32BIT;
    can_filter_st.FilterIdHigh = 0x0000;
    can_filter_st.FilterIdLow = 0x0000;
    can_filter_st.FilterMaskIdHigh = 0x0000;
    can_filter_st.FilterMaskIdLow = 0x0000;
    can_filter_st.FilterBank = 0;
    can_filter_st.FilterFIFOAssignment = CAN_RX_FIFO0;
    if (HAL_CAN_ConfigFilter(&hcan1, &can_filter_st) != HAL_OK) return HAL_ERROR;
    if (HAL_CAN_Start(&hcan1) != HAL_OK) return HAL_ERROR;
    if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK) return HAL_ERROR;

    can_filter_st.FilterBank = 14;
    if (HAL_CAN_ConfigFilter(&hcan2, &can_filter_st) != HAL_OK) return HAL_ERROR;
    if (HAL_CAN_Start(&hcan2) != HAL_OK) return HAL_ERROR;
    if (HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK) return HAL_ERROR;
    return HAL_OK;
}

/**
 * @brief          发送控制数据
 * @param[in]      can_handle 选择CAN1或CAN2
 * @param[in]      tx_header  CAN发送数据header
 * @param[in]      tx_data    发送数据
 * @return         none
 */
HAL_StatusTypeDef CAN_SendTxMessage(CanCtrlData_s *data)
{
    if (data == NULL || (data->hcan != &hcan1 && data->hcan != &hcan2)) return HAL_ERROR;
    uint32_t mailbox, mask = __get_PRIMASK();
    __disable_irq();
    if (data->hcan == &hcan1) {
        /* CAN1 开启仲裁重发后，取消过期目标，避免堵住 Pitch 握手和后续停机帧。
         * 与 CAN2 一样以入队时间计龄；发送仍是异步的，不阻塞共享控制任务。 */
        const uint32_t now = HAL_GetTick();
        for (unsigned i = 0U; i < 3U; ++i) {
            const uint32_t pending_mailbox = 1U << i;
            if (HAL_CAN_IsTxMessagePending(&hcan1, pending_mailbox) &&
                (uint32_t)(now - can1_queued_ms[i]) >= CAN1_TX_MAX_PENDING_MS)
                (void)HAL_CAN_AbortTxRequest(&hcan1, pending_mailbox);
        }
    }
    HAL_StatusTypeDef result = HAL_CAN_GetTxMailboxesFreeLevel(data->hcan) == 0 ? HAL_BUSY :
        HAL_CAN_AddTxMessage(data->hcan, &data->tx_header, data->tx_data, &mailbox);
    if (result == HAL_OK && data->hcan == &hcan1) {
        for (unsigned i = 0U; i < 3U; ++i)
            if (mailbox == (1U << i)) can1_queued_ms[i] = HAL_GetTick();
    }
    if (result == HAL_OK && data->hcan == &hcan2) {
        for (unsigned i = 0U; i < 3U; ++i)
            if (mailbox == (1U << i)) can2_queued_ms[i] = HAL_GetTick();
    }
    __set_PRIMASK(mask);
    return result;
}
