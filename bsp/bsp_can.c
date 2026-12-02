/**
 * @file    bsp_can.c
 * @brief   CAN 收发封装：中断收 → FreeRTOS 队列 → 任务里回调
 *
 * ── 为什么要有这一层 ──────────────────────────────────────────────
 *   HAL 的 CAN 接收是在中断里完成的（CAN1_RX0 中断 → HAL_CAN_IRQHandler）。
 *   中断里不能干重活（会抢占底盘/位姿任务），所以用经典三步：
 *
 *   CAN 总线 ──▶ RX 中断 ──▶ BspCan_OnRxIsr() 把报文塞进队列 s_q
 *                                          │
 *                        BspCan_Poll() ◀───┘（任务里周期调用）
 *                                          │
 *                                          ▼
 *                              s_cb(id, data, len) 回调给上层
 *
 *   中断只做"搬一条报文进队列"这一件极快的事；解析、响应都留到任务里做。
 */
#include "bsp_can.h"
#include "FreeRTOS.h"
#include "queue.h"
#include <string.h>
#include "can.h"

/* 队列里每个元素 = 一条 CAN 报文：id + 长度 + 最多 8 字节数据 */
typedef struct { uint32_t id; uint8_t len; uint8_t data[8]; } can_item_t;

static QueueHandle_t   s_q;   /* 收包队列：中断往里塞，任务往外取 */
static bsp_can_rx_cb_t s_cb;  /* 收到报文后的回调，谁想收 CAN 谁注册 */

void BspCan_Init(void)
{
    /* 队列长度 32：任务每 20ms 轮询一次，32 条足够缓冲突发的一串报文 */
    s_q = xQueueCreate(32, sizeof(can_item_t));

    /* 启动 CAN，并打开 FIFO0 的"有报文"中断。
     * ★必须 ActivateNotification，否则 CAN 收到报文也不进中断，
     *   典型症状是"发得出去、收不到"。 */
    (void)HAL_CAN_Start(&hcan1);
    (void)HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
}

/**
 * 发一条扩展帧 CAN 报文
 * @param ext_id 29 位扩展 ID
 * @param data   数据指针（≤8 字节）
 * @param len    数据长度 1..8
 * @return 0=成功，1=参数错或邮箱超时
 */
uint8_t BspCan_SendExt(uint32_t ext_id, const uint8_t *data, uint8_t len)
{
    CAN_TxHeaderTypeDef tx;
    uint32_t mailbox;   /* 实际占用的发送邮箱号，这里用不到，只为过参数 */
    uint32_t t0;

    if ((data == 0) || (len == 0U) || (len > 8U)) return 1U;   /* 参数非法 */

    tx.ExtId = ext_id;  tx.StdId = 0U;
    tx.IDE   = CAN_ID_EXT;      /* Emm_V5 固定用扩展帧 */
    tx.RTR   = CAN_RTR_DATA;    /* 数据帧（不是远程请求帧） */
    tx.DLC   = len;             /* 数据长度 0..8 */
    tx.TransmitGlobalTime = DISABLE;

    /* 往硬件邮箱塞报文；邮箱满（上一帧还没发完）就等，最多 1ms */
    t0 = HAL_GetTick();
    while (HAL_CAN_AddTxMessage(&hcan1, &tx, (uint8_t *)data, &mailbox) != HAL_OK) {
        if ((HAL_GetTick() - t0) > 1U) return 1U;   /* 超时：邮箱一直满，放弃 */
    }
    return 0U;
}

/**
 * 接收中断里调用：从 FIFO0 取一条报文，塞进队列。
 * ★注意：本函数必须由 HAL_CAN_RxFifo0MsgPendingCallback() 调用（中断上下文），
 *   否则 CAN 收到了报文也不会进队列、上层永远收不到。
 */
void BspCan_OnRxIsr(void)
{
    CAN_RxHeaderTypeDef rx;
    can_item_t it;
    BaseType_t woken = pdFALSE;

    if (s_q == 0) return;                        /* 还没初始化就进中断，直接丢 */
    memset(&it, 0, sizeof(it));

    /* 从 FIFO0 取一条报文；取失败（实际没报文）就返回 */
    if (HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &rx, it.data) != HAL_OK) return;

    it.id  = (rx.IDE == CAN_ID_EXT) ? rx.ExtId : rx.StdId;  /* 统一存 id，不再区分标准/扩展 */
    it.len = (uint8_t)rx.DLC;

    /* ★中断里只能用 xQueueSendFromISR，不能用 xQueueSend（会卡死/断言） */
    (void)xQueueSendFromISR(s_q, &it, &woken);
    portYIELD_FROM_ISR(woken);   /* 若有更高优先级任务被唤醒，立刻切过去 */
}

/**
 * 任务里周期调：把队列里积压的报文全取出来，逐条回调。
 * 超时 0 = 不阻塞：有多少取多少，取完就返回，绝不卡任务。
 */
void BspCan_Poll(void)
{
    can_item_t it;
    if (s_q == 0) return;

    while (xQueueReceive(s_q, &it, 0U) == pdTRUE) {
        if (s_cb != 0) s_cb(it.id, it.data, it.len);
    }
}

void BspCan_SetRxCallback(bsp_can_rx_cb_t cb) { s_cb = cb; }
