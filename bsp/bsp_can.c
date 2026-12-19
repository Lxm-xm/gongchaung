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
static bsp_can_rx_cb_t s_cb;

/* 诊断：发送失败次数（邮箱满/超时）。用来判断"是不是压根没发出去"。 */
static uint32_t s_tx_fail;
static volatile uint32_t s_rx_raw;  /* 中断从 FIFO0 取出的总帧数，含非电机帧 */
static uint8_t s_init_errors;

void BspCan_Init(void)
{
    CAN_FilterTypeDef f;

    /* 队列长度 32：任务每 20ms 轮询一次，32 条足够缓冲突发的一串报文 */
    s_q = xQueueCreate(32, sizeof(can_item_t));
    s_init_errors = (s_q == 0) ? 1U : 0U;

    /* ★★ 配置接收过滤器：接受所有报文（mask=0 表示所有位都不关心）。
     * STM32 的 CAN 过滤器不配的话，默认一个报文都不收，
     * 症状就是「发得出去、收不到」→ enc_mask 恒为 0、电机判离线。 */
    f.FilterBank = 0;
    f.FilterMode = CAN_FILTERMODE_IDMASK;
    f.FilterScale = CAN_FILTERSCALE_32BIT;
    f.FilterIdHigh = 0x0000;
    f.FilterIdLow = 0x0000;
    f.FilterMaskIdHigh = 0x0000;
    f.FilterMaskIdLow = 0x0000;
    f.FilterFIFOAssignment = CAN_RX_FIFO0;
    f.FilterActivation = ENABLE;
    f.SlaveStartFilterBank = 14;
    if (HAL_CAN_ConfigFilter(&hcan1, &f) != HAL_OK) s_init_errors |= 2U;

    /* 启动 CAN，并打开 FIFO0 的"有报文"中断。
     * ★必须 ActivateNotification，否则 CAN 收到报文也不进中断。 */
    if (HAL_CAN_Start(&hcan1) != HAL_OK) s_init_errors |= 4U;
    if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
        s_init_errors |= 8U;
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

    /* 往硬件邮箱塞报文；邮箱满就等，最多 5ms。
     * ★原来只给 1ms：500kbps 下一帧约 0.25ms，Emm_Poll 一次连发 4 条位置查询，
     *   加上使能/调速帧，3 个邮箱很容易在 1ms 内排不空，超时的帧直接被丢掉，
     *   对应电机就收不到查询、不回包、被判离线。放宽到 5ms 给总线排队余量。 */
    t0 = HAL_GetTick();
    while (HAL_CAN_AddTxMessage(&hcan1, &tx, (uint8_t *)data, &mailbox) != HAL_OK) {
        if ((HAL_GetTick() - t0) > 5U) {
            s_tx_fail++;
            return 1U;                  /* 超时：邮箱一直满，放弃 */
        }   /* 超时：邮箱一直满，放弃 */
    }
    return 0U;
}

uint8_t BspCan_WaitTxIdle(uint32_t timeout_ms)
{
    uint32_t start = HAL_GetTick();
    while (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) != 3U) {
        if (HAL_GetTick() - start >= timeout_ms) {
            s_tx_fail++;
            return 1U;
        }
    }
    return 0U;
}

/**
 * 接收中断里调用：把 FIFO0 里积压的报文全部取出塞进队列。
 * ★注意：本函数必须由 HAL_CAN_RxFifo0MsgPendingCallback() 调用（中断上下文），
 *   否则 CAN 收到了报文也不会进队列、上层永远收不到。
 */
void BspCan_OnRxIsr(void)
{
    CAN_RxHeaderTypeDef rx;
    can_item_t it;
    BaseType_t woken = pdFALSE;

    if (s_q == 0) return;                        /* 还没初始化就进中断，直接丢 */

    /* ★★★ 必须一次把 FIFO0 取干净 ★★★
     * 原实现每次中断只取 1 条就返回。四台电机的 0x36 位置回包是连着来的，
     * FIFO 里经常同时堆着几条；只取 1 条剩下几条要等硬件再触发中断，
     * 一旦中断没及时进来，落后的那几台就会超过 Emm_Poll 的 200ms 在线窗口，
     * 被判成掉线 → enc_mask 缺位 → Chassis 全停。这正是「固定某两台不转」的典型成因。 */
    for (;;) {
        memset(&it, 0, sizeof(it));                            /* ★先清零，再收数据（顺序不能反） */
        if (HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &rx, it.data) != HAL_OK) break;
        s_rx_raw++;

        it.id  = (rx.IDE == CAN_ID_EXT) ? rx.ExtId : rx.StdId;  /* 统一存 id，不再区分标准/扩展 */
        it.len = (uint8_t)rx.DLC;

        /* 中断里只能用 xQueueSendFromISR，不能用 xQueueSend（会卡死/断言） */
        (void)xQueueSendFromISR(s_q, &it, &woken);
    }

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

/* ==================================================================
 * 诊断接口：把"看不见的 CAN 问题"变成数字
 * ==================================================================
 * 为什么要它："车一顿一顿"可能是总线误码，也可能只是偶发丢包，
 * 没有错误计数就只能靠猜。ESR 里 TEC/REC 是 CAN 控制器自己统计的
 * 发送/接收错误次数，最能说明总线健康度。
 */
void BspCan_Diag(bsp_can_diag_t *diag)
{
    const uint32_t esr = CAN1->ESR;
    diag->tec = (uint8_t)((esr & CAN_ESR_TEC) >> CAN_ESR_TEC_Pos);
    diag->rec = (uint8_t)((esr & CAN_ESR_REC) >> CAN_ESR_REC_Pos);
    diag->lec = (uint8_t)((esr & CAN_ESR_LEC) >> CAN_ESR_LEC_Pos);
    diag->flags = (uint8_t)(esr & (CAN_ESR_EWGF | CAN_ESR_EPVF | CAN_ESR_BOFF));
    diag->free_mailboxes = (uint8_t)HAL_CAN_GetTxMailboxesFreeLevel(&hcan1);
    diag->init_errors = s_init_errors;
    diag->tx_fail = s_tx_fail;
    diag->rx_raw = s_rx_raw;
}
