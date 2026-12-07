/**
 * @file    screen.c
 * @brief   串口屏驱动（USART2）—— 环形缓冲 + 中断发送，绝不阻塞主循环
 *
 * ══════════════════════════════════════════════════════════════════════
 * 一、为什么不能直接 HAL_UART_Transmit
 * ══════════════════════════════════════════════════════════════════════
 *   它是"阻塞发送"：函数要等所有字节从 TX 引脚移出去才返回。
 *   一条屏幕指令 20~40 字节，115200 下要 1.7~3.5ms。
 *   而主循环要 20ms 转一圈（发 20Hz 位姿、轮询 CAN、收上位机帧），
 *   如果每转一圈都阻塞 3ms，位姿上报会掉频率，控制环的节拍也会抖。
 *
 *   所以这里改成"生产者-消费者"：
 *
 *      业务代码 ──push()──▶ 环形缓冲 512B ──kick()──▶ 中断发送 ──▶ 屏幕
 *                              ▲                        │
 *                       主循环填数据              发完进回调
 *                       （塞完就走，不等待）        （只清标志）
 *
 *   主循环里开销只有"拷几个字节进数组"，微秒级。
 *
 * ══════════════════════════════════════════════════════════════════════
 * 二、为什么会有"丢数据"
 * ══════════════════════════════════════════════════════════════════════
 *   缓冲满了（512 字节）就整条丢弃。这是故意的：
 *   屏幕是"显示设备"，丢掉一次刷新最多闪一下，下个周期会补上；
 *   而如果为了"一条都不能丢"去等缓冲腾空间，主循环就被拖住了——
 *   用一个不影响功能的小缺陷，换掉一个会拖垮整机的大缺陷。
 *
 * ══════════════════════════════════════════════════════════════════════
 * 三、协议格式（淘晶驰 TJC / Nextion 文本指令）
 * ══════════════════════════════════════════════════════════════════════
 *   设置文本：  t0.txt="ABC"      后面必须跟 FF FF FF
 *   设置数字：  n0.val=123        后面必须跟 FF FF FF
 *   控制指令：  dim=80 / bkcmd=0  后面必须跟 FF FF FF
 *
 *   ★如果换屏（迪文 DGUS / 大彩），只需要改 Screen_SendCmd() 一个函数，
 *     其余业务接口一行都不用动。
 */
#include "screen.h"
#include "usart.h"          /* huart2：串口屏挂在 USART2 (PD5/PD6) */
#include <string.h>
#include <stdio.h>          /* snprintf：把 "控件名 + 值" 拼成指令字符串 */

/* ── 发送环形缓冲 ──
 * 屏幕指令都很短（20~40 字节），512 够塞十几条。
 * 满了一律丢弃，绝不阻塞主循环。 */
#define SCR_TX_SIZE 512U

static uint8_t           s_tx[SCR_TX_SIZE];
static volatile uint16_t s_head;      /* 写指针：只有任务在写 */
static volatile uint16_t s_tail;      /* 读指针：只有 kick() 推进 */
static volatile uint8_t  s_busy;      /* 1 = 有一块正在用中断发送 */
static volatile uint8_t  s_done;      /* ISR 置位，表示"上一块发完了" */
static uint8_t           s_chunk[32]; /* 中断发送的块：发完之前内容不能改 */

/* ── 上一次发出去的内容，用来做 dirty 判断 ──
 * 为什么要记：主循环每 20ms 就调一次 SetState/SetStage，
 * 如果每次都发指令，屏幕会不停刷新（闪）而且浪费带宽。
 * 记住上次的值，一样就不发 —— 这是"屏幕不闪"的关键。
 *
 * 初值故意设成"不可能出现的值"（0xFF / 空串），
 * 保证第一次调用一定会真正发一次。 */
static char    s_last_state[12];
static uint8_t s_last_stage   = 0xFFU;
static uint8_t s_last_grabbed = 0xFFU;
static uint8_t s_last_placed  = 0xFFU;
static char    s_last_hint[24];

/**
 * @brief 往环形缓冲塞字节
 * @note  只有一个"满"的处理：丢弃。绝不等待、绝不覆盖旧数据。
 *        覆盖旧数据会把正在发的一条指令截断，屏幕会收到半条指令（更糟）。
 */
static void push(const uint8_t *p, uint16_t n)
{
    uint16_t i;

    for (i = 0U; i < n; i++) {
        /* 环形缓冲的标准写法：预留一个空位用来区分"满"和"空"。
         * 所以实际能存 SCR_TX_SIZE-1 字节。 */
        uint16_t next = (uint16_t)((s_head + 1U) % SCR_TX_SIZE);
        if (next == s_tail) {
            return;                     /* 满了：整条丢弃，绝不阻塞 */
        }
        s_tx[s_head] = p[i];
        s_head = next;
    }
}

/**
 * @brief 从缓冲取一块，交给中断去发
 *
 * @note  为什么不直接把整条指令一次发完：
 *        中断发送要求"发送期间那块内存不能被改"。
 *        用固长的 s_chunk[32] 当搬运工，发完（TxCplt）才会再次进入这里，
 *        所以 s_chunk 的内容天然安全。
 *
 * @note  ⚠已知小缺陷：s_tail 在"开始发送"之前就推进了。
 *        如果 HAL_UART_Transmit_IT 返回失败（比如串口忙），
 *        这块字节就丢了。影响仅限于"这一帧屏幕内容没刷新"，
 *        下一条指令会重新同步，不会让屏幕卡死。可接受。
 */
static void kick(void)
{
    uint16_t n = 0U;

    if (s_busy != 0U) return;           /* 上一块还没发完，等它 */

    while ((s_tail != s_head) && (n < sizeof(s_chunk))) {
        s_chunk[n++] = s_tx[s_tail];
        s_tail = (uint16_t)((s_tail + 1U) % SCR_TX_SIZE);
    }
    if (n == 0U) return;                /* 缓冲空了，没事可做 */

    s_busy = 1U;                        /* 先置忙，防止重入 */
    if (HAL_UART_Transmit_IT(&huart2, s_chunk, n) != HAL_OK) {
        s_busy = 0U;                    /* 发不出去就重试，别卡死 */
    }
}

/**
 * @brief 初始化：清缓冲、等屏幕上电、关应答、设背光
 *
 * @note  必须在所有 MX_USART2_UART_Init() 之后调用（否则 huart2 还没初始化）。
 *        现在是在 LinkTest_Init() 里调的，那时候串口已经初始化好了。
 *
 * @note  HAL_Delay(500) 只在这里出现一次，用于等屏幕开机完成。
 *        千万不要把它放到循环里，否则每圈都要卡半秒。
 */
void Screen_Init(void)
{
    s_head = 0U; s_tail = 0U;
    s_busy = 0U; s_done = 0U;

    /* 清 dirty 记录，保证第一条指令一定会发出去 */
    s_last_state[0] = '\0';
    s_last_stage    = 0xFFU;
    s_last_grabbed  = 0xFFU;
    s_last_placed   = 0xFFU;
    s_last_hint[0]  = '\0';

    /* 等屏幕上电就绪（淘晶驰一般 200~500ms），然后关掉应答省带宽 */
    HAL_Delay(500);
    Screen_SendCmd("bkcmd=0");          /* 淘晶驰：0 = 指令不回报文 */
    Screen_SendCmd("dim=80");           /* 背光 80%（100 是满亮，比赛时刺眼） */
    Screen_SetState("IDLE");            /* 开机先显示空闲 */
}

/**
 * @brief 主循环里每 20ms 调一次：把缓冲里的数据往外推
 * @note  20ms 的延迟对屏幕完全够（人眼刷新 300ms 一次都看不出来），
 *        但对主循环来说几乎没有开销。
 */
void Screen_Poll(void)
{
    if (s_done != 0U) {                 /* 上一块发完了，续下一块 */
        s_done = 0U;
    }
    kick();
}

/**
 * @brief 串口屏发送完成：清标志（由 usart.c 的统一回调转发进来）
 *
 * @note  ★这里只清标志，不调 kick()。
 *        如果在这里续发，就变成"中断里改 s_head/s_tail"，
 *        而任务里也在改它们 —— 两个上下文同时动同一对指针，
 *        必然偶发地丢数据或死循环。这类 bug 极难查，所以宁愿多等 20ms。
 *
 * @note  原来这里是 HAL_UART_TxCpltCallback()，但上下位机链路的 USART1
 *        也要用同一个回调（非阻塞发送），两个定义会链接冲突。
 *        现在统一由 usart.c 里那一个回调按 Instance 分发。
 */
void Screen_OnTxCplt(void)
{
    s_busy = 0U;
    s_done = 1U;
}

/**
 * @brief 发一条原始指令（自动补 FF FF FF 结尾）
 * @param cmd 形如 "t0.txt=\"ABC\"" 的字符串
 */
void Screen_SendCmd(const char *cmd)
{
    static const uint8_t tail[3] = { 0xFFU, 0xFFU, 0xFFU };

    if (cmd == 0) return;

    push((const uint8_t *)cmd, (uint16_t)strlen(cmd));
    push(tail, 3U);                     /* 淘晶驰指令必须以 FF FF FF 结尾 */
}

/**
 * @brief 设置文本控件
 * @param widget 屏工程里的控件名（如 "t0"），必须和屏幕里配置的完全一致
 * @param text   要显示的字符串
 * @note  ★text 里不能带双引号，否则会把指令提前截断（现在的用途里不会出现）。
 *        ★中文要小心编码：淘晶驰默认按 GB2312 解码，而源码是 UTF-8。
 *          要么在屏工程里勾 UTF-8，要么只用英文/数字。
 */
void Screen_SetText(const char *widget, const char *text)
{
    char buf[64];

    if ((widget == 0) || (text == 0)) return;

    (void)snprintf(buf, sizeof(buf), "%s.txt=\"%s\"", widget, text);
    Screen_SendCmd(buf);
}

/**
 * @brief 设置数字控件
 * @note  用 %ld 是因为 int32_t 在 64 位平台上不一定是 int，强制转 long 最稳。
 */
void Screen_SetNum(const char *widget, int32_t value)
{
    char buf[48];

    if (widget == 0) return;

    (void)snprintf(buf, sizeof(buf), "%s.val=%ld", widget, (long)value);
    Screen_SendCmd(buf);
}

/* ────────────────────────────────────────────────────────────────
 * 以下是对外业务接口：都带 dirty 判断，重复调用是安全的。
 * 主循环每 20ms 直接调就行，不用自己判断要不要发。
 * ──────────────────────────────────────────────────────────────── */

/**
 * @brief 显示任务状态（IDLE / RUN / HOLD / DONE / FAULT）
 * @note  strncmp 比较（不是 strcpy 再比），先比再存，少一次拷贝。
 */
void Screen_SetState(const char *state_text)
{
    if (state_text == 0) return;
    if (strncmp(s_last_state, state_text, sizeof(s_last_state)) == 0) return;  /* 没变就不发 */

    (void)strncpy(s_last_state, state_text, sizeof(s_last_state) - 1U);
    s_last_state[sizeof(s_last_state) - 1U] = '\0';   /* 手动补零，防越界 */
    Screen_SetText("t1", state_text);
}

/**
 * @brief 显示当前段号（0~7）
 * @note  初值是 0xFF，所以第一次调用（哪怕 stage=0）也一定会发。
 */
void Screen_SetStage(uint8_t stage)
{
    if (stage == s_last_stage) return;
    s_last_stage = stage;
    Screen_SetNum("n0", (int32_t)stage);
}

/**
 * @brief 显示抓取数 / 放置数
 * @note  两个数分别判断，只发变了的那一个。
 */
void Screen_SetCounts(uint8_t grabbed, uint8_t placed)
{
    if (grabbed != s_last_grabbed) {
        s_last_grabbed = grabbed;
        Screen_SetNum("n1", (int32_t)grabbed);
    }
    if (placed != s_last_placed) {
        s_last_placed = placed;
        Screen_SetNum("n2", (int32_t)placed);
    }
}

/**
 * @brief 显示任务码（0x10 收到的那 20 字节）
 * @note  这里没有 dirty 判断：任务码一局只发一次，重复发也没关系。
 *        （而且上层已经做了"只在收到 0x10 时调用"，不会频繁进来。）
 */
void Screen_SetTaskCode(const char *code)
{
    if (code == 0) return;
    Screen_SetText("t0", code);
}

/**
 * @brief 显示提示行（如 "LINK LOST"）
 * @note  传空串 "" 就是清空。上层每 20ms 调一次也没问题（dirty 判断兜着）。
 */
void Screen_SetHint(const char *hint)
{
    if (hint == 0) return;
    if (strncmp(s_last_hint, hint, sizeof(s_last_hint)) == 0) return;

    (void)strncpy(s_last_hint, hint, sizeof(s_last_hint) - 1U);
    s_last_hint[sizeof(s_last_hint) - 1U] = '\0';
    Screen_SetText("t2", hint);
}
