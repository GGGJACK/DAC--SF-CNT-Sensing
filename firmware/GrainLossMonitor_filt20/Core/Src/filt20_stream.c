#include "filt20_stream.h"
#include "lp20_filtfilt.h"
#include "lp12_fir.h"
#include "main.h"
#include "save_info.h"
#include "usbd_cdc_if.h"

#include <stdio.h>
#include <string.h>

extern USBD_HandleTypeDef hUsbDeviceFS;

/* ======================================================================
 * 三种滤波模式
 *   0x0B  20 Hz 前后向（零相位，filtfilt）：攒满 2000 点成段处理，延迟 1.128 s
 *   0x0C  20 Hz 因果单程（只跑正向）：逐点输出，延迟约 21 ms
 *   0x0D  20 Hz 零相位 + 1.2 Hz 零相位 FIR（"压平"）：
 *         先做与 0x0B 相同的 20 Hz 零相位滤波，再在 200 Hz 抽取域做 1.2 Hz
 *         对称线性相位 FIR（241 抽头，±600 ms，真零相位），输出 <v>:raw,flat。
 * ==================================================================== */

/* ---- 成段处理（0x0B / 0x0D）的缓冲 ------------------------------------- */
/* 段缝伪迹修正（2026-12-15）：
 * 原先每段单独做奇对称外推，段首 15 点外推把段内的大幅 50 Hz 工频镜像出来，
 * filtfilt 在段首产生 0.1~0.4 V、持续约 50 ms 的瞬态尖刺。现在改成拼接上下文：
 *   s_in = [上一段末尾 ctx 点 | 本段 2000 点 | 下一段头部 ctx 点]
 * 整体过 filtfilt，只取中间本段的 2000 点输出。边界瞬态落进被丢弃的
 * 上下文中，输出与"连续整段 filtfilt"的差 < 1e-3 V（原来最大 0.43 V）。
 * 代价：本段要等下一段凑够 ctx 点（2 kHz 下 ctx/2 ms）才开始处理。
 *
 * ctx 取值：
 *   0x0B: 256 点（128 ms）→ 总延迟 1.128 s
 *   0x0D: 1210 点（605 ms）→ 总延迟 1.605 s。其中：
 *         - 20 Hz 零相位级需要 ≥256 点上下文（与 0x0B 相同），1210 点绰绰有余；
 *         - 1.2 Hz 级是抽取域 241 抽头对称 FIR（±120 个 200 Hz 点 = ±600 ms），
 *           记忆有限；取 1210 点上下文（121 个抽取点，块首落在抽取网格上），
 *           与连续整段零相位滤波完全一致（离线仿真 max < 1e-5 V，无段缝）。
 *           （若用 4 阶 IIR filtfilt 做 1.2 Hz，τ≈143 ms，256 点上下文会残留
 *             ~0.1 V 的段缝误差，加长到 1536 点仍有 13~19 mV，所以第二级
 *             改为有限记忆的线性相位 FIR。）
 * 两模式共用一套缓冲，按最大 span 开：4420 点。 */
#define FILT20_CTX       256U                       /* 0x0B 上下文（点） */
#define FILT20_CTX_FLAT  LP12_CTX_SAMPLES           /* 0x0D 上下文 = 1210 点 (121 个抽取点) */
#define FILT20_SPAN_MAX  (FILT20_N + 2U * FILT20_CTX_FLAT)        /* 4420 = LP12_SPAN_SAMPLES */
#define FILT20_WORK_MAX  (FILT20_SPAN_MAX + 2U * LP20_PADLEN)     /* 4450 */
static float s_buf[2][FILT20_N];
static float s_out[FILT20_SPAN_MAX];
static float s_in[FILT20_SPAN_MAX];
static float s_work[FILT20_WORK_MAX];
static float   s_ctx[FILT20_CTX_FLAT];  /* 上一段末尾 ctx 点（按模式取前 ctx 个） */
static uint8_t s_ctx_valid;

static volatile uint16_t s_fill[2];
static volatile uint8_t  s_active;
static volatile uint8_t  s_ready;

/* ---- 模式 0x0C 的因果二阶级联 ------------------------------------------
 * 系数逐字复制自 lp20_filtfilt.c 的 sos 表（butter(4,20Hz,fs=2000)，
 * 两级级联、每级直流增益为 1，反馈用 SciPy 的减号约定）。
 * 那份文件保持原样不改；若将来重新设计滤波器，这里的表必须同步。
 */
static const float s_csos[2][5] = {
    {0.00093253841562945794f, 0.0018650768312589159f,
     0.00093253841562945794f, -1.8866095826215064f, 0.89033973628402419f},
    {0.00096348432551229823f, 0.0019269686510245965f,
     0.00096348432551229823f, -1.9492159580258417f, 0.95306989532789088f}
};
/* 稳态初值表，取自同一文件的 float 分支，用于首样本预置，消除启动瞬态。 */
static const float s_czi[2][2] = {
    {0.9990609701005795f, -0.8894014141284691f},
    {0.9990507526231396f, -0.9521199504774390f}
};

static float   s_cstate[2][2];
static uint8_t s_cprimed;

/* 中断写、主循环读的环形缓冲：2 kHz 下 512 点 = 256 ms */
#define RING_N 512U
static float             s_ring[RING_N];
static volatile uint16_t s_rhead;
static volatile uint16_t s_rtail;
static volatile uint32_t s_overflow;

/* ---- 公共 -------------------------------------------------------------- */
static volatile float    s_acc;
static volatile uint8_t  s_acc_cnt;

static volatile uint32_t s_rec_ok;
static volatile uint32_t s_rec_drop;
static volatile uint32_t s_period_ms;
static volatile uint32_t s_tick_last;
static volatile uint8_t  s_started;
static volatile uint8_t  s_last_mode;

/* ---- USB 分块发送 ------------------------------------------------------ */
#define TX_CHUNK 512U
static char     s_chunk[TX_CHUNK];
static uint16_t s_chunk_len;

static void tx_wait_idle(uint32_t timeout_ms)
{
    USBD_CDC_HandleTypeDef *hcdc =
        (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    uint32_t t0 = HAL_GetTick();

    if (hcdc == NULL)
    {
        return;
    }
    while (hcdc->TxState != 0U)
    {
        if ((HAL_GetTick() - t0) > timeout_ms)
        {
            break;
        }
    }
}

static void tx_flush(void)
{
    if (s_chunk_len == 0U)
    {
        return;
    }
    tx_wait_idle(100U);
    (void)CDC_Transmit_FS((uint8_t *)s_chunk, s_chunk_len);
    tx_wait_idle(100U);
    s_chunk_len = 0U;
}

static void tx_two(float raw_mv, float filt_mv)
{
    int n;

    if (s_chunk_len > (TX_CHUNK - 40U))
    {
        tx_flush();
    }
    n = snprintf(&s_chunk[s_chunk_len], (size_t)(TX_CHUNK - s_chunk_len),
                 "<v>:%.5f,%.5f\r\n", (double)raw_mv, (double)filt_mv);
    if (n > 0)
    {
        uint32_t used = (uint32_t)s_chunk_len + (uint32_t)n;
        s_chunk_len = (used >= TX_CHUNK) ? (uint16_t)(TX_CHUNK - 1U)
                                         : (uint16_t)used;
    }
}

static void tx_one(float v)
{
    int n;

    if (s_chunk_len > (TX_CHUNK - 24U))
    {
        tx_flush();
    }
    n = snprintf(&s_chunk[s_chunk_len], (size_t)(TX_CHUNK - s_chunk_len),
                 "<v>:%.5f\r\n", (double)v);
    if (n > 0)
    {
        uint32_t used = (uint32_t)s_chunk_len + (uint32_t)n;
        s_chunk_len = (used >= TX_CHUNK) ? (uint16_t)(TX_CHUNK - 1U)
                                         : (uint16_t)used;
    }
}

static void tx_text(char *s)
{
    uint16_t len = (uint16_t)strlen(s);

    if (len == 0U)
    {
        return;
    }
    tx_flush();
    tx_wait_idle(100U);
    (void)CDC_Transmit_FS((uint8_t *)s, len);
}

/* ---- 因果单程：两级 DF2T ------------------------------------------------ */

static void causal_prime(float x0)
{
    uint8_t i;

    for (i = 0U; i < 2U; ++i)
    {
        s_cstate[i][0] = s_czi[i][0] * x0;
        s_cstate[i][1] = s_czi[i][1] * x0;
    }
    s_cprimed = 1U;
}

static float causal_step(float x)
{
    uint8_t i;

    for (i = 0U; i < 2U; ++i)
    {
        const float *c = s_csos[i];
        const float y = c[0] * x + s_cstate[i][0];

        s_cstate[i][0] = c[1] * x - c[3] * y + s_cstate[i][1];
        s_cstate[i][1] = c[2] * x - c[4] * y;
        x = y;
    }
    return x;
}

static void causal_reset(void)
{
    s_cprimed = 0U;
    s_cstate[0][0] = 0.0f;
    s_cstate[0][1] = 0.0f;
    s_cstate[1][0] = 0.0f;
    s_cstate[1][1] = 0.0f;
    s_rhead = 0U;
    s_rtail = 0U;
}

/* ---- 对外接口 ---------------------------------------------------------- */

uint8_t FILT20_Channel(void)
{
    uint32_t ch = xMacInfo.select_m1ch;

    if (ch >= 8U)
    {
        ch = 0U;
    }
    return (uint8_t)ch;
}

void FILT20_Push(float mv)
{
    uint8_t  mode = (uint8_t)xMacInfo.mode_index;
    uint8_t  a;
    float    avg;
    uint16_t head;

    if (mode != FILT20_MODE && mode != FILT20_MODE_CAUSAL &&
        mode != FILT20_MODE_FLAT)
    {
        return;
    }

    /* 抽取：40 kHz -> 2 kHz，20 点滑动平均 */
    s_acc += mv;
    if ((uint8_t)(s_acc_cnt + 1U) < FILT20_DECIM)
    {
        s_acc_cnt = (uint8_t)(s_acc_cnt + 1U);
        return;
    }
    avg = s_acc / (float)FILT20_DECIM;
    s_acc = 0.0f;
    s_acc_cnt = 0U;

    if (mode == FILT20_MODE_CAUSAL)
    {
        if (s_cprimed == 0U)
        {
            causal_prime(avg);
        }
        head = s_rhead;
        if ((uint16_t)(head - s_rtail) >= RING_N)
        {
            s_overflow++;
            return;
        }
        s_ring[head % RING_N] = causal_step(avg);
        s_rhead = (uint16_t)(head + 1U);
        return;
    }

    /* ---- 模式 0x0B / 0x0D：攒段 ---- */
    a = s_active;
    if ((s_ready & (uint8_t)(1U << a)) != 0U)
    {
        s_rec_drop++;
        return;
    }

    s_buf[a][s_fill[a]] = avg;
    s_fill[a] = (uint16_t)(s_fill[a] + 1U);

    if (s_fill[a] >= FILT20_N)
    {
        uint8_t b = (uint8_t)(a ^ 1U);

        s_fill[a] = 0U;
        s_ready = (uint8_t)(s_ready | (uint8_t)(1U << a));
        if ((s_ready & (uint8_t)(1U << b)) == 0U)
        {
            s_active = b;
        }
        s_period_ms = HAL_GetTick() - s_tick_last;
        s_tick_last = HAL_GetTick();
    }
}

uint32_t FILT20_ProcessPending(void)
{
    uint32_t done = 0U;
    uint8_t  mode = (uint8_t)xMacInfo.mode_index;
    uint8_t  i;

    if (mode != FILT20_MODE && mode != FILT20_MODE_CAUSAL &&
        mode != FILT20_MODE_FLAT)
    {
        s_started = 0U;
        s_last_mode = 0U;
        return 0U;
    }

    /* 换模式时清干净，避免上一模式的残留状态 */
    if (s_started == 0U || s_last_mode != mode)
    {
        char msg[176];

        s_started = 1U;
        s_last_mode = mode;
        s_ctx_valid = 0U;
        if (mode == FILT20_MODE_CAUSAL)
        {
            causal_reset();
            (void)snprintf(msg, sizeof(msg),
                           "# FILT20-CAUSAL: fs=%u Hz (src %u/%u), fc=20 Hz, "
                           "butter4 single-pass, delay~21 ms, ch=%u\r\n",
                           (unsigned)FILT20_FS_HZ, (unsigned)FILT20_SRC_HZ,
                           (unsigned)FILT20_DECIM, (unsigned)FILT20_Channel());
        }
        else if (mode == FILT20_MODE_FLAT)
        {
            (void)snprintf(msg, sizeof(msg),
                           "# FILT20-FLAT: fs=%u Hz (src %u/%u), 20Hz zero-phase + "
                           "1.2Hz zero-phase FIR(%u taps), ctx=%u, N=%u, ch=%u, "
                           "delay~%u ms\r\n",
                           (unsigned)FILT20_FS_HZ, (unsigned)FILT20_SRC_HZ,
                           (unsigned)FILT20_DECIM, (unsigned)LP12_FIR_TAPS_DEC,
                           (unsigned)FILT20_CTX_FLAT, (unsigned)FILT20_N,
                           (unsigned)FILT20_Channel(),
                           (unsigned)((FILT20_N + FILT20_CTX_FLAT) / 2U));
        }
        else
        {
            (void)snprintf(msg, sizeof(msg),
                           "# FILT20: fs=%u Hz (src %u Hz / %u), fc=20 Hz, "
                           "butter4 sosfiltfilt, N=%u, ch=%u\r\n",
                           (unsigned)FILT20_FS_HZ, (unsigned)FILT20_SRC_HZ,
                           (unsigned)FILT20_DECIM, (unsigned)FILT20_N,
                           (unsigned)FILT20_Channel());
        }
        tx_text(msg);
    }

    /* ---- 模式 0x0C：把环形缓冲排空，逐点发 ---- */
    if (mode == FILT20_MODE_CAUSAL)
    {
        uint16_t tail = s_rtail;

        while (tail != s_rhead)
        {
            tx_one(s_ring[tail % RING_N]);
            tail = (uint16_t)(tail + 1U);
        }
        s_rtail = tail;
        /* 不在这里无条件 flush：tx_one 会在缓冲将满时自己发。
         * 每次只发十几字节的小包会被 USB 帧开销吃掉，2000 包/秒根本跑不动。
         * 代价是末尾最多留 488 字节（约 35 点 = 17 ms）在缓冲里，
         * 换模式时 tx_text 会把它冲掉。 */
        return 0U;
    }

    /* ---- 模式 0x0B / 0x0D：成段处理（带左右上下文，消除段缝尖刺）----
     *   0x0B: 20 Hz 零相位（ctx 256）
     *   0x0D: 20 Hz 零相位 -> 1.2 Hz 零相位 FIR（ctx 1200） */
    {
        const uint8_t  flat = (uint8_t)(mode == FILT20_MODE_FLAT);
        const uint16_t ctx = (uint16_t)(flat ? FILT20_CTX_FLAT : FILT20_CTX);
        const uint16_t span = (uint16_t)(FILT20_N + 2U * ctx);
        const uint32_t wait_ms = flat ? 1500U : 200U;

        for (i = 0U; i < 2U; ++i)
        {
            lp20_status_t st;
            const float  *yout;
            uint16_t k;
            uint32_t t0;
            uint8_t nb;

            if ((s_ready & (uint8_t)(1U << i)) == 0U)
            {
                continue;
            }

            nb = (uint8_t)(i ^ 1U);

            /* 左上下文：上一段末尾 ctx 点；进入模式后的第一段没有上文，用首样本填平 */
            if (s_ctx_valid != 0U)
            {
                for (k = 0U; k < ctx; ++k)
                {
                    s_in[k] = s_ctx[k];
                }
            }
            else
            {
                const float first = s_buf[i][0];

                for (k = 0U; k < ctx; ++k)
                {
                    s_in[k] = first;
                }
            }

            /* 等下一段（正填在另一半缓冲里）凑够 ctx 点头部，作为右上下文。
             * 正常节拍：0x0B 等 128 ms；0x0D 等 600 ms（= FIR 半长）。
             * 超时兜底防止异常状态下卡死；AT 命令把模式切走时提前退出。 */
            t0 = HAL_GetTick();
            while ((s_fill[nb] < ctx) &&
                   ((s_ready & (uint8_t)(1U << nb)) == 0U) &&
                   ((HAL_GetTick() - t0) < wait_ms) &&
                   ((uint8_t)xMacInfo.mode_index == mode))
            {
            }

            if ((uint8_t)xMacInfo.mode_index != mode)
            {
                s_ready = (uint8_t)(s_ready & (uint8_t)~(1U << i));
                continue;
            }

            for (k = 0U; k < FILT20_N; ++k)
            {
                s_in[ctx + k] = s_buf[i][k];
            }
            for (k = 0U; k < ctx; ++k)
            {
                s_in[ctx + FILT20_N + k] = s_buf[nb][k];
            }

            /* 本段末尾 ctx 点存下来，给下一段当左上下文 */
            for (k = 0U; k < ctx; ++k)
            {
                s_ctx[k] = s_buf[i][FILT20_N - ctx + k];
            }
            s_ctx_valid = 1U;

            st = LP20_FiltFilt(s_in, s_out, span,
                               s_work, (size_t)span + 2U * LP20_PADLEN);
            if (st == LP20_OK && flat != 0U)
            {
                /* 第二级：1.2 Hz 零相位低通（抽取域 241 抽头对称 FIR，±600 ms）。
                 * 输入 s_out = 20 Hz 滤波后的整个 span（4420 点）；
                 * 输出写到 s_in[0..1999]（此时 s_in 已不再需要）。 */
                LP12_FirFlat2000(s_out, s_in);
                yout = s_in;
            }
            else
            {
                yout = &s_out[ctx];
            }

            if (st == LP20_OK)
            {
                uint32_t n;

                for (n = 0U; n < FILT20_N; ++n)
                {
                    tx_two(s_buf[i][n], yout[n]);
                }
                tx_flush();
                s_rec_ok++;
                done++;

                if ((s_rec_ok % 10U) == 0U)
                {
                    char msg[80];
                    (void)snprintf(msg, sizeof(msg),
                                   "# rec=%lu period=%lu ms drop=%lu\r\n",
                                   (unsigned long)s_rec_ok,
                                   (unsigned long)s_period_ms,
                                   (unsigned long)s_rec_drop);
                    tx_text(msg);
                }
            }

            s_ready = (uint8_t)(s_ready & (uint8_t)~(1U << i));
        }
    }

    return done;
}
