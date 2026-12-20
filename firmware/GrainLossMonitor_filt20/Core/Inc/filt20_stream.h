#ifndef FILT20_STREAM_H
#define FILT20_STREAM_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* 20 Hz 四阶巴特沃斯前后向（零相位）滤波 + VOFA+ 输出
 *
 * 数据链：AD7606 8 通道 @40 kHz（TIM4 ARR=24, PSC=83）
 *        -> 20 点滑动平均抽取 -> 2 kHz
 *        -> 2000 点（= 1 s）成段 -> LP20_FiltFilt（正向后反向，奇对称端点）
 *        -> USB CDC 以 FireWater 格式 "<v>:raw_mV,filt_mV\r\n" 输出
 *
 * 三种模式：
 *   0x0B  20 Hz 零相位（上下文 256 点，延迟 1.128 s）      -> <v>:raw,filt20
 *   0x0C  20 Hz 因果单程（逐点，延迟约 21 ms）              -> <v>:filt20
 *   0x0D  20 Hz 零相位 + 1.2 Hz 零相位 FIR（上下文 1200 点，延迟 1.6 s）
 *          "压平"模式：静息被压成近平线，惯性力摆动仍保留   -> <v>:raw,flat
 *
 * 抽取用 20 点滑动平均而不是直接抽点：其频响零点正好落在 2 kHz 的整数倍，
 * 也就是抽取后折叠到 0 Hz 附近的那些频点，能压掉混叠。20 Hz 处衰减小到可忽略。
 */

#define FILT20_MODE        0x0BU   /* 20 Hz 零相位（1.128 s 延迟） */
#define FILT20_MODE_CAUSAL 0x0CU   /* 20 Hz 因果单程（~21 ms 延迟，逐点输出） */
#define FILT20_MODE_FLAT   0x0DU   /* 20 Hz 零相位 + 1.2 Hz 零相位 FIR（1.6 s 延迟） */
#define FILT20_N           2000U   /* 每段点数（2 kHz × 1 s） */
#define FILT20_DECIM       20U     /* 40 kHz / 20 = 2 kHz */
#define FILT20_SRC_HZ      40000U  /* TIM4 触发频率 */
#define FILT20_FS_HZ       2000U   /* 滤波设计采样率，必须与核心一致 */

/* 在 AD7606 采样完成回调（40 kHz）里调用，参数为该通道的电压值。
 * 仅当 xMacInfo.mode_index 为 0x0B / 0x0C / 0x0D 时累计，其余模式直接返回。 */
void FILT20_Push(float mv);

/* 主循环调用：若有凑满的段，做滤波并把整段发给 USB CDC。
 * 返回本次处理的段数（0 或 1）。 */
uint32_t FILT20_ProcessPending(void);

/* 当前选用的通道（0..7），取 xMacInfo.select_m1ch 并做范围钳位。 */
uint8_t FILT20_Channel(void);

#ifdef __cplusplus
}
#endif
#endif /* FILT20_STREAM_H */
