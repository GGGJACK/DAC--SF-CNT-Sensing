#ifndef LP12_FIR_H
#define LP12_FIR_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* 1.2 Hz 零相位低通：线性相位对称 FIR（抽取域 241 抽头，±600 ms）
 *
 * 设计：scipy.signal.firwin(241, 1.2, window=('kaiser', 8.0), fs=200)
 *   - 在 200 Hz 抽取域上 241 抽头（±120 点 = ±600 ms），严格对称 → 真零相位，
 *     等价于 2 kHz 上 2401 抽头的同一连续时间滤波器；
 *   - 幅频（dB）：0.5 Hz −0.85，0.8 Hz −2.2，1.2 Hz −5.1，2 Hz −16，3 Hz −48，
 *     5.3 Hz −85；
 *   - 记忆有限：输出只依赖 ±120 个抽取点（±600 ms @ 2 kHz = ±1200 点）。
 *     所以分块处理时上下文取 1210 点（=121 个抽取点，多留 1 点对齐），
 *     与"对连续信号直接做同样的零相位滤波"完全一致（离线仿真 max < 1e-5 V，
 *     无段缝）。
 *
 * 为什么不用 4 阶 Butterworth IIR + filtfilt：
 *   1.2 Hz 极点时间常数 τ≈143 ms；分块前后向滤波在段边界的瞬态要 ~1 s 以上
 *   的真实上下文才能衰减到 mV 级。128 ms（256 点）上下文时二阶段段缝残留
 *   0.03~0.1 V（与静息信号本身同量级），不可用；上下文加到 1536 点仍有
 *   13~19 mV，延迟 1.96 s 且缓冲区近 100 KB。对称 FIR 以有限记忆实现同样的
 *   零相位 1.2 Hz 低通，零段缝。
 * 为什么在 200 Hz 抽取域做：LP20 输出已限带 20 Hz，10 倍抽取（200 Hz）不混叠；
 *   FIR 计算量从 4.8M MAC/s 降到 48k MAC/s，系数表从 4.8 KB 降到 242 B
 *   （int16），装得进 MDK-Lite 的 32 KB Flash 上限。插值回 2 kHz 用线性插值，
 *   离线验证误差 < 0.1 mV，统计与 2 kHz 直接卷积一致。
 */
#define LP12_FIR_HALF_DEC  120U     /* 抽取域单边抽头数（±600 ms） */
#define LP12_FIR_TAPS_DEC  (2U * LP12_FIR_HALF_DEC + 1U)   /* 241 */
#define LP12_DECIM         10U      /* 2000 Hz -> 200 Hz */
#define LP12_CTX_SAMPLES   1210U    /* 2 kHz 样本；=121×10，块首正好落在抽取网格上 */
#define LP12_SPAN_SAMPLES  (2000U + 2U * LP12_CTX_SAMPLES) /* 4420 */
#define LP12_NDEC_IN       442U     /* 抽取后输入点数：y20[0],[10],...,[4410] */
#define LP12_NQ_OUT        201U     /* 抽取域输出点数：块内 t = 0,10,...,2000 ms */

/* 输入 y20_span：LP20 零相位滤波后的 4420 点 span，
 *   [上一段末尾 1210 点 | 本段 2000 点 | 下一段头部 1210 点]
 * 输出 y_out：本段 2000 点的 1.2 Hz 零相位滤波结果（float，V）。
 * y_out 不得与 y20_span 重叠。 */
void LP12_FirFlat2000(const float *y20_span, float *y_out);

#ifdef __cplusplus
}
#endif
#endif /* LP12_FIR_H */
