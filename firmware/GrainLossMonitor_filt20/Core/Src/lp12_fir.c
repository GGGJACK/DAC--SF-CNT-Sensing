#include "lp12_fir.h"

/* 1.2 Hz 零相位低通（线性相位对称 FIR，真零相位）。
 *
 * 设计：在 200 Hz 抽取域上 firwin(241, 1.2, window=('kaiser', 8.0), fs=200)
 *   - 241 抽头（±120 点 @ 200 Hz = ±600 ms），严格对称 → 群延迟 0，零相位；
 *   - 与在 2 kHz 上直接做 2401 抽头 firwin(2401, 1.2, ('kaiser',8), fs=2000)
 *     是同一个连续时间滤波器（系数仅差抽取因子 10 的幅度归一化）；
 *   - 幅频（dB）：0.5 Hz −0.85，0.8 Hz −2.2，1.2 Hz −5.1，2 Hz −16，3 Hz −48，
 *     5.3 Hz −85；通带（0–0.5 Hz）纹波 < 0.8 dB。
 * 为什么抽取：2 kHz 直接卷积要 2401 抽头 ×2000 点/秒 ≈ 4.8M MAC/s，且系数表
 *   4.8 KB 放不下 MDK-Lite 的 32 KB Flash 限制；LP20 输出已被限带到 20 Hz，
 *   10 倍抽取到 200 Hz 不会混叠，241 抽头 ×201 点/秒 ≈ 48k MAC/s，系数表 242 B。
 *   抽取后滤波、再线性插值回 2 kHz（误差 < 0.1 mV）。
 * 系数表：c[k] = round(h[120+k] * 2^20)，k = 0..120（c[0] 为中心抽头），
 *   int16 存储，最大 13980 < 32767；量化误差对输出 < 1e-5 V。
 *   SCALE = 2^-20 = 1/1048576。
 */
static const int16_t s_c[LP12_FIR_HALF_DEC + 1U] = {
    13980, 13973, 13952, 13918, 13869, 13807, 13732, 13643, 13542, 13427, 13300, 13162,
    13011, 12849, 12676, 12492, 12298, 12095, 11882, 11661, 11432, 11195, 10952, 10702,
    10446, 10185, 9919, 9649, 9376, 9100, 8822, 8542, 8261, 7979, 7697, 7416,
    7136, 6858, 6582, 6308, 6037, 5770, 5506, 5247, 4993, 4743, 4499, 4260,
    4027, 3801, 3581, 3367, 3160, 2960, 2766, 2580, 2401, 2229, 2065, 1907,
    1757, 1614, 1478, 1349, 1227, 1112, 1003, 901, 806, 717, 633, 556,
    484, 418, 357, 301, 249, 203, 161, 122, 88, 58, 31, 7,
    -13, -31, -46, -59, -70, -78, -85, -90, -93, -95, -96, -96,
    -95, -93, -90, -87, -83, -79, -75, -70, -66, -61, -56, -52,
    -47, -43, -38, -34, -30, -26, -23, -20, -17, -14, -11, -9,
    -7,
};

#define LP12_COEF_SCALE (1.0f / 1048576.0f)

static float s_yd[LP12_NDEC_IN];    /* 抽取后的 20 Hz 滤波信号：442 点 = 4.42 s */
static float s_o[LP12_NQ_OUT];      /* 抽取域 FIR 输出：201 点（t = 0..2.0 s, 步长 10 ms） */

void LP12_FirFlat2000(const float *y20_span, float *y_out)
{
    const uint16_t p0 = (uint16_t)(LP12_CTX_SAMPLES / LP12_DECIM);  /* 121 */
    uint16_t p;
    uint16_t q;

    /* 1) 10 倍抽取：y20_span[0], [10], ... [4410] -> s_yd[0..441] */
    for (p = 0U; p < LP12_NDEC_IN; ++p)
    {
        s_yd[p] = y20_span[(uint32_t)p * LP12_DECIM];
    }

    /* 2) 对称 FIR，零相位：输出 q 对应抽取域位置 p0+q = 121+q（块内位置 10q） */
    for (q = 0U; q < LP12_NQ_OUT; ++q)
    {
        const float *pc = &s_yd[p0 + q];
        const float *pl = pc - 1;
        const float *pr = pc + 1;
        float acc_l = 0.0f;
        float acc_r = 0.0f;
        uint16_t m;

        for (m = 1U; m <= LP12_FIR_HALF_DEC; ++m)
        {
            const float hk = (float)s_c[m] * LP12_COEF_SCALE;

            acc_l += hk * (*pl);
            acc_r += hk * (*pr);
            --pl;
            ++pr;
        }
        s_o[q] = ((float)s_c[0] * LP12_COEF_SCALE) * (*pc) + (acc_l + acc_r);
    }

    /* 3) 线性插值回 2 kHz：y_out[10q + r] = o[q] + (o[q+1]-o[q]) · r/10 */
    for (q = 0U; q < (LP12_NQ_OUT - 1U); ++q)
    {
        const float a = s_o[q];
        const float d = s_o[q + 1U] - a;
        float *po = &y_out[(uint32_t)q * LP12_DECIM];
        uint16_t r;

        po[0] = a;
        for (r = 1U; r < LP12_DECIM; ++r)
        {
            po[r] = a + d * ((float)r * 0.1f);
        }
    }
}
