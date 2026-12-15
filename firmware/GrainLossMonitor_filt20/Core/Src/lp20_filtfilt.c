#include "lp20_filtfilt.h"

#include <math.h>
#include <stdint.h>

#define R(x) ((lp20_real_t)(x))

/* Two biquads: {b0, b1, b2, a1, a2}, a0 = 1.
 * The Butterworth poles are unchanged; numerator gain is distributed so
 * each stage has unit DC gain in the double-precision design.
 * Feedback uses MINUS a1/a2, matching SciPy's SOS convention.
 * If porting to CMSIS arm_biquad_cascade_df2T_f32, negate a1 and a2.
 */
static const lp20_real_t sos[2][5] = {
    {R(0.00093253841562945794), R(0.0018650768312589159),
     R(0.00093253841562945794), R(-1.8866095826215064),
     R(0.89033973628402419)},
    {R(0.00096348432551229823), R(0.0019269686510245965),
     R(0.00096348432551229823), R(-1.9492159580258417),
     R(0.95306989532789088)}
};

/* sosfilt_zi: steady-state delays for a unit input to the whole cascade.
 * Float table accounts for coefficient quantization, including stage gain.
 */
#if LP20_USE_DOUBLE
static const lp20_real_t zi[2][2] = {
    {R(0.9990674615843810), R(-0.8894071978684039)},
    {R(0.9990365156744925), R(-0.9521064110023831)}
};
#else
static const lp20_real_t zi[2][2] = {
    {R(0.9990609701005795), R(-0.8894014141284691)},
    {R(0.9990507526231396), R(-0.9521199504774390)}
};
#endif

static void prime(lp20_real_t state[2][2], lp20_real_t first)
{
    size_t stage;
    for (stage = 0U; stage < 2U; ++stage) {
        state[stage][0] = zi[stage][0] * first;
        state[stage][1] = zi[stage][1] * first;
    }
}

static lp20_real_t step(lp20_real_t state[2][2], lp20_real_t x)
{
    size_t stage;
    for (stage = 0U; stage < 2U; ++stage) {
        const lp20_real_t *c = sos[stage];
        const lp20_real_t y = c[0] * x + state[stage][0];
        state[stage][0] = c[1] * x - c[3] * y + state[stage][1];
        state[stage][1] = c[2] * x - c[4] * y;
        x = y;
    }
    return x;
}

lp20_status_t LP20_FiltFilt(const lp20_real_t *input,
                          lp20_real_t *output,
                          size_t n,
                          lp20_real_t *work,
                          size_t work_count)
{
    const size_t edge = LP20_PADLEN;
    lp20_real_t state[2][2];
    size_t i;
    size_t extended;

    if (input == NULL || output == NULL || work == NULL) {
        return LP20_BAD_ARGUMENT;
    }
    if (n <= edge) {
        return LP20_TOO_SHORT;
    }
    if (n > SIZE_MAX / sizeof(lp20_real_t) - 2U * edge) {
        return LP20_BAD_ARGUMENT;
    }
    extended = n + 2U * edge;
    if (work_count < extended) {
        return LP20_WORK_TOO_SMALL;
    }
    for (i = 0U; i < n; ++i) {
        if (!isfinite(input[i])) {
            return LP20_NONFINITE_INPUT;
        }
    }

    /* SciPy odd_ext(x, 15): mirror about each endpoint, excluding itself. */
    for (i = 0U; i < edge; ++i) {
        work[i] = R(2.0) * input[0] - input[edge - i];
    }
    for (i = 0U; i < n; ++i) {
        work[edge + i] = input[i];
    }
    for (i = 0U; i < edge; ++i) {
        work[edge + n + i] = R(2.0) * input[n - 1U] - input[n - 2U - i];
    }
    for (i = 0U; i < extended; ++i) {
        if (!isfinite(work[i])) {
            return LP20_NUMERIC_ERROR;
        }
    }

    /* Forward pass, initialized from the first padded sample. */
    prime(state, work[0]);
    for (i = 0U; i < extended; ++i) {
        work[i] = step(state, work[i]);
        if (!isfinite(work[i])) {
            return LP20_NUMERIC_ERROR;
        }
    }

    /* Backward pass, freshly initialized from the forward output endpoint.
     * Walking indices backward avoids allocating a reversed copy.
     */
    prime(state, work[extended - 1U]);
    for (i = extended; i > 0U; --i) {
        work[i - 1U] = step(state, work[i - 1U]);
        if (!isfinite(work[i - 1U])) {
            return LP20_NUMERIC_ERROR;
        }
    }

    /* Remove the extension. The output has the same length as the input. */
    for (i = 0U; i < n; ++i) {
        output[i] = work[edge + i];
    }
    return LP20_OK;
}
