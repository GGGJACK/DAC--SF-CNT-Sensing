#ifndef LP20_FILTFILT_H
#define LP20_FILTFILT_H

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Fixed design: butter(4, 20.0, fs=2000.0), followed by filtfilt.
 * These constants describe the embedded coefficients. Changing the macros
 * alone does NOT redesign the filter.
 */
#define LP20_FS_HZ       2000U
#define LP20_FC_HZ       20U
#define LP20_ORDER       4U
#define LP20_PADLEN      15U

/* Define consistently for ALL translation units. Default: STM32F4 float.
 * Double is optional for PC/reference comparisons; F4 executes double in SW.
 */
#ifndef LP20_USE_DOUBLE
#define LP20_USE_DOUBLE 0
#endif

#if LP20_USE_DOUBLE
typedef double lp20_real_t;
#else
typedef float lp20_real_t;
#endif

typedef enum {
    LP20_OK = 0,
    LP20_BAD_ARGUMENT = -1,
    LP20_TOO_SHORT = -2,
    LP20_WORK_TOO_SMALL = -3,
    LP20_NONFINITE_INPUT = -4,
    LP20_NUMERIC_ERROR = -5
} lp20_status_t;

/* Whole-record, forward/backward SOS filtering with odd padding (15/side).
 *
 * input/output: n samples from ONE uniformly sampled channel at 2000 Hz.
 * n: must be > 15. Short records may have substantial endpoint artifacts.
 * work: at least n + 30 elements; MUST NOT overlap input or output.
 * input == output is supported. No heap allocation or persistent state.
 * Buffers must remain owned by this call; DMA must not write them meanwhile.
 * On failure, output is not written (work may be modified).
 *
 * Calling separately on successive blocks does not reproduce filtfilt of
 * the complete continuous record: each block has its own boundary effects.
 */
lp20_status_t LP20_FiltFilt(const lp20_real_t *input,
                          lp20_real_t *output,
                          size_t n,
                          lp20_real_t *work,
                          size_t work_count);

#ifdef __cplusplus
}
#endif
#endif
