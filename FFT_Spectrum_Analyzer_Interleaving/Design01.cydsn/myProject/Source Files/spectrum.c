#include "spectrum.h"
#include <math.h>
#include <stdint.h>

/*
 * The FFT is the most time critical code of the program: it is compiled with
 * -O2 whatever optimisation level the project has (a Debug build is not
 * optimised at all and runs several times slower). -O2 gave the higher update
 * rate than -O3 on this board (-O3 makes the code bigger, which does not pay off
 * with the flash cache). To try another level change the text in quotes to
 * "O3" or "Os" and compare fft_time_us_avg; delete the line to follow the
 * project's setting. Needs GCC; other compilers ignore the line.
 */
#pragma GCC optimize ("O2")

#define PI_F 3.14159265358979323846f
#define PI_D 3.14159265358979323846
#define Q15  32768L

typedef struct
{
    int16_t re;
    int16_t im;
} ComplexQ15;

/* Static tables: no trigonometry is performed in the FFT loop. */
static const int16_t hann_q15[128] = {
    0, 20, 80, 180, 320, 499, 717, 973,
    1267, 1597, 1965, 2367, 2803, 3273, 3775, 4308,
    4870, 5461, 6078, 6721, 7387, 8075, 8784, 9511,
    10254, 11013, 11785, 12569, 13361, 14161, 14967, 15776,
    16586, 17396, 18203, 19006, 19803, 20591, 21369, 22135,
    22886, 23622, 24340, 25039, 25716, 26371, 27001, 27605,
    28181, 28729, 29247, 29733, 30186, 30606, 30990, 31340,
    31652, 31927, 32164, 32363, 32522, 32642, 32722, 32762,
    32762, 32722, 32642, 32522, 32363, 32164, 31927, 31652,
    31340, 30990, 30606, 30186, 29733, 29247, 28729, 28181,
    27605, 27001, 26371, 25716, 25039, 24340, 23622, 22886,
    22135, 21369, 20591, 19803, 19006, 18203, 17396, 16586,
    15776, 14967, 14161, 13361, 12569, 11785, 11013, 10254,
    9511, 8784, 8075, 7387, 6721, 6078, 5461, 4870,
    4308, 3775, 3273, 2803, 2367, 1965, 1597, 1267,
    973, 717, 499, 320, 180, 80, 20, 0
};

/*
 * Additional windows (symmetric, N-1 denominator, same convention as Hann).
 * Hamming, Blackman and Flat Top are normalised to a peak of 32767.
 */
static const int16_t hamming_q15[128] = {
    2622, 2640, 2695, 2787, 2916, 3081, 3281, 3517,
    3787, 4092, 4429, 4800, 5201, 5634, 6096, 6586,
    7103, 7647, 8215, 8806, 9419, 10052, 10704, 11373,
    12057, 12755, 13466, 14187, 14916, 15652, 16393, 17137,
    17883, 18628, 19371, 20110, 20843, 21568, 22284, 22989,
    23680, 24357, 25018, 25661, 26284, 26886, 27466, 28022,
    28552, 29056, 29532, 29980, 30397, 30783, 31137, 31458,
    31746, 31999, 32217, 32400, 32546, 32656, 32730, 32767,
    32767, 32730, 32656, 32546, 32400, 32217, 31999, 31746,
    31458, 31137, 30783, 30397, 29980, 29532, 29056, 28552,
    28022, 27466, 26886, 26284, 25661, 25018, 24357, 23680,
    22989, 22284, 21568, 20843, 20110, 19371, 18628, 17883,
    17137, 16393, 15652, 14916, 14187, 13466, 12755, 12057,
    11373, 10704, 10052, 9419, 8806, 8215, 7647, 7103,
    6586, 6096, 5634, 5201, 4800, 4429, 4092, 3787,
    3517, 3281, 3081, 2916, 2787, 2695, 2640, 2622
};

static const int16_t blackman_q15[128] = {
    0, 7, 29, 65, 117, 184, 268, 369,
    487, 625, 783, 962, 1163, 1388, 1638, 1914,
    2217, 2549, 2911, 3303, 3726, 4182, 4670, 5192,
    5747, 6336, 6957, 7612, 8299, 9017, 9766, 10543,
    11347, 12176, 13029, 13902, 14792, 15698, 16616, 17543,
    18474, 19408, 20339, 21264, 22180, 23082, 23966, 24828,
    25664, 26470, 27242, 27978, 28672, 29321, 29923, 30473,
    30971, 31411, 31793, 32115, 32374, 32570, 32701, 32767,
    32767, 32701, 32570, 32374, 32115, 31793, 31411, 30971,
    30473, 29923, 29321, 28672, 27978, 27242, 26470, 25664,
    24828, 23966, 23082, 22180, 21264, 20339, 19408, 18474,
    17543, 16616, 15698, 14792, 13902, 13029, 12176, 11347,
    10543, 9766, 9017, 8299, 7612, 6957, 6336, 5747,
    5192, 4670, 4182, 3726, 3303, 2911, 2549, 2217,
    1914, 1638, 1388, 1163, 962, 783, 625, 487,
    369, 268, 184, 117, 65, 29, 7, 0
};

static const int16_t flattop_q15[128] = {
    -14, -16, -22, -33, -49, -70, -98, -133,
    -176, -228, -289, -362, -446, -541, -649, -768,
    -898, -1038, -1186, -1341, -1498, -1655, -1808, -1951,
    -2078, -2185, -2264, -2308, -2308, -2258, -2150, -1975,
    -1725, -1394, -973, -458, 156, 875, 1700, 2633,
    3673, 4817, 6063, 7403, 8831, 10335, 11906, 13529,
    15190, 16872, 18559, 20233, 21873, 23462, 24981, 26410,
    27733, 28931, 29989, 30894, 31633, 32196, 32576, 32767,
    32767, 32576, 32196, 31633, 30894, 29989, 28931, 27733,
    26410, 24981, 23462, 21873, 20233, 18559, 16872, 15190,
    13529, 11906, 10335, 8831, 7403, 6063, 4817, 3673,
    2633, 1700, 875, 156, -458, -973, -1394, -1725,
    -1975, -2150, -2258, -2308, -2308, -2264, -2185, -2078,
    -1951, -1808, -1655, -1498, -1341, -1186, -1038, -898,
    -768, -649, -541, -446, -362, -289, -228, -176,
    -133, -98, -70, -49, -33, -22, -16, -14
};

/*
 * Per-window amplitude correction, Q15 (32768 = x1.0).
 * interior = 2*128/sum(window), edge (DC/Nyquist) = 128/sum(window).
 * Hann keeps its original constants (132000 / 66000) unchanged.
 */
/* Sum of each window table (Q15), used for the window-weighted DC estimate. */
#define WSUM_HANN      2080704L
#define WSUM_HAMMING   2250104L
#define WSUM_BLACKMAN  1748230L
#define WSUM_FLATTOP   897750L

#define SCALE_RECT_INT      65536UL
#define SCALE_RECT_EDGE     32768UL
#define SCALE_HANN_INT      132000UL
#define SCALE_HANN_EDGE     66000UL
#define SCALE_HAMMING_INT   122162UL
#define SCALE_HAMMING_EDGE  61081UL
#define SCALE_BLACKMAN_INT  157232UL
#define SCALE_BLACKMAN_EDGE 78616UL
#define SCALE_FLATTOP_INT   306185UL
#define SCALE_FLATTOP_EDGE  153093UL

static const int16_t twiddle_re[64] = {
    32767, 32728, 32609, 32412, 32137, 31785, 31356, 30852,
    30273, 29621, 28898, 28105, 27245, 26319, 25329, 24279,
    23170, 22005, 20787, 19519, 18204, 16846, 15446, 14010,
    12539, 11039, 9512, 7962, 6393, 4808, 3212, 1608,
    0, -1608, -3212, -4808, -6393, -7962, -9512, -11039,
    -12539, -14010, -15446, -16846, -18204, -19519, -20787, -22005,
    -23170, -24279, -25329, -26319, -27245, -28105, -28898, -29621,
    -30273, -30852, -31356, -31785, -32137, -32412, -32609, -32728
};

static const int16_t twiddle_im[64] = {
    0, -1608, -3212, -4808, -6393, -7962, -9512, -11039,
    -12539, -14010, -15446, -16846, -18204, -19519, -20787, -22005,
    -23170, -24279, -25329, -26319, -27245, -28105, -28898, -29621,
    -30273, -30852, -31356, -31785, -32137, -32412, -32609, -32728,
    -32767, -32728, -32609, -32412, -32137, -31785, -31356, -30852,
    -30273, -29621, -28898, -28105, -27245, -26319, -25329, -24279,
    -23170, -22005, -20787, -19519, -18204, -16846, -15446, -14010,
    -12539, -11039, -9512, -7962, -6393, -4808, -3212, -1608
};

/* Work buffer of the 64-point complex FFT (the 128 real samples are packed
 * in pairs, so half the RAM and half the butterflies of a 128-point FFT). */
#define HALF_N 64u
static ComplexQ15 fft_data[HALF_N];

/* Q15 scale constants (>>15) plus the extra 8x from the 1/16 FFT gain. */
#define FFT_OUT_SHIFT 18u

/* Active window. Default = Hann, identical to the original behaviour.
 * window_table == 0 means rectangular (no multiplication). */
static const int16_t *window_table = 0;            /* default: rectangular */
static uint32_t window_scale_int  = SCALE_RECT_INT;
static uint32_t window_scale_edge = SCALE_RECT_EDGE;
static int32_t  window_sum        = 0;             /* 0 = rectangular */

/*
 * Configurable low-pass filter
 * ----------------------------
 * The -3 dB point is EXACTLY the cut-off frequency requested, for every
 * slope (bilinear transform with frequency pre-warping).
 *
 *   20,40,60,80,100 dB/decade : Butterworth of order 1..5, built as a cascade
 *                               of biquads (+ one first-order section for odd
 *                               orders).
 *   10 dB/decade              : half-order response. It is approximated by
 *                               three first-order pole/zero sections whose
 *                               normalised (fc = 1) poles/zeros below were
 *                               fitted to 1/sqrt(1+f/fc): within about 1.2 dB
 *                               of it from 0.03*fc to 300*fc, exactly -3.01 dB
 *                               at fc. Beyond that the response flattens at
 *                               about -25 dB.
 *
 * Coefficients are Q29, section states are 64-bit, and the signal passed
 * between sections keeps 14 fractional bits. Every section has unity gain at
 * DC (forced exactly after rounding).
 *
 * The same prototype constants are used by the PC application to draw the
 * filter response (LPF_HALF_POLES / LPF_HALF_ZEROS in the Python file).
 */
#define LPF_COEF_SHIFT     29
#define LPF_Y_FRAC         14
#define LPF_MAX_SECTIONS   3

typedef struct
{
    int32_t b0, b1, b2, a1, a2;
    int64_t s1, s2;
} LpfSection;

static const double lpf_half_pole[3] = { 0.85263188, 8.05812116, 76.15633191 };
static const double lpf_half_zero[3] = { 2.21673837, 20.95012714, 197.99712675 };

static uint8_t lpf_enabled = 0u;
static uint8_t lpf_nsec = 0u;
static LpfSection lpf_sec[LPF_MAX_SECTIONS];
static int32_t lpf_work[FFT_SIZE];


/* ---------------------------------------------------------
 * Low-pass filter design
 * --------------------------------------------------------- */

static int32_t QCoef(double v)
{
    double q = floor(v * (double)(1L << LPF_COEF_SHIFT) + 0.5);

    if (q > 2147483647.0)  q = 2147483647.0;
    if (q < -2147483648.0) q = -2147483648.0;

    return (int32_t)q;
}


/* H(z) = (b0 + b1 z^-1 + b2 z^-2) / (1 + a1 z^-1 + a2 z^-2), unity at DC. */
static void SetSection(uint8_t i, double b0, double b2, double a1, double a2)
{
    LpfSection *s = &lpf_sec[i];
    int64_t b1;

    s->b0 = QCoef(b0);
    s->b2 = QCoef(b2);
    s->a1 = QCoef(a1);
    s->a2 = QCoef(a2);

    /* Force exactly unity gain at DC after rounding: b0+b1+b2 = 1+a1+a2. */
    b1 = (int64_t)(1L << LPF_COEF_SHIFT) + s->a1 + s->a2 - s->b0 - s->b2;
    s->b1 = (int32_t)b1;

    s->s1 = 0;
    s->s2 = 0;
}


void LPF_Set(
    uint8_t enabled,
    uint32_t cutoff_hz,
    uint32_t sampling_hz,
    uint16_t slope_db_dec
)
{
    double k, d, q, ap, az, kk;
    uint8_t n, i, ns;

    if ((enabled == 0u) || (sampling_hz == 0u) ||
        (cutoff_hz == 0u) ||
        ((uint32_t)cutoff_hz * 2u >= sampling_hz))
    {
        lpf_enabled = 0u;
        lpf_nsec = 0u;
        return;
    }

    /* Pre-warped analogue corner: gives -3 dB exactly at cutoff_hz. */
    k = tan(PI_D * (double)cutoff_hz / (double)sampling_hz);
    ns = 0u;

    if (slope_db_dec == 10u)
    {
        /* Half order: three first-order lag sections (pole/zero pairs). */
        for (i = 0u; i < 3u; ++i)
        {
            ap = 1.0 / (lpf_half_pole[i] * k);
            az = 1.0 / (lpf_half_zero[i] * k);
            d = 1.0 + ap;

            SetSection(ns++, (1.0 + az) / d, 0.0, (1.0 - ap) / d, 0.0);
        }
    }
    else
    {
        switch (slope_db_dec)
        {
        case 20u:  n = 1u; break;
        case 60u:  n = 3u; break;
        case 80u:  n = 4u; break;
        case 100u: n = 5u; break;
        case 40u:
        default:   n = 2u; break;
        }

        kk = k * k;

        /* Butterworth pole pairs: Q = 1 / (2 sin((2i+1) pi / (2n))). */
        for (i = 0u; i < (uint8_t)(n / 2u); ++i)
        {
            q = 1.0 / (2.0 * sin(PI_D * (double)(2u * i + 1u) /
                                 (2.0 * (double)n)));
            d = 1.0 + (k / q) + kk;

            SetSection(ns++, kk / d, kk / d,
                       2.0 * (kk - 1.0) / d,
                       (1.0 - (k / q) + kk) / d);
        }

        /* Odd order: one real pole. */
        if ((n & 1u) != 0u)
        {
            SetSection(ns++, k / (1.0 + k), 0.0,
                       (k - 1.0) / (1.0 + k), 0.0);
        }
    }

    lpf_nsec = ns;
    lpf_enabled = 1u;
}


void LPF_ProcessBlock(
    const int16_t *input,
    int16_t *output,
    uint16_t length
)
{
    uint16_t i;
    uint8_t s;
    int32_t x, yh, y;
    int64_t acc, rem;
    LpfSection *sec;

    if ((lpf_enabled == 0u) || (lpf_nsec == 0u))
    {
        if (input != output)
        {
            for (i = 0u; i < length; ++i)
                output[i] = input[i];
        }

        return;
    }

    if (length > FFT_SIZE)
        length = FFT_SIZE;

    for (i = 0u; i < length; ++i)
        lpf_work[i] = (int32_t)input[i] * (1L << LPF_Y_FRAC);

    /*
     * Each section: signals have 14 fractional bits, coefficients Q29.
     * The part of the accumulator that is lost when forming the 14-bit
     * output ("rem") is fed back as well, so the recursion works at full
     * precision. Without it, rounding inside the feedback loop causes DC
     * errors for very low cut-off frequencies.
     */
    for (s = 0u; s < lpf_nsec; ++s)
    {
        sec = &lpf_sec[s];

        for (i = 0u; i < length; ++i)
        {
            x = lpf_work[i];

            acc = ((int64_t)sec->b0 * (int64_t)x) + sec->s1;
            yh  = (int32_t)(acc >> LPF_COEF_SHIFT);              /* floor   */
            rem = acc - ((int64_t)yh << LPF_COEF_SHIFT);         /* 0..2^29 */

            sec->s1 = ((int64_t)sec->b1 * (int64_t)x) -
                      ((int64_t)sec->a1 * (int64_t)yh) -
                      (((int64_t)sec->a1 * rem) >> LPF_COEF_SHIFT) +
                      sec->s2;

            sec->s2 = ((int64_t)sec->b2 * (int64_t)x) -
                      ((int64_t)sec->a2 * (int64_t)yh) -
                      (((int64_t)sec->a2 * rem) >> LPF_COEF_SHIFT);

            /* Rounded output for the next section. */
            lpf_work[i] = yh + (int32_t)((rem >> (LPF_COEF_SHIFT - 1)) & 1);
        }
    }

    for (i = 0u; i < length; ++i)
    {
        y = (lpf_work[i] + (1L << (LPF_Y_FRAC - 1))) >> LPF_Y_FRAC;

        if (y > 32767L) y = 32767L;
        if (y < -32768L) y = -32768L;

        output[i] = (int16_t)y;
    }
}


/* ---------------------------------------------------------
 * Window selection (called from the main loop, same context as
 * FFT_Process, so no locking is required)
 * --------------------------------------------------------- */

static uint8_t dc_report = 0u;
static int32_t dc_offset_code = 0;

void FFT_SetDcReport(int32_t offset_code, uint8_t enable)
{
    dc_offset_code = offset_code;
    dc_report = (enable != 0u) ? 1u : 0u;
}

static uint8_t raw_input = 0u;
static uint8_t dc_remove = 0u;      /* DC mode 4: remove the mean, bin 0 not rewritten */

void FFT_SetDcRemove(uint8_t enable)
{
    dc_remove = (enable != 0u) ? 1u : 0u;
}

void FFT_SetRawInput(uint8_t enable)
{
    raw_input = (enable != 0u) ? 1u : 0u;
}


void FFT_SetWindow(uint8_t id)
{
    switch (id)
    {
    case WINDOW_RECT:
        window_table = 0;
        window_sum = 0;
        window_scale_int = SCALE_RECT_INT;
        window_scale_edge = SCALE_RECT_EDGE;
        break;
    case WINDOW_HANN:
        window_table = hann_q15;
        window_sum = WSUM_HANN;
        window_scale_int = SCALE_HANN_INT;
        window_scale_edge = SCALE_HANN_EDGE;
        break;
    case WINDOW_HAMMING:
        window_table = hamming_q15;
        window_sum = WSUM_HAMMING;
        window_scale_int = SCALE_HAMMING_INT;
        window_scale_edge = SCALE_HAMMING_EDGE;
        break;
    case WINDOW_BLACKMAN:
        window_table = blackman_q15;
        window_sum = WSUM_BLACKMAN;
        window_scale_int = SCALE_BLACKMAN_INT;
        window_scale_edge = SCALE_BLACKMAN_EDGE;
        break;
    case WINDOW_FLATTOP:
        window_table = flattop_q15;
        window_sum = WSUM_FLATTOP;
        window_scale_int = SCALE_FLATTOP_INT;
        window_scale_edge = SCALE_FLATTOP_EDGE;
        break;
    default:
        break;  /* Unknown id: keep the current window. */
    }
}


/* ---------------------------------------------------------
 * FFT utility functions
 * --------------------------------------------------------- */

/* Bit reversal for the first two FFT stages. The 64-point FFT starts from the
 * samples in bit-reversed order; four neighbouring positions 4g .. 4g+3 hold
 * z[r], z[r+32], z[r+16], z[r+48] with r = bitrev4(g). */
static const uint8_t rev4[16] = {
     0,  8,  4, 12,  2, 10,  6, 14,  1,  9,  5, 13,  3, 11,  7, 15
};


/*
 * Integer square root: floor(sqrt(x)), exact, no floating point.
 *
 * x is shifted left by an even number of bits so that it lies in
 * [2^30, 2^32); a 192-entry table indexed by its top byte gives a starting
 * value within 0.4 % of the root, and ONE Newton step plus a one-step
 * correction then give the exact result (the older version needed about
 * four divisions). isqrt_tab[i] = round(sqrt((i + 64) * 2^24 + 2^23)).
 */
static const uint16_t isqrt_tab[192] = {
    32896, 33150, 33402, 33652, 33900, 34147, 34392, 34635,
    34876, 35116, 35354, 35590, 35825, 36059, 36291, 36521,
    36750, 36978, 37204, 37429, 37652, 37874, 38095, 38315,
    38533, 38750, 38966, 39181, 39394, 39606, 39818, 40028,
    40237, 40445, 40652, 40857, 41062, 41266, 41469, 41671,
    41871, 42071, 42270, 42468, 42665, 42861, 43057, 43251,
    43445, 43637, 43829, 44020, 44210, 44400, 44588, 44776,
    44963, 45149, 45334, 45519, 45703, 45886, 46069, 46250,
    46431, 46612, 46791, 46970, 47149, 47326, 47503, 47679,
    47855, 48030, 48204, 48378, 48551, 48723, 48895, 49067,
    49237, 49407, 49577, 49746, 49914, 50082, 50249, 50416,
    50582, 50747, 50912, 51077, 51241, 51404, 51567, 51730,
    51892, 52053, 52214, 52374, 52534, 52694, 52853, 53011,
    53169, 53327, 53484, 53640, 53797, 53952, 54108, 54262,
    54417, 54571, 54724, 54877, 55030, 55182, 55334, 55485,
    55636, 55787, 55937, 56087, 56236, 56385, 56534, 56682,
    56830, 56977, 57124, 57271, 57417, 57563, 57709, 57854,
    57999, 58143, 58287, 58431, 58574, 58717, 58860, 59002,
    59144, 59286, 59427, 59568, 59709, 59849, 59989, 60129,
    60268, 60407, 60546, 60684, 60822, 60960, 61098, 61235,
    61372, 61508, 61644, 61780, 61916, 62051, 62186, 62321,
    62456, 62590, 62724, 62857, 62991, 63124, 63256, 63389,
    63521, 63653, 63785, 63916, 64047, 64178, 64309, 64439,
    64569, 64699, 64828, 64957, 65086, 65215, 65344, 65472
};

static inline __attribute__((always_inline)) uint32_t ISqrt32(uint32_t x)
{
    uint32_t s, xn, r;

    if (x < 2u)
        return x;

    s = (uint32_t)__builtin_clz(x) & ~1u;       /* even shift, top bit -> 30/31 */
    xn = x << s;

    r = isqrt_tab[(xn >> 24) - 64u];            /* within about 0.4 %           */
    r = (r + (xn / r)) >> 1;                    /* Newton: floor or floor + 1   */

    /* r <= 65536. For r = 65536, r * r = 2^32 does not fit in 32 bits and is
     * always above xn, so the 64-bit product of the older code is not needed. */
    if (((r >> 16) != 0u) || ((r * r) > xn))
        --r;

    return r >> (s >> 1);
}


/* One output bin: |X| from the real and imaginary part, then the window's
 * coherent-gain correction (same arithmetic as the previous version). */
static inline __attribute__((always_inline)) uint16_t BinMagnitude(
    int32_t xr, int32_t xi, uint32_t scale_q15)
{
    uint32_t mag2 = (uint32_t)(xr * xr + xi * xi);
    uint32_t mag = ISqrt32(mag2);

    mag = (uint32_t)(
        ((uint64_t)mag * scale_q15 + (1ULL << (FFT_OUT_SHIFT - 1u))) >>
        FFT_OUT_SHIFT
    );

    if (mag > 65535UL)
        mag = 65535UL;

    return (uint16_t)mag;
}


/* Window one input sample: (x - mean) * w >> 15, or just x - mean (rectangular). */
#define WIN_SAMPLE(idx)  ((int16_t)((((int32_t)input[(idx)] - mean) * win[(idx)]) >> 15))
#define RECT_SAMPLE(idx) ((int16_t)((int32_t)input[(idx)] - mean))

/*
 * First two stages of the 64-point FFT fused with the windowing and the bit
 * reversal, 4 complex samples at a time:
 *   a = z[r], b = z[r+32], c = z[r+16], d = z[r+48]            (r = bitrev4(g))
 *   stage 1 (twiddle 1):   s0 = a + b, s1 = a - b, s2 = c + d, s3 = c - d
 *   stage 2 (twiddles 1, -j):
 *       out0 = s0 + s2, out2 = s0 - s2,
 *       out1 = s1 + (-j) s3, out3 = s1 - (-j) s3
 * Every intermediate is truncated to 16 bits exactly as when the stages stored
 * their results in memory, so the result is bit for bit the same as before,
 * without writing and reading the values between the stages.
 */
#define FRONT_END(SAMPLE)                                                       \
    for (g = 0u; g < 16u; ++g)                                                  \
    {                                                                           \
        const uint32_t r = rev4[g];                                             \
        const uint32_t i0 = 2u * r;                                             \
        int32_t ar = SAMPLE(i0),        ai = SAMPLE(i0 + 1u);                   \
        int32_t br = SAMPLE(i0 + 64u),  bi = SAMPLE(i0 + 65u);                  \
        int32_t cr = SAMPLE(i0 + 32u),  ci = SAMPLE(i0 + 33u);                  \
        int32_t dr = SAMPLE(i0 + 96u),  di = SAMPLE(i0 + 97u);                  \
        int32_t s0r = (int16_t)(ar + br), s0i = (int16_t)(ai + bi);             \
        int32_t s1r = (int16_t)(ar - br), s1i = (int16_t)(ai - bi);             \
        int32_t s2r = (int16_t)(cr + dr), s2i = (int16_t)(ci + di);             \
        int32_t s3r = (int16_t)(cr - dr), s3i = (int16_t)(ci - di);             \
        ComplexQ15 *o = &fft_data[4u * g];                                      \
        o[0].re = (int16_t)(s0r + s2r);  o[0].im = (int16_t)(s0i + s2i);        \
        o[2].re = (int16_t)(s0r - s2r);  o[2].im = (int16_t)(s0i - s2i);        \
        o[1].re = (int16_t)(s1r + s3i);  o[1].im = (int16_t)(s1i - s3r);        \
        o[3].re = (int16_t)(s1r - s3i);  o[3].im = (int16_t)(s1i + s3r);        \
    }


/* ---------------------------------------------------------
 * 128-point FFT of a REAL signal, computed with one 64-point COMPLEX FFT
 *
 * The even samples x[2n] form the real part and the odd samples x[2n+1]
 * the imaginary part of z[n]. After the 64-point FFT Z[k], the spectrum of
 * the real signal is recovered with one extra "unpack" step:
 *
 *   X[k] = ( Z[k] + conj(Z[64-k]) ) / 2
 *        + W128^k * ( Z[k] - conj(Z[64-k]) ) / (2j)          k = 0..64
 *
 * This needs about 57 % fewer butterflies than a 128-point complex FFT.
 *
 * Scaling is identical to the previous version, so the output amplitudes
 * (and the constants below) are unchanged:
 *  - stages 1-3 unscaled (12-bit input cannot overflow int16: after three
 *    stages |component| <= 8 * 2048 * sqrt(2) = 23170)
 *  - stages 4-6 divide by 2 each, the unpack step divides by 4
 *    -> total gain 1/16 of the unscaled 128-point DFT
 *  - rounding (instead of truncation) after every scaled step
 *
 * Speed: the results are bit for bit those of the previous version; only the
 * order and the amount of work changed (fused front end, loop counters of
 * native width so no 16-bit zero-extensions are needed, one complex multiply
 * for two mirrored output bins, a 32-bit square-root check). The file is also
 * compiled with -O3 whatever the project's optimisation setting is.
 * --------------------------------------------------------- */

void FFT_Process(
    const int16_t *input,
    uint16_t *magnitude
)
{
    uint32_t i, j, g, len, half, base, k, step;

    int32_t ar, ai, br, bi, tr, ti, wr, wi;
    ComplexQ15 *pa, *pb;

    const int16_t *win = window_table;
    const uint32_t raw = raw_input;
    uint32_t sc_int  = window_scale_int;
    uint32_t sc_edge = window_scale_edge;

    int32_t mean = 0;

    /*
     * DC level: window-weighted average of the block (it is removed below and
     * reported in bin 0 at the end). Weighting with the window keeps a tone
     * that does not fit a whole number of cycles into the block from
     * disturbing the DC estimate, which a plain average would.
     */
    if ((dc_report != 0u) || (dc_remove != 0u))
    {
        if ((win != 0) && (window_sum > 0))
        {
            int64_t acc = 0;

            for (i = 0u; i < FFT_SIZE; ++i)
                acc += (int64_t)input[i] * win[i];

            if (acc >= 0)
                mean = (int32_t)((acc + (window_sum / 2)) / window_sum);
            else
                mean = -(int32_t)(((-acc) + (window_sum / 2)) / window_sum);
        }
        else
        {
            int32_t sum = 0;                  /* rectangular: plain average */

            for (i = 0u; i < FFT_SIZE; ++i)
                sum += input[i];

            mean = (sum + (int32_t)(FFT_SIZE / 2u)) >> 7;   /* FFT_SIZE = 128 */
        }
    }

    /* Window + bit reversal + stages 1 and 2 in one pass. */
    if (win != 0)
    {
        FRONT_END(WIN_SAMPLE)
    }
    else
    {
        FRONT_END(RECT_SAMPLE)
    }

    /* Stage 3 (len = 8): general butterflies, still unscaled. */
    if (raw == 0u)
    {
        for (j = 0u, k = 0u; j < 4u; ++j, k += 16u)
        {
            wr = twiddle_re[k];
            wi = twiddle_im[k];

            pa = &fft_data[j];
            pb = pa + 4;

            for (base = 0u; base < HALF_N; base += 8u)
            {
                ar = pa->re;  ai = pa->im;
                br = pb->re;  bi = pb->im;

                tr = (br * wr - bi * wi + 16384) >> 15;
                ti = (br * wi + bi * wr + 16384) >> 15;

                pa->re = (int16_t)(ar + tr);
                pa->im = (int16_t)(ai + ti);
                pb->re = (int16_t)(ar - tr);
                pb->im = (int16_t)(ai - ti);

                pa += 8;
                pb += 8;
            }
        }
    }
    else
    {
        /*
         * Raw ADC input (DC mode 1): the samples are 0..4095 with the DC level
         * still in them, so an unscaled stage 3 could exceed int16. This stage
         * divides by 2 instead; the output scale is doubled below.
         */
        for (j = 0u, k = 0u; j < 4u; ++j, k += 16u)
        {
            wr = twiddle_re[k];
            wi = twiddle_im[k];

            pa = &fft_data[j];
            pb = pa + 4;

            for (base = 0u; base < HALF_N; base += 8u)
            {
                ar = pa->re;  ai = pa->im;
                br = pb->re;  bi = pb->im;

                tr = (br * wr - bi * wi + 16384) >> 15;
                ti = (br * wi + bi * wr + 16384) >> 15;

                pa->re = (int16_t)((ar + tr + 1) >> 1);
                pa->im = (int16_t)((ai + ti + 1) >> 1);
                pb->re = (int16_t)((ar - tr + 1) >> 1);
                pb->im = (int16_t)((ai - ti + 1) >> 1);

                pa += 8;
                pb += 8;
            }
        }
    }

    /* Stages 4..6 (len = 16, 32, 64): butterflies with 1/2 scaling. */
    for (len = 16u; len <= HALF_N; len <<= 1)
    {
        half = len >> 1;
        step = FFT_SIZE / len;                  /* W_len^j = W128^(j*128/len) */

        for (j = 0u, k = 0u; j < half; ++j, k += step)
        {
            wr = twiddle_re[k];
            wi = twiddle_im[k];

            pa = &fft_data[j];
            pb = pa + half;

            for (base = 0u; base < HALF_N; base += len)
            {
                ar = pa->re;  ai = pa->im;
                br = pb->re;  bi = pb->im;

                tr = (br * wr - bi * wi + 16384) >> 15;
                ti = (br * wi + bi * wr + 16384) >> 15;

                pa->re = (int16_t)((ar + tr + 1) >> 1);
                pa->im = (int16_t)((ai + ti + 1) >> 1);
                pb->re = (int16_t)((ar - tr + 1) >> 1);
                pb->im = (int16_t)((ai - ti + 1) >> 1);

                pa += len;
                pb += len;
            }
        }
    }

    /*
     * Unpack: X[k] = ( A - j*W*B ) / 4  for k = 0..64, where
     *   A = Z[k] + conj(Z[64-k]),  B = Z[k] - conj(Z[64-k]),  W = W128^k.
     * (Z[64] is Z[0]; W128^64 = -1.) The result has the same 1/16 gain as
     * before. Then the coherent-gain correction of the active window:
     * interior bins 2*128/sum(window), DC and Nyquist 128/sum(window).
     *
     * Bins k and 64-k use the same Z[k], Z[64-k]; with W128^(64-k) =
     * -conj(W128^k) (exact in the table) they need the SAME complex product
     * W*B, so one product serves both bins (k = 1..31). The rounding of
     * bin 64-k is derived from the same 64-bit sums, so each bin is bit for bit
     * what it was when it had its own multiplication. Bins 0, 32 and 64 are
     * computed on their own.
     */
    if (raw != 0u)
    {
        sc_int <<= 1;                   /* stage 3 was scaled by 1/2 */
        sc_edge <<= 1;
    }

    /* Bins 0, 32 and 64 (general formula). */
    for (i = 0u; i <= FFT_BINS - 1u; i += 32u)
    {
        int32_t Ar, Ai, Br, Bi, P, Q, xr, xi;
        int64_t p64, q64;
        const ComplexQ15 *zk = &fft_data[i & (HALF_N - 1u)];
        const ComplexQ15 *zm = &fft_data[(HALF_N - i) & (HALF_N - 1u)];

        Ar = (int32_t)zk->re + zm->re;
        Ai = (int32_t)zk->im - zm->im;
        Br = (int32_t)zk->re - zm->re;
        Bi = (int32_t)zk->im + zm->im;

        if (i < HALF_N)
        {
            wr = twiddle_re[i];
            wi = twiddle_im[i];
        }
        else
        {
            wr = -32768;
            wi = 0;
        }

        p64 = (int64_t)wr * Br - (int64_t)wi * Bi;     /* Re(W*B) */
        q64 = (int64_t)wr * Bi + (int64_t)wi * Br;     /* Im(W*B) */
        P = (int32_t)((p64 + 16384) >> 15);
        Q = (int32_t)((q64 + 16384) >> 15);

        xr = (Ar + Q + 2) >> 2;                        /* Re(A - j*W*B) / 4 */
        xi = (Ai - P + 2) >> 2;                        /* Im(A - j*W*B) / 4 */

        magnitude[i] = BinMagnitude(xr, xi, (i == 32u) ? sc_int : sc_edge);
    }

    /* Bins k and 64-k, k = 1..31, with one complex product each. */
    for (k = 1u; k < 32u; ++k)
    {
        int32_t Ar, Ai, Br, Bi, P, Q, Q2, xr, xi;
        int64_t p64, s64;
        const ComplexQ15 *zk = &fft_data[k];
        const ComplexQ15 *zm = &fft_data[HALF_N - k];

        Ar = (int32_t)zk->re + zm->re;
        Ai = (int32_t)zk->im - zm->im;
        Br = (int32_t)zk->re - zm->re;
        Bi = (int32_t)zk->im + zm->im;

        wr = twiddle_re[k];
        wi = twiddle_im[k];

        p64 = (int64_t)wr * Br - (int64_t)wi * Bi;     /* Re(W*B) of bin k   */
        s64 = (int64_t)wr * Bi + (int64_t)wi * Br;     /* Im(W*B) of bin k   */
        P  = (int32_t)((p64 + 16384) >> 15);           /* Re(W*B), both bins */
        Q  = (int32_t)((s64 + 16384) >> 15);           /* Im(W*B) of bin k   */
        Q2 = (int32_t)((16384 - s64) >> 15);           /* Im(W*B) of 64-k    */

        xr = (Ar + Q + 2) >> 2;                        /* bin k              */
        xi = (Ai - P + 2) >> 2;
        magnitude[k] = BinMagnitude(xr, xi, sc_int);

        xr = (Ar + Q2 + 2) >> 2;                       /* bin 64-k           */
        xi = (-Ai - P + 2) >> 2;
        magnitude[HALF_N - k] = BinMagnitude(xr, xi, sc_int);
    }

    /* Bin 0 = the real DC level in ADC codes (the block average was removed). */
    if (dc_report != 0u)
    {
        int32_t dc = dc_offset_code + mean;

        if (dc < 0)
            dc = (dc_offset_code == 0) ? -dc : 0;   /* signed ADC: magnitude */

        if (dc > 65535)
            dc = 65535;

        magnitude[0] = (uint16_t)dc;
    }
}