#include "hal.h"
#include "spectrum.h"
#include "uart_protocol.h"
#include <stdint.h>
#include <string.h>

/* =====================================================================
 * USER CONFIGURATION  -  everything you normally need to change is here
 * ===================================================================== */

/*
 * Sampling frequency.
 * The Sample_Clk divider (MASTER_CLK / divider = sampling rate, hardware trigger
 * of ADC_1) is computed from this value at run time, so the divider set in
 * the schematic no longer matters.
 *
 * This value (and FS_CAL_PPM below) is only the POWER-ON default. The PC
 * application sends "SET_FS,<hz>" on Connect / "Apply Fs"; the firmware then
 * works out the matching timer divider, SAMPLE_RATE_HZ and FS_CAL_PPM itself
 * (see Application_SetFs) and the values below are overwritten.
 *
 * Defaults below: 64343 / -5331 -> the PSoC reports exactly 64000 Hz
 * (500 Hz per bin with the 128-point FFT).
 */
#define SAMPLE_RATE_HZ        64343UL

/*
 * Number of acquisition buffers (each holds one 128-sample window = 256 bytes;
 * at least 2). Extra buffers let the main loop fall behind for a moment
 * (UART bursts, a filter change) without losing a window, which shows up as
 * fewer dropped_blocks. They cannot help if, on average, processing one
 * window takes longer than the window lasts (128 / Fs).
 */
#define BUFFER_COUNT          8u

/*
 * Send only every Nth spectrum to the PC (1 = every spectrum).
 * Every spectrum is still generated: spectrum_rate_hz and performance_score
 * count all of them. A larger value saves UART interrupts and packet
 * building, i.e. CPU time for the sampling. The PC application then sees
 * every Nth frame.
 * This is only the power-on default. The Python GUI changes it at run time
 * with "SET_DEC,<n>" (also sent on Connect).
 */
#define SPECTRUM_TX_DECIMATION  1u
#define TX_DECIMATION_MAX       255u

/*
 * Input processing / DC handling (selected from the PC with SET_DCMODE,<1|2|3|4>).
 *   1 DC_MODE_RAW       Raw ADC: nothing is subtracted, the raw ADC codes
 *                       (0..4095) go through the LPF and the FFT. Bin 0 shows the
 *                       absolute ADC DC level; with a window the DC also leaks
 *                       into bins 1, 2, ... (stage 3 of the FFT is scaled by 1/2
 *                       in this mode so the large DC cannot overflow it).
 *   2 DC_MODE_MIDPOINT  Midpoint subtraction: the ADC midpoint (2048 at 12 bits) is subtracted from
 *                       every sample. Bin 0 only shows how far the DC level is from
 *                       the middle of the ADC range. The original, fastest mode.
 *   3 DC_MODE_MEAN      Mean subtraction: as mode 2, then the (window weighted)
 *                       block average is removed before the FFT, so DC does not
 *                       leak, and bin 0 shows the ABSOLUTE DC level
 *                       (the old DC_REPORT_ABSOLUTE = 1).
 *   4 DC_MODE_MEAN_AC   Mean subtraction, DC not added back: as mode 3 but bin 0 is
 *                       left as it is after the subtraction (about 0), i.e. the DC
 *                       is removed completely and only the AC spectrum is shown.
 * This is only the power-on default; the PC selects the mode at run time.
 */
#define DC_MODE_RAW           1u
#define DC_MODE_MIDPOINT      2u
#define DC_MODE_MEAN          3u
#define DC_MODE_MEAN_AC       4u
#define DC_MODE_DEFAULT       DC_MODE_RAW

/*
 * Sampling-clock calibration, parts per million.
 * The system clocks come from the internal oscillator (about +-1 %), so
 * the real Fs is a little different from SAMPLE_RATE_HZ and every tone appears
 * at a slightly wrong frequency, with unequal left/right neighbour bins.
 *   real Fs = SAMPLE_RATE_HZ * (1 + FS_CAL_PPM / 1000000)
 * Negative: the clock is slower than nominal (tones look too high).
 * To calibrate: feed an exact frequency f, read the frequency f_shown of the
 * peak, then FS_CAL_PPM = (f / f_shown - 1) * 1000000 (add it to the old value).
 * 0 = no correction. The corrected Fs is reported to the PC and used for the
 * low pass and for the update-rate measurement.
 */
#define FS_CAL_PPM            (-5331L)

/*
 * Measured error of THIS board's bus clock (the internal oscillator is only
 * +-1 %). It is the value you found when you calibrated the old FS_CAL_PPM:
 *   real bus clock = 72 MHz * (1 + BUS_CLOCK_ERR_PPM / 1000000)
 * NOTE: the clock plan changed (PLL 72 MHz, IMO 48 MHz); the old value below was
 * measured with the 24 MHz plan. Re-measure it (and FS_CAL_PPM) with a known
 * input frequency; until then Fs and the tone frequencies can be ~0.6 % off.
 * "SET_FS" uses it to choose the timer divider that gets the REAL sampling
 * rate closest to the requested one.
 */
#define BUS_CLOCK_ERR_PPM     (-6200L)

/* Limits of the Fs the PC may request with SET_FS. The maximum depends on the
 * ADC resolution, see AdcMaxFsHz(). */
#define FS_MIN_HZ             ((HAL_SAMPLE_CLK_HZ / 65535UL) + 1UL)

/*
 * ADC trigger: hardware only, TWO INTERLEAVED ADCs. Sample_Clk runs at the
 * TOTAL sampling rate Fs and toggles a flip-flop: its Q output is ADC_1.soc and
 * the inverted output is ADC_2.soc, so each ADC converts at Fs/2 and the two
 * are 180 degrees apart (ADC_1 = samples 0, 2, 4 ... ; ADC_2 = 1, 3, 5 ...).
 * ADC_1 EOC drives DMA_1.drq and ADC_2 EOC drives DMA_3.drq; each DMA channel
 * fills its own buffer, and the CPU interleaves them when it takes a block.
 * The CPU receives one DMA interrupt (from DMA_3) per 128-sample block.
 * A trigger that arrives while an ADC is converting is ignored by hardware, so
 * Fs/2 must not exceed the single-ADC maximum, see AdcMaxFsHz().
 */

/*
 * Fastest Fs of the two interleaved ADCs, found by measurement on the board:
 * one conversion takes (resolution + 6) ADC clock cycles (18 at 12 bits, 16 at
 * 10 bits, 14 at 8 bits), but every ADC must be triggered at least
 * (resolution + 8) cycles apart to follow reliably (an ADC ignores a trigger
 * that comes too soon after it finished, then only converts every second
 * trigger: the real sample rate is half and every tone shows at double its
 * frequency). With the 18 MHz ADC clock that is
 *      12 bit  1.800 MHz     10 bit  2.000 MHz     8 bit  2.250 MHz
 * (Fs = 2 * 18 MHz / (bits + 8)). Triggers exactly (resolution + 6) cycles apart
 * (12 bit 2.0 MHz, 10 bit 2.25 MHz, 8 bit 2.571 MHz) were seen to work too, but
 * everything between them and the reliable rate failed. They stay selectable
 * while ADC_ALLOW_EXACT_RATE is 1; set it to 0 for the reliable rates only.
 * The measured sample rate (sample_rate_measured_hz, adc_rate_percent) shows
 * whether the ADCs really follow the chosen Fs.
 */
#define ADC_CONVERSION_CYCLES            6UL    /* bits + 6                       */
#define ADC_RELIABLE_CYCLES              8UL    /* trigger spacing: bits + 8      */
#define ADC_ALLOW_EXACT_RATE             1u

/*
 * Offset trim of ADC_2 relative to ADC_1, in ADC codes (added to every ADC_2
 * sample). Two ADCs never have exactly the same offset; the difference shows up
 * as a spur at Fs/2 (the last bin). Measure it with a DC input (Raw mode: bin 0
 * of a DC-only spectrum is not what you want - compare the two ADCs' averages in
 * the debugger) and enter the difference ADC_1_avg - ADC_2_avg here. 0 = no trim.
 */
#define ADC2_OFFSET_TRIM      0

/*
 * ADC description. The resolution is chosen by the PC at run time (SET_ADC,<bits>,
 * also sent on Connect); ADC_RESOLUTION_BITS is only the power-on value. The input
 * type is fixed by the ADC settings in the schematic and read from the generated
 * ADC driver (hal.h, HAL_ADC_DIFFERENTIAL):
 *   single ended   0 .. 2.048 V       unsigned codes  0 .. 2^bits - 1
 *   differential   -1.024 .. +1.024 V signed codes    -2^(bits-1) .. 2^(bits-1) - 1
 *                  (the driver subtracts the mid-scale offset: two's complement)
 * The PC application uses what the configuration packet reports to convert ADC
 * codes to volts.
 */
#define ADC_RESOLUTION_BITS   12u        /* 8, 10 or 12 for the SAR ADC      */
#define ADC_GAIN_PPM          1000000L   /* 1000000 = ideal gain              */
#define ADC_OFFSET_UV         0L

#define ADC_VREF_UV           ((int32_t)ADC_1_DEFAULT_REF_VOLTAGE_MV * 1000L)   /* 1.024 V */
#if (HAL_ADC_DIFFERENTIAL != 0u)
#define ADC_CODING            2u         /* two's complement                  */
#define ADC_INPUT_MIN_UV      (-ADC_VREF_UV)
#define ADC_INPUT_MAX_UV      (ADC_VREF_UV)
#else
#define ADC_CODING            0u         /* unsigned straight binary          */
#define ADC_INPUT_MIN_UV      0L
#define ADC_INPUT_MAX_UV      (2L * ADC_VREF_UV)
#endif

/* ===================== derived values - do not edit ===================== */

#if (ADC_RESOLUTION_BITS != 8u) && (ADC_RESOLUTION_BITS != 10u) && (ADC_RESOLUTION_BITS != 12u)
#error "The SAR ADC resolution must be 8, 10 or 12 bits."
#endif

/*
 * Sample_Clk is clocked from PLL_OUT (Sample_Clk > Source), 72 MHz here.
 * If you change that clock in the Clocks tab, change HAL_SAMPLE_CLK_HZ in hal.h too.
 * (BUS_CLK is MASTER_CLK / 3 here, so it is not used.)
 */
#define SAMPLE_CLK_HZ  HAL_SAMPLE_CLK_HZ     /* board constant, see hal.h */
#define CPU_CLOCK_HZ   HAL_CPU_CLOCK_HZ      /* board constant, see hal.h */

#define SAMPLE_CLK_DIV \
    ((SAMPLE_CLK_HZ + (SAMPLE_RATE_HZ / 2UL)) / SAMPLE_RATE_HZ)

#if (SAMPLE_CLK_DIV < 2UL) || (SAMPLE_CLK_DIV > 65536UL)
#error "SAMPLE_RATE_HZ cannot be produced by the 16-bit Sample_Clk divider from this clock."
#endif

/* The sampling frequency produced by the divider (before calibration). */
#define FS_ACTUAL_HZ \
    ((SAMPLE_CLK_HZ + (SAMPLE_CLK_DIV / 2UL)) / SAMPLE_CLK_DIV)

#if (FS_CAL_PPM < -100000L) || (FS_CAL_PPM > 100000L)
#error "FS_CAL_PPM must be between -100000 and +100000."
#endif

/* Sampling frequency reported to the PC and used for the filter and rate. */
#define FS_REPORTED_HZ \
    ((uint32_t)((((uint64_t)FS_ACTUAL_HZ * (uint64_t)(1000000L + (FS_CAL_PPM))) + \
                 500000ULL) / 1000000ULL))

#if (BUFFER_COUNT < 3u) || (BUFFER_COUNT > 100u)
#error "BUFFER_COUNT must be between 3 and 100."
#endif

/*
 * Run-time ADC state (changed by Application_SetAdc, i.e. by SET_ADC).
 *   adc_bits        resolution, 8 / 10 / 12
 *   adc_code_min    lowest code:  0 (single ended) or -2^(bits-1) (differential)
 *   adc_code_max    highest code: 2^bits - 1 (single ended) or 2^(bits-1) - 1
 *   adc_raw_mask    single ended: mask applied to a raw result (= adc_code_max)
 *   adc_mid_code    single ended: 2^(bits-1), subtracted in DC modes 2..4;
 *                   differential: 0 (the codes are signed already)
 *   adc2_trim       ADC2_OFFSET_TRIM scaled to the resolution
 *   fs_max_hz       highest Fs the ADCs can follow at this resolution
 * adc_config is the structure sent to the PC in the configuration packet.
 */
static volatile uint8_t  adc_bits = (uint8_t)ADC_RESOLUTION_BITS;
static volatile int32_t  adc_code_min = 0L;
static volatile int32_t  adc_code_max = 0L;
static volatile int16_t  adc_raw_mask = 0;
static volatile int16_t  adc_mid_code = 0;
static volatile int32_t  adc2_trim = (int32_t)ADC2_OFFSET_TRIM;
static volatile uint32_t fs_max_hz = 0u;      /* set in main() / Application_SetAdc() */

static UartAdcConfig adc_config;

/*
 * Sample_Clk divider N (= Fs divider: Fs = SAMPLE_CLK_HZ / N) for which every ADC
 * is triggered `cycles` ADC clocks apart. Each ADC is triggered every 2 N
 * Sample_Clk cycles, i.e. 2 N * HAL_ADC_CLOCK_HZ / SAMPLE_CLK_HZ ADC clocks.
 */
static uint32_t AdcDividerFor(uint32_t cycles)
{
    return (cycles * SAMPLE_CLK_HZ + (2UL * HAL_ADC_CLOCK_HZ) - 1UL) /
           (2UL * HAL_ADC_CLOCK_HZ);
}

/* Smallest allowed divider (= highest Fs) at `bits` resolution: the reliable
 * spacing, or the exact conversion time while ADC_ALLOW_EXACT_RATE is 1. */
static uint32_t AdcMinDivider(uint8_t bits)
{
#if (ADC_ALLOW_EXACT_RATE != 0u)
    return AdcDividerFor((uint32_t)bits + ADC_CONVERSION_CYCLES);
#else
    return AdcDividerFor((uint32_t)bits + ADC_RELIABLE_CYCLES);
#endif
}

/* Highest total Fs (Hz) at `bits` resolution (see the comment at the constants). */
static uint32_t AdcMaxFsHz(uint8_t bits)
{
    return SAMPLE_CLK_HZ / AdcMinDivider(bits);
}

/* Code range, mask, midpoint and ADC2 trim for `bits` resolution. */
static void AdcSetResolutionConstants(uint8_t bits)
{
    adc_bits = bits;
#if (HAL_ADC_DIFFERENTIAL != 0u)
    adc_code_min = -(1L << (bits - 1u));
    adc_code_max = (1L << (bits - 1u)) - 1L;
    adc_raw_mask = 0;                           /* not used: the codes are signed */
    adc_mid_code = 0;
#else
    adc_code_min = 0L;
    adc_code_max = (1L << bits) - 1L;
    adc_raw_mask = (int16_t)adc_code_max;
    adc_mid_code = (int16_t)(1L << (bits - 1u));
#endif
    adc2_trim = ((int32_t)ADC2_OFFSET_TRIM * (1L << bits)) / 4096L;
}

/* Fill adc_config (sent in the configuration packet) from the run-time state. */
static void AdcBuildConfig(void)
{
    adc_config.resolution_bits = adc_bits;
    adc_config.coding = (uint8_t)ADC_CODING;
    adc_config.v_min_uv = ADC_INPUT_MIN_UV;
    adc_config.v_max_uv = ADC_INPUT_MAX_UV;
    adc_config.code_min = adc_code_min;
    adc_config.code_max = adc_code_max;
    adc_config.gain_ppm = ADC_GAIN_PPM;
    adc_config.offset_uv = ADC_OFFSET_UV;
}

/*
 * Run-time sampling-rate state. The #defines above give the power-on values;
 * Application_SetFs() (command SET_FS) changes them.
 *   sample_rate_hz     "SAMPLE_RATE_HZ": nominal rate of the divider
 *   fs_cal_ppm         "FS_CAL_PPM"
 *   sample_clk_div  divider = BUS_CLK counts per sample
 *   fs_reported_hz     Fs reported to the PC, used for the LPF and the rate
 */
static volatile uint32_t sample_rate_hz = SAMPLE_RATE_HZ;
static volatile int32_t  fs_cal_ppm = FS_CAL_PPM;
static volatile uint32_t sample_clk_div = SAMPLE_CLK_DIV;
static volatile uint32_t fs_actual_hz = FS_ACTUAL_HZ;
static volatile uint32_t fs_reported_hz = FS_REPORTED_HZ;

/* Last low-pass request, so it can be recalculated when Fs changes. */
static uint8_t  lpf_req_enabled = 0u;
static uint32_t lpf_req_cutoff = 0u;
static uint16_t lpf_req_slope = 40u;

/* Active DC mode (DC_MODE_*) and the value subtracted from every raw ADC
 * sample when a DMA block is completed (adc_mid_code, or 0 in raw mode). */
static volatile uint8_t dc_mode = (uint8_t)DC_MODE_DEFAULT;
static volatile int16_t adc_subtract =
#if (HAL_ADC_DIFFERENTIAL != 0u)
    0;
#else
    (int16_t)(1L << (ADC_RESOLUTION_BITS - 1u));
#endif

/* Send every Nth spectrum to the PC (see SPECTRUM_TX_DECIMATION). */
static volatile uint32_t tx_decimation = SPECTRUM_TX_DECIMATION;

/* ---------------------------------------------------------
 * DMA acquisition ring
 * ---------------------------------------------------------
 * Per ADC, BUFFER_COUNT transfer descriptors (TDs) are chained in a ring and TD i
 * ALWAYS fills sample_buffer[adc][i] (FFT_SIZE/2 samples of that ADC). The TDs are configured once, at start-up, and are never
 * touched again (see HAL_ADC_DMA_Init), so the DMA runs completely on its own, paced by the ADC end of
 * conversion. The interrupt only counts finished blocks:
 *
 *   dma_blocks_done   blocks finished by the DMA   (written by the ISR only)
 *   blocks_consumed   blocks taken by the main loop (written by the main loop only)
 *
 * Block number n lives in sample_buffer[n % BUFFER_COUNT]. When the main loop falls
 * more than BUFFER_COUNT - 2 blocks behind, the OLDEST blocks are skipped and
 * counted in dropped_blocks. Nothing is reconfigured while the DMA is running.
 * --------------------------------------------------------- */
/* Half a window per ADC: sample_buffer[0] = ADC_1 (even samples),
 * sample_buffer[1] = ADC_2 (odd samples). */
#define FFT_HALF  (FFT_SIZE / 2u)
static volatile int16_t sample_buffer[2][BUFFER_COUNT][FFT_HALF];
static volatile uint32_t dma_blocks_done = 0u;
static uint32_t blocks_consumed = 0u;
static uint32_t claimed_block = 0u;
static uint8_t dma_initialized = 0u;

/* Debugger-visible DMA set-up result (HAL_DMA_OK = 0, HAL_DMA_ERR_CHANNEL = 1,
 * HAL_DMA_ERR_TD = 2, HAL_DMA_ERR_TD_CONFIG = 3, HAL_DMA_ERR_PAGE = 4,
 * HAL_DMA_ERR_RANGE = 5). */
volatile uint8_t dma_status = 0u;

static volatile uint8_t streaming_enabled = 0u;

/* Debugger-visible performance counters. */
static volatile uint32_t dropped_blocks = 0u;

/*
 * Performance measurement (read these in the debugger Watch window).
 *   sample_ticks      sampling-clock ticks since START
 *   spectrum_rate_hz  complete spectra generated per second (measured on the
 *                     PSoC, updated once per second of wall-clock time taken
 *                     from the free-running SysTick counter)
 *   performance_score Fs x spectrum update rate
 */
static volatile uint32_t sample_ticks = 0u;

/* DMA/FFT rate measurement. These rates use the CPU SysTick counter as the
 * time reference (wall-clock seconds), not sample_ticks. spectrum_rate_hz is
 * published from the same one-second window. Watch these in the debugger. */
volatile uint32_t dma_completion_count = 0u;
volatile uint32_t dma_completion_rate_hz = 0u;
/* Sample rate really measured: blocks completed per second * FFT_SIZE. It has to
 * equal Fs; about half of it (adc_rate_percent ~ 50) means the ADCs ignore
 * triggers: Fs is too high for this resolution. Sent to the PC every second. */
volatile uint32_t sample_rate_measured_hz = 0u;
volatile uint32_t adc_rate_percent = 0u;
volatile uint32_t fft_frame_rate_hz = 0u;
static uint32_t diag_last_systick = 0u;
static uint32_t diag_elapsed_cycles = 0u;
static uint32_t diag_last_dma_count = 0u;
static uint32_t diag_last_frame_count = 0u;

/*
 * How long the main loop needs for one window, converted to equivalent sampling
 * ticks using the free-running SysTick counter. A window lasts FFT_SIZE ticks.
 * Updated once per second together with the rate.
 *   proc_load_percent  average processing time of a window, % of its length
 *   proc_peak_percent  slowest window of the last second, % of its length
 */
volatile uint32_t proc_load_percent = 0u;
volatile uint32_t proc_peak_percent = 0u;
/* FFT_Process() timing in microseconds, watch in the debugger.
 * avg/min/max cover the last 1-second window; last is the latest frame. */
volatile uint32_t fft_time_us_last = 0u;
volatile uint32_t fft_time_us_avg  = 0u;
volatile uint32_t fft_time_us_min  = 0u;
volatile uint32_t fft_time_us_max  = 0u;
static uint32_t fft_cyc_sum = 0u;
static uint32_t fft_cyc_min = 0xFFFFFFFFu;
static uint32_t fft_cyc_max = 0u;
static uint32_t fft_cyc_n   = 0u;

static uint32_t proc_ticks_sum = 0u;
static uint32_t proc_ticks_peak = 0u;
static uint32_t proc_blocks = 0u;

/* Set once per second; main loop sends the rate to the PC when it is set. */
static volatile uint8_t rate_report_pending = 0u;
volatile uint32_t spectrum_rate_hz = 0u;
volatile uint64_t performance_score = 0u;

/* Processing buffers. */
static int16_t filtered_buffer[FFT_SIZE];
static uint16_t spectrum[FFT_BINS];

static volatile uint32_t frame_counter = 0u;


/* ---------------------------------------------------------
 * Application control functions
 * --------------------------------------------------------- */

/* Forward declarations (StartStreaming calls StopStreaming). */
void Application_SetLPF(uint8_t enabled, uint32_t cutoff_hz,
                        uint16_t slope_db_dec);
void Application_StartStreaming(void);
void Application_StopStreaming(void);
void Application_SetFs(uint32_t fs_hz);
void Application_SetDcMode(uint8_t mode);
void Application_SetTxDecimation(uint32_t n);
void Application_SetAdc(uint8_t bits);

static uint8_t DMA_AcquisitionInit(void);
static uint8_t DMA_AcquisitionArm(void);

void Application_SetLPF(uint8_t enabled, uint32_t cutoff_hz,
                        uint16_t slope_db_dec)
{
    lpf_req_enabled = enabled;
    lpf_req_cutoff = cutoff_hz;
    lpf_req_slope = slope_db_dec;

    LPF_Set(enabled, cutoff_hz, fs_reported_hz, slope_db_dec);
}


void Application_StartStreaming(void)
{
    uint8_t old_state;

    if (streaming_enabled != 0u)
        Application_StopStreaming();

    old_state = HAL_EnterCritical();

    dropped_blocks = 0u;
    frame_counter = 0u;
    sample_ticks = 0u;
    dma_completion_count = 0u;
    dma_completion_rate_hz = 0u;
    sample_rate_measured_hz = 0u;
    adc_rate_percent = 0u;
    fft_frame_rate_hz = 0u;
    diag_last_dma_count = 0u;
    diag_last_frame_count = 0u;
    diag_elapsed_cycles = 0u;
    diag_last_systick = HAL_CycleCounter_Get();
    spectrum_rate_hz = 0u;
    performance_score = 0u;
    proc_load_percent = 0u;
    proc_peak_percent = 0u;
    proc_ticks_sum = 0u;
    proc_ticks_peak = 0u;
    proc_blocks = 0u;
    fft_time_us_last = 0u;
    fft_time_us_avg  = 0u;
    fft_time_us_min  = 0u;
    fft_time_us_max  = 0u;
    fft_cyc_sum = 0u;
    fft_cyc_min = 0xFFFFFFFFu;
    fft_cyc_max = 0u;
    fft_cyc_n   = 0u;
    UARTProtocol_ResetTimingStats();
    rate_report_pending = 0u;

    HAL_ExitCritical(old_state);

    /* Send configuration before starting acquisition, as in the original. */
    AdcBuildConfig();
    if (UARTProtocol_SendConfig(&adc_config) == 0u)
        return;

    /* Divider first, then force the sampling phase (ADC_1 first, ADC_2 second)
     * with the clock running for 3 periods, THEN arm the DMA (this also drops any
     * stray conversion the priming caused) and start the clock for real. */
    HAL_SampleClk_SetDivider((uint16_t)sample_clk_div);
    HAL_SamplePhase_Prime((uint16_t)((((uint64_t)sample_clk_div * 3u * 1000000ULL) /
                                      SAMPLE_CLK_HZ) + 10u));

    if (DMA_AcquisitionArm() == 0u)
        return;

    old_state = HAL_EnterCritical();
    streaming_enabled = 1u;
    HAL_ExitCritical(old_state);

    HAL_SampleClk_Start();
}


void Application_StopStreaming(void)
{
    uint8_t old_state;

    /* Stop new ADC triggers before aborting any in-progress DMA transfer. */
    HAL_SampleClk_Stop();

    if (dma_initialized != 0u)
        HAL_ADC_DMA_Disable();

    old_state = HAL_EnterCritical();

    streaming_enabled = 0u;

    HAL_ExitCritical(old_state);
}


/* ---------------------------------------------------------
 * DMA setup
 * --------------------------------------------------------- */

static uint8_t DMA_AcquisitionInit(void)
{
    if (dma_initialized != 0u)
        return 1u;

    dma_status = HAL_ADC_DMA_Init(&sample_buffer[0][0][0], &sample_buffer[1][0][0],
                                  BUFFER_COUNT, FFT_HALF);

    if (dma_status != HAL_DMA_OK)
        return 0u;

    dma_initialized = 1u;
    return 1u;
}


/* Restart the ring at block 0 (the TDs themselves are not rewritten). */
static uint8_t DMA_AcquisitionArm(void)
{
    if (dma_initialized == 0u)
        return 0u;

    HAL_ADC_DMA_Disable();
    HAL_ADC_DMA_ClearPending();

    dma_blocks_done = 0u;
    blocks_consumed = 0u;

    /* The ring starts again at block 0. */
    return HAL_ADC_DMA_Start();
}


/* One block (FFT_SIZE samples = FFT_SIZE/2 per ADC) has been written: the ADC_2
 * channel (always the later of a pair) raises this interrupt. Just count it. */
HAL_ISR(DMA_Handler)
{
    if (streaming_enabled == 0u)
        return;

    ++dma_blocks_done;
    ++dma_completion_count;
    sample_ticks += FFT_SIZE;
}



/* ---------------------------------------------------------
 * Sampling frequency from the PC  (command SET_FS,<hz>)
 *
 * 1. The real bus clock is BUS_CLK * (1 + BUS_CLOCK_ERR_PPM / 1e6).
 *    The integer divider N that brings the REAL sampling rate closest to the
 *    requested Fs is  N = round(real_bus_clock / Fs).
 * 2. SAMPLE_RATE_HZ = round(BUS_CLK / N)           (nominal rate of the divider)
 * 3. FS_CAL_PPM = (Fs / SAMPLE_RATE_HZ - 1) * 1e6  (so the Fs REPORTED to the
 *    PC is exactly the requested value; it is also what the GUI shows).
 *
 * Example: Fs = 63603 -> N = 375, SAMPLE_RATE_HZ = 64000, FS_CAL_PPM = -6203.
 *
 * If streaming, it is restarted with the new rate (the configuration packet
 * is sent again). The low pass is recalculated for the new Fs.
 * --------------------------------------------------------- */
void Application_SetFs(uint32_t fs_hz)
{
    uint8_t was_streaming = streaming_enabled;
    uint64_t bus_real;
    uint32_t n, n_min, actual;
    int64_t diff, ppm;

    if (fs_hz < FS_MIN_HZ)
        fs_hz = FS_MIN_HZ;
    if (fs_hz > fs_max_hz)
        fs_hz = fs_max_hz;

    bus_real = ((uint64_t)SAMPLE_CLK_HZ *
                (uint64_t)(1000000L + BUS_CLOCK_ERR_PPM)) / 1000000ULL;

    n = (uint32_t)((bus_real + (fs_hz / 2u)) / fs_hz);

    /* Never faster than the ADCs follow: between the exact conversion time and the
     * reliable trigger spacing no divider is allowed (measured to fail), so such a
     * request goes to the nearer allowed divider (the slower one on a tie). */
    n_min = AdcDividerFor((uint32_t)adc_bits + ADC_RELIABLE_CYCLES);

    if (n < n_min)
    {
        uint32_t pick = n_min;
#if (ADC_ALLOW_EXACT_RATE != 0u)
        {
            uint32_t n_exact = AdcDividerFor((uint32_t)adc_bits + ADC_CONVERSION_CYCLES);

            if ((n <= n_exact) || ((n - n_exact) < (n_min - n)))
                pick = n_exact;
        }
#endif
        n = pick;
    }
    if (n < 2u)
        n = 2u;
    if (n > 65535u)
        n = 65535u;

    actual = (SAMPLE_CLK_HZ + (n / 2u)) / n;

    /* Rounded (half away from zero) parts per million. */
    diff = (int64_t)fs_hz - (int64_t)actual;
    ppm = (diff * 1000000LL +
           ((diff < 0) ? -(int64_t)(actual / 2u) : (int64_t)(actual / 2u))) /
          (int64_t)actual;

    if (ppm < -100000LL)
        ppm = -100000LL;
    if (ppm > 100000LL)
        ppm = 100000LL;

    if (was_streaming != 0u)
        Application_StopStreaming();

    sample_clk_div = n;
    fs_actual_hz = actual;
    sample_rate_hz = actual;
    fs_cal_ppm = (int32_t)ppm;
    fs_reported_hz = (uint32_t)((((uint64_t)actual *
                                  (uint64_t)(1000000LL + ppm)) + 500000ULL) /
                                1000000ULL);

    /* The low pass depends on Fs: recalculate it. */
    LPF_Set(lpf_req_enabled, lpf_req_cutoff, fs_reported_hz, lpf_req_slope);

    if (was_streaming != 0u)
        Application_StartStreaming();
}


/* ---------------------------------------------------------
 * DC mode from the PC  (command SET_DCMODE,<1|2|3|4>)
 * Runs in the main loop, the same context as FFT_Process(), so the FFT part
 * changes between two spectra. Changing between raw mode and the other two
 * modes changes what the DMA block-completion path stores, so streaming is restarted then
 * (the configuration packet is sent again) to avoid a block with mixed data.
 * --------------------------------------------------------- */
void Application_SetDcMode(uint8_t mode)
{
    uint8_t was_streaming = streaming_enabled;
    int16_t new_subtract;

    if ((mode < DC_MODE_RAW) || (mode > DC_MODE_MEAN_AC))
        return;

    new_subtract = (mode == DC_MODE_RAW) ? (int16_t)0 : adc_mid_code;

    if ((was_streaming != 0u) && (new_subtract != adc_subtract))
        Application_StopStreaming();
    else
        was_streaming = 0u;           /* nothing to restart */

    adc_subtract = new_subtract;
    dc_mode = mode;

    /* Raw mode halves stage 3 of the FFT because unsigned codes carry a large DC
     * level; signed (differential) codes do not. */
    FFT_SetRawInput(((mode == DC_MODE_RAW) && (HAL_ADC_DIFFERENTIAL == 0u)) ? 1u : 0u);
    FFT_SetDcReport((int32_t)adc_mid_code, (mode == DC_MODE_MEAN) ? 1u : 0u);
    FFT_SetDcRemove((mode == DC_MODE_MEAN_AC) ? 1u : 0u);

    if (was_streaming != 0u)
        Application_StartStreaming();
}


/* ---------------------------------------------------------
 * ADC resolution from the PC  (command SET_ADC,<bits>)
 *
 * Streaming is stopped, both ADCs are switched to the new resolution, every value
 * that depends on the resolution is recomputed and the spectrum packets get the
 * size that fits (8 bit: 1 byte per bin, 10 bit: 4 bins in 5 bytes, 12 bit: 2
 * bins in 3 bytes). The Fs limit depends on the resolution, so the current Fs is
 * re-applied (and clamped if needed). If it was streaming, streaming restarts and
 * the new configuration packet is sent. Single ended / differential input is not
 * set here: it is fixed by the ADC settings in the schematic.
 * --------------------------------------------------------- */
void Application_SetAdc(uint8_t bits)
{
    uint8_t was_streaming = streaming_enabled;

    if ((bits != 8u) && (bits != 10u) && (bits != 12u))
        return;

    if (was_streaming != 0u)
        Application_StopStreaming();

    HAL_ADC_SetResolution(bits);
    AdcSetResolutionConstants(bits);
    fs_max_hz = AdcMaxFsHz(bits);

    /* The DC handling depends on the midpoint of the new resolution. */
    adc_subtract = (dc_mode == DC_MODE_RAW) ? (int16_t)0 : adc_mid_code;
    FFT_SetDcReport((int32_t)adc_mid_code, (dc_mode == DC_MODE_MEAN) ? 1u : 0u);

    /* Spectrum packet size follows the resolution: 8 bit = 1 byte per bin (65 bytes
     * instead of 130), 10 bit = 4 bins in 5 bytes (82 bytes), 12 bit = 2 bins in 3
     * bytes (98 bytes). */
    UARTProtocol_SetSpectrumBits(bits);

    /* Re-apply the current Fs: the maximum depends on the resolution. Not
     * streaming here, so it does not restart anything. */
    Application_SetFs(fs_reported_hz);

    if (was_streaming != 0u)
        Application_StartStreaming();
}


/* ---------------------------------------------------------
 * TX decimation from the PC  (command SET_DEC,<n>, n = 1..TX_DECIMATION_MAX)
 * --------------------------------------------------------- */
void Application_SetTxDecimation(uint32_t n)
{
    if (n < 1u)
        n = 1u;
    if (n > TX_DECIMATION_MAX)
        n = TX_DECIMATION_MAX;

    tx_decimation = n;
}

/* ---------------------------------------------------------
 * Acquisition buffer management
 * --------------------------------------------------------- */

/* Returns the buffer of the oldest finished block that is still intact, or -1. */
static int8_t ClaimReadyBuffer(void)
{
    uint32_t done = dma_blocks_done;
    uint32_t pending = done - blocks_consumed;

    if (pending == 0u)
        return -1;

    /* Keep a safety margin of one block: the DMA is already filling the next one. */
    if (pending > (uint32_t)(BUFFER_COUNT - 2u))
    {
        uint32_t skip = pending - (uint32_t)(BUFFER_COUNT - 2u);
        blocks_consumed += skip;
        dropped_blocks += skip;
    }

    claimed_block = blocks_consumed;
    ++blocks_consumed;

    return (int8_t)(claimed_block % BUFFER_COUNT);
}


/* ---------------------------------------------------------
 * FFT processing and spectrum transmission
 * --------------------------------------------------------- */

/*
 * One ADC result (after the driver's offset adjustment) as a code of the current
 * resolution. Single ended: the unsigned code, masked to `bits`. Differential:
 * the signed code (-2^(bits-1) .. 2^(bits-1)-1), limited to that range.
 */
static inline int32_t AdcCode(int adjusted)
{
#if (HAL_ADC_DIFFERENTIAL != 0u)
    if (adjusted < adc_code_min)
        return adc_code_min;
    if (adjusted > adc_code_max)
        return adc_code_max;
    return adjusted;
#else
    return (int32_t)(adjusted & adc_raw_mask);
#endif
}

static void ProcessOneBlock(uint8_t b)
{
    uint16_t i;
    int16_t raw;
    int32_t raw2;
    uint32_t c0, c1, cyc;

    /* DMA copies the raw ADC result register. Apply the same adjustment the ADC
     * driver's "get result" function applies (HAL_ADCx_DMA_ResultAdjust), then the
     * selected DC subtraction exactly as the former per-sample ADC ISR did.
     * The two ADC buffers are interleaved here: ADC_1 gives the even samples,
     * ADC_2 (plus its offset trim) the odd ones. */
    for (i = 0u; i < FFT_HALF; ++i)
    {
        raw = (int16_t)AdcCode(HAL_ADC1_DMA_ResultAdjust(sample_buffer[0][b][i]));
        filtered_buffer[2u * i] = (int16_t)(raw - adc_subtract);

        raw2 = AdcCode(HAL_ADC2_DMA_ResultAdjust(sample_buffer[1][b][i])) + adc2_trim;
        if (raw2 < adc_code_min)
            raw2 = adc_code_min;
        if (raw2 > adc_code_max)
            raw2 = adc_code_max;
        filtered_buffer[(2u * i) + 1u] = (int16_t)(raw2 - adc_subtract);
    }

    /* If the DMA lapped the ring while the block was being copied, it is damaged. */
    if ((uint32_t)(dma_blocks_done - claimed_block) >= (uint32_t)BUFFER_COUNT)
    {
        ++dropped_blocks;
        return;
    }

    LPF_ProcessBlock(
        filtered_buffer,
        filtered_buffer,
        FFT_SIZE
    );

    c0 = HAL_CycleCounter_Get();
    FFT_Process(filtered_buffer, spectrum);
    c1 = HAL_CycleCounter_Get();

    cyc = (c0 - c1) & (HAL_CYCLE_COUNTER_RANGE - 1u);   /* down-counter, 24-bit */
    fft_time_us_last = cyc / HAL_CYCLES_PER_US;         /* 72 MHz = 72 cycles/us */
    fft_cyc_sum += cyc;
    ++fft_cyc_n;
    if (cyc > fft_cyc_max) fft_cyc_max = cyc;
    if (cyc < fft_cyc_min) fft_cyc_min = cyc;

    if (streaming_enabled != 0u)
    {
        ++frame_counter;

        if ((frame_counter % tx_decimation) == 0u)
        {
            /*
             * This function builds the packet in a TX queue buffer.
             * It does not wait for UART transmission.
             */
            (void)UARTProtocol_SendSpectrum(
                frame_counter,
                fs_reported_hz,
                spectrum
            );
        }
    }
}


/* ---------------------------------------------------------
 * Main
 * --------------------------------------------------------- */

/* ---------------------------------------------------------
 * Spectrum update rate, measured on the PSoC
 *
 * Once per wall-clock second (CPU_CLOCK_HZ cycles of the free-running SysTick
 * counter), count the spectra generated (frame_counter) and publish the rate
 * and the performance score.
 * --------------------------------------------------------- */

static void UpdatePerformance(void)
{
    /*
     * Rate measurement using the free-running 24-bit SysTick counter.
     * SysTick counts DOWN at CPU_CLOCK_HZ. UpdatePerformance() is called in
     * the main loop, so each modular delta is much shorter than one SysTick
     * wrap (2^24 cycles = about 0.233 s at 72 MHz). We accumulate one second
     * of CPU cycles, then calculate the DMA-completion and processed-FFT rates
     * and publish the spectrum rate and the performance score.
     */
    {
        uint32_t now_cycles = HAL_CycleCounter_Get();
        uint32_t delta_cycles;

        if (diag_last_systick >= now_cycles)
            delta_cycles = diag_last_systick - now_cycles;
        else
            delta_cycles = diag_last_systick + HAL_CYCLE_COUNTER_RANGE - now_cycles;

        diag_last_systick = now_cycles;
        diag_elapsed_cycles += delta_cycles;

        if (diag_elapsed_cycles >= CPU_CLOCK_HZ)
        {
            uint32_t dma_now = dma_completion_count;
            uint32_t frames_now = frame_counter;
            uint32_t dma_delta = dma_now - diag_last_dma_count;
            uint32_t frame_delta = frames_now - diag_last_frame_count;

            dma_completion_rate_hz = (uint32_t)(
                (((uint64_t)dma_delta * CPU_CLOCK_HZ) +
                 (diag_elapsed_cycles / 2u)) / diag_elapsed_cycles);

            sample_rate_measured_hz = dma_completion_rate_hz * (uint32_t)FFT_SIZE;
            adc_rate_percent = (fs_actual_hz != 0u) ?
                (uint32_t)(((uint64_t)sample_rate_measured_hz * 100u + (fs_actual_hz / 2u)) / fs_actual_hz) : 0u;

            fft_frame_rate_hz = (uint32_t)(
                (((uint64_t)frame_delta * CPU_CLOCK_HZ) +
                 (diag_elapsed_cycles / 2u)) / diag_elapsed_cycles);

            spectrum_rate_hz = fft_frame_rate_hz;

            if (fft_cyc_n != 0u)
            {
                fft_time_us_avg = (fft_cyc_sum / fft_cyc_n) / HAL_CYCLES_PER_US;
                fft_time_us_min = fft_cyc_min / HAL_CYCLES_PER_US;
                fft_time_us_max = fft_cyc_max / HAL_CYCLES_PER_US;
            }
            fft_cyc_sum = 0u;
            fft_cyc_min = 0xFFFFFFFFu;
            fft_cyc_max = 0u;
            fft_cyc_n   = 0u;

            performance_score = (uint64_t)fs_reported_hz * spectrum_rate_hz;

            if (proc_blocks != 0u)
            {
                proc_load_percent = ((proc_ticks_sum * 100u) +
                                     ((proc_blocks * FFT_SIZE) / 2u)) /
                                    (proc_blocks * FFT_SIZE);
                proc_peak_percent = (proc_ticks_peak * 100u) / FFT_SIZE;
            }

            proc_ticks_sum = 0u;
            proc_ticks_peak = 0u;
            proc_blocks = 0u;

            rate_report_pending = 1u;   /* tell the PC (see main loop) */

            diag_last_dma_count = dma_now;
            diag_last_frame_count = frames_now;
            diag_elapsed_cycles = 0u;
        }
    }
}


int main(void)
{
    int8_t ready;
    uint32_t t0, t1, dt_cycles, dt;

    HAL_Init();                 /* global interrupts stay disabled until HAL_GlobalIntEnable() */

    AdcSetResolutionConstants((uint8_t)ADC_RESOLUTION_BITS);
    adc_subtract = (dc_mode == DC_MODE_RAW) ? (int16_t)0 : adc_mid_code;
    fs_max_hz = AdcMaxFsHz((uint8_t)ADC_RESOLUTION_BITS);
    AdcBuildConfig();
    UARTProtocol_SetSpectrumBits((uint8_t)ADC_RESOLUTION_BITS);

    HAL_ADC_Init();
    HAL_UART_Init();

    /* The clock may start at reset; sampling must only run after START. */
    HAL_SampleClk_Stop();

    /* Sets up the UART transmit DMA. */
    if (UARTProtocol_Init() == 0u)
    {
        /* UART DMA setup failed; remain stopped rather than send corrupt data. */
        for (;;)
        {
        }
    }

    LPF_Set(0u, 0u, fs_reported_hz, 40u);
    Application_SetDcMode((uint8_t)DC_MODE_DEFAULT);   /* not streaming: no restart */

    if (DMA_AcquisitionInit() == 0u)
    {
        /* DMA setup failed; remain stopped rather than acquire corrupt data. */
        for (;;)
        {
        }
    }

    HAL_ADC_DMA_ISR_Start(DMA_Handler);
    HAL_UART_RxISR_Start(UARTProtocol_RxByteISR);

    /*
     * The UART transmission runs by DMA: this interrupt fires once per packet,
     * when the DMA has copied its last byte into the UART FIFO. Ensure
     * UART_TX_ISR is connected to DMA_2.nrq in the TopDesign schematic.
     * DMA_ISR is connected to DMA_3.nrq (the ADC_2 channel).
     */
    HAL_UART_TxDMA_ISR_Start(UARTProtocol_TxDmaDoneISR);

    /* DMA completion runs once per 128-sample block. */
    HAL_ADC_DMA_ISR_SetPriority(1u);
    HAL_UART_RxISR_SetPriority(4u);
    HAL_UART_TxDMA_ISR_SetPriority(5u);

    /* Free-running CPU-cycle counter for processing time measurements. */
    HAL_CycleCounter_Init();

    HAL_GlobalIntEnable();

    /*
     * Sampling (Sample_Clk) starts only after the PC sends START.
     */

    for (;;)
    {
        UARTProtocol_ProcessCommands();
        UpdatePerformance();

        if (streaming_enabled != 0u)
        {
            ready = ClaimReadyBuffer();

            if (ready >= 0)
            {
                t0 = HAL_CycleCounter_Get();

                ProcessOneBlock((uint8_t)ready);

                t1 = HAL_CycleCounter_Get();
                dt_cycles = (t0 >= t1) ? (t0 - t1) :
                            (t0 + HAL_CYCLE_COUNTER_RANGE - t1);
                dt = (uint32_t)((((uint64_t)dt_cycles * fs_reported_hz) +
                                 (CPU_CLOCK_HZ / 2u)) / CPU_CLOCK_HZ);
                proc_ticks_sum += dt;
                ++proc_blocks;

                if (dt > proc_ticks_peak)
                    proc_ticks_peak = dt;
            }

            /* Once per second: send the measured spectrum rate to the PC. */
            if ((rate_report_pending != 0u) &&
                (UARTProtocol_SendStats(spectrum_rate_hz, sample_rate_measured_hz) != 0u))
            {
                rate_report_pending = 0u;
            }
        }
    }
}