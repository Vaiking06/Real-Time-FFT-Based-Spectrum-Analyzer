#ifndef HAL_H
#define HAL_H

#include <stdint.h>
#include "project.h"   /* MCU-Specific: needed by the inline functions below.
                        * It is included here, so main.c / uart_protocol.c /
                        * spectrum.c never include it themselves. */

/*
 * Hardware Abstraction Layer.
 *
 * Every board / MCU specific access of the project is behind the functions
 * below. main.c, uart_protocol.c and spectrum.c contain no MCU specific code.
 * To move the project to another board, copy the project folder and rewrite
 * only hal.c and hal.h.
 *
 * Two kinds of HAL function:
 *
 *   - Setup functions (HAL_xxx_Init, ..._Start, ..._SetPriority ...) run once,
 *     or once per packet / per streaming start. They are normal functions,
 *     implemented in hal.c.
 *
 *   - Fast-path functions (critical section, cycle counter, UART FIFO access,
 *     ADC result adjustment) are used in the main loop, in interrupts and in
 *     the packet loops, i.e. thousands of times per second. They are
 *     implemented HERE as always-inline functions, so calling them costs
 *     exactly the same as calling the PSoC API directly. A normal function in
 *     hal.c cannot be inlined into main.c / uart_protocol.c unless link time
 *     optimisation is on, and the project is built with -Og and LTO off.
 */
#define HAL_INLINE  static inline __attribute__((always_inline))

/* ----- Board constants --------------------------------------------------- */

/* CPU clock (must match the PSoC SYSCLK = BUS_CLK, 72 MHz), the clock that
 * feeds Sample_Clk (Sample_Clk > Source = PLL_OUT, 72 MHz) and the clock of
 * each ADC (ADC_x_theACLK, 18 MHz = 72 MHz / 4). If you change them in the
 * Clocks tab, change them here too. */
#define HAL_CPU_CLOCK_HZ          72000000UL
#define HAL_SAMPLE_CLK_HZ         72000000UL
#define HAL_ADC_CLOCK_HZ          18000000UL

/* CPU cycles per microsecond (cycle counter -> microseconds). */
#define HAL_CYCLES_PER_US         (HAL_CPU_CLOCK_HZ / 1000000UL)

/*
 * ADC input type. The SAR ADC cannot switch between single-ended and
 * differential input by software: it is chosen with "Input range" in the ADC_1
 * and ADC_2 settings of the schematic (and, for differential, a second pin on
 * the vminus terminal of both ADCs). The firmware reads that choice from the
 * generated ADC driver, so nothing has to be edited here:
 *   "0.0 to 2.048V (Single Ended) 0 to Vref*2"      HAL_ADC_DIFFERENTIAL 0
 *        input voltage 0 .. 2.048 V, unsigned codes 0 .. 2^bits - 1
 *   "0.0 +/- 1.024V (Differential) -Input +/- Vref" HAL_ADC_DIFFERENTIAL 1
 *        V(+) - V(-) = -1.024 .. +1.024 V, signed codes -2^(bits-1) .. 2^(bits-1) - 1
 * Both ADCs must use the same setting.
 */
#if (ADC_1_DEFAULT_RANGE == ADC_1__VSS_TO_VREF)
#define HAL_ADC_DIFFERENTIAL      0u
#elif (ADC_1_DEFAULT_RANGE == ADC_1__VNEG_VREF_DIFF)
#define HAL_ADC_DIFFERENTIAL      1u
#else
#error "ADC_1 input range must be '0.0 to 2.048V (Single Ended)' or '0.0 +/- 1.024V (Differential)'."
#endif

#if (ADC_2_DEFAULT_RANGE != ADC_1_DEFAULT_RANGE)
#error "ADC_2 must have the same input range as ADC_1."
#endif

/* The free-running cycle counter is 24 bits wide and counts DOWN. */
#define HAL_CYCLE_COUNTER_RANGE   0x01000000UL

/* Interrupt service routine type (plain C function, no MCU specific macro). */
typedef void (*HAL_IsrHandler)(void);

/* Declares / defines an interrupt service routine:  HAL_ISR(MyHandler) { ... }
 * (MCU-Specific: on the PSoC it is CY_ISR; on another MCU change only this line) */
#define HAL_ISR(FuncName)        CY_ISR(FuncName)
#define HAL_ISR_PROTO(FuncName)  CY_ISR_PROTO(FuncName)

/* Result codes of the DMA set-up functions. */
#define HAL_DMA_OK                0u
#define HAL_DMA_ERR_CHANNEL       1u   /* no DMA channel available */
#define HAL_DMA_ERR_TD            2u   /* no transfer descriptor available */
#define HAL_DMA_ERR_TD_CONFIG     3u   /* a descriptor could not be configured */
#define HAL_DMA_ERR_PAGE          4u   /* the buffers straddle a 64 KB address page */
#define HAL_DMA_ERR_RANGE         5u   /* bad buffer count / size */

/* If a UART DMA packet has not finished after this many CPU cycles (50 ms) the
 * transmission is considered stuck and is aborted. It must be much longer than
 * the longest packet takes on the wire: 141 bytes = 0.7 ms at 2000000 baud,
 * 24 ms at 57600 baud. */
#define HAL_UART_TX_TIMEOUT_CYCLES   (HAL_CPU_CLOCK_HZ / 20u)

/* Most blocks HAL_ADC_DMA_Init() can chain (descriptors are limited). */
#define HAL_ADC_DMA_MAX_BLOCKS    100u

/* ----- System (setup, hal.c) --------------------------------------------- */

/* Basic initialisation. Global interrupts are left DISABLED here; they are
 * enabled later with HAL_GlobalIntEnable(). */
void    HAL_Init(void);
void    HAL_GlobalIntEnable(void);

/* Free-running CPU cycle counter, used to time the processing of a block. */
void    HAL_CycleCounter_Init(void);

/* ----- ADC (setup, hal.c) ------------------------------------------------ */

/* Starts BOTH interleaved ADCs (ADC_1 = even samples, ADC_2 = odd samples). */
void     HAL_ADC_Init(void);

/* Resolution of both ADCs (8, 10 or 12 bits). Call only while the sampling
 * clock is stopped. */
void     HAL_ADC_SetResolution(uint8_t bits);


/* ----- Sampling clock (hardware trigger of the ADC, setup, hal.c) --------- */

/* The sampling rate is (source clock / divider). */
void HAL_SampleClk_SetDivider(uint16_t divider);
void HAL_SampleClk_Start(void);
void HAL_SampleClk_Stop(void);

/*
 * Sampling phase (two interleaved ADCs, setup, hal.c)
 *
 * The sampling clock (Sample_Clk, = the TOTAL Fs) toggles a flip-flop. Its Q
 * output is ADC_1.soc and its inverted output is ADC_2.soc, so the two ADCs
 * convert alternately, each at Fs/2. The flip-flop D input is NOT(Q) AND run,
 * where run is bit 0 of the Phase_Ctrl control register.
 *
 * HAL_SamplePhase_Prime() forces Q to 0 so that the FIRST sampling-clock edge
 * always triggers ADC_1 and the second one ADC_2 (sample order A0 B0 A1 B1 ...).
 * Call it with the sampling clock STOPPED, after its divider has been set and
 * before the DMA is armed. `settle_us` must be longer than two sampling-clock
 * periods. It leaves run = 1 and the sampling clock stopped.
 */
void HAL_SamplePhase_Prime(uint16_t settle_us);

/* ----- ADC acquisition by DMA (setup, hal.c) ------------------------------ */

/*
 * The conversion results of the two interleaved ADCs are moved into RAM by two
 * DMA channels (DMA_1 <- ADC_1, DMA_3 <- ADC_2), one 16-bit value per
 * conversion, with no CPU involvement. A DMA channel cannot write with a
 * stride, so every ADC fills its OWN buffer area:
 *   buffers_a  ADC_1 (samples 0, 2, 4 ...)   buffers_b  ADC_2 (1, 3, 5 ...)
 * Each area holds `block_count` blocks of `block_samples` values (= HALF of the
 * FFT window) one after the other, written in a ring: block 0, 1, ...
 * block_count-1, block 0, ... Only the ADC_2 channel (the one that is always
 * last of a pair, see HAL_SamplePhase_Prime) calls the DMA ISR, once per
 * completed block. The descriptors are set up ONCE here and never changed.
 * Returns HAL_DMA_OK or one of the HAL_DMA_ERR_ codes.
 */
uint8_t HAL_ADC_DMA_Init(volatile int16_t *buffers_a, volatile int16_t *buffers_b,
                         uint8_t block_count, uint16_t block_samples);
/* Abort the transfer (ring is restarted at block 0 by HAL_ADC_DMA_Start). */
void    HAL_ADC_DMA_Disable(void);
void    HAL_ADC_DMA_ClearPending(void);
/* Start the ring at block 0. Returns 1 if started, 0 on error. */
uint8_t HAL_ADC_DMA_Start(void);
void    HAL_ADC_DMA_ISR_Start(HAL_IsrHandler handler);
void    HAL_ADC_DMA_ISR_SetPriority(uint8_t priority);

/* ----- UART (setup, hal.c) ------------------------------------------------ */

void    HAL_UART_Init(void);
void    HAL_UART_RxISR_Start(HAL_IsrHandler handler);
void    HAL_UART_RxISR_SetPriority(uint8_t priority);
/* RX interrupt: request an interrupt whenever the RX FIFO is not empty. */
void    HAL_UART_RxIrqEnable(void);

/* ----- UART transmission by DMA (setup, hal.c) ---------------------------- */

/*
 * A DMA channel copies a finished packet byte by byte into the UART transmit
 * FIFO, paced by the UART ("FIFO not full"), with no CPU involvement. The DMA
 * ISR is called once per packet, when its last byte has been copied into the
 * FIFO. `buffers` / `total_bytes` describe the whole RAM area the packets are
 * built in (all packets must lie in one 64 KB address page).
 * Returns HAL_DMA_OK or one of the HAL_DMA_ERR_ codes.
 */
uint8_t HAL_UART_TxDMA_Init(volatile uint8_t *buffers, uint16_t total_bytes);
/* Start sending `length` bytes from `data`. Returns 1 if started, 0 on error.
 * Only call when no transfer is running. */
uint8_t HAL_UART_TxDMA_Start(const volatile uint8_t *data, uint16_t length);
/* Stop a transfer that is stuck (the channel is reset; Start can be used again). */
void    HAL_UART_TxDMA_Abort(void);
void    HAL_UART_TxDMA_ISR_Start(HAL_IsrHandler handler);
void    HAL_UART_TxDMA_ISR_SetPriority(uint8_t priority);

/* =========================================================================
 * Fast-path functions (always inline)
 * ========================================================================= */

/* Critical section: HAL_EnterCritical() disables interrupts and returns the
 * previous interrupt state, which has to be passed to HAL_ExitCritical(). */
HAL_INLINE uint8_t HAL_EnterCritical(void)
{
    return CyEnterCriticalSection();            /* MCU-Specific */
}

HAL_INLINE void HAL_ExitCritical(uint8_t state)
{
    CyExitCriticalSection(state);               /* MCU-Specific */
}

/* Cycle counter value (24 bit, counts down at HAL_CPU_CLOCK_HZ). */
HAL_INLINE uint32_t HAL_CycleCounter_Get(void)
{
    return CySysTickGetValue();                 /* MCU-Specific */
}

/*
 * The DMA copies the raw ADC result register. These apply the same
 * adjustment the ADC driver's own "get result" function applies, so a value
 * copied by DMA equals the value that function would return. One function per
 * ADC (each ADC has its own shift value).
 */
HAL_INLINE int HAL_ADC1_DMA_ResultAdjust(int16_t raw)
{
    return raw - ADC_1_shift;                   /* MCU-Specific */
}

HAL_INLINE int HAL_ADC2_DMA_ResultAdjust(int16_t raw)
{
    return raw - ADC_2_shift;                   /* MCU-Specific */
}

/* Nonzero while the RX FIFO holds at least one byte. */
HAL_INLINE uint8_t HAL_UART_RxAvailable(void)
{
    return ((UART_1_ReadRxStatus() &
             UART_1_RX_STS_FIFO_NOTEMPTY) != 0u) ? 1u : 0u;   /* MCU-Specific */
}

/* Read one received byte (also reads / clears the RX status register). */
HAL_INLINE uint8_t HAL_UART_ReadByte(void)
{
    uint8_t status;
    uint8_t data;

    status = UART_1_ReadRxStatus();             /* MCU-Specific */
    data = UART_1_ReadRxData();                 /* MCU-Specific */

    (void)status;

    return data;
}

/* Nonzero while the TX FIFO can accept at least one more byte. Used by the
 * configuration packet, which is written byte by byte before streaming. */
HAL_INLINE uint8_t HAL_UART_TxFifoNotFull(void)
{
    return ((UART_1_ReadTxStatus() &
             UART_1_TX_STS_FIFO_NOT_FULL) != 0u) ? 1u : 0u;   /* MCU-Specific */
}

HAL_INLINE void HAL_UART_WriteByte(uint8_t data)
{
    UART_1_WriteTxData(data);                   /* MCU-Specific */
}

#endif