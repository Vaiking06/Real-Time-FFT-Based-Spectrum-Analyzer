#include "hal.h"
#include "uart_protocol.h"
#include "spectrum.h"
#include <string.h>

/* ---------------------------------------------------------
 * RX queue
 * --------------------------------------------------------- */
/* Largest Fs value the SET_FS parser accepts. The real limit depends on the ADC
 * resolution and is applied in main.c (Application_SetFs). */
#define FS_PARSE_MAX_HZ         4000000UL
#define RX_QUEUE_SIZE           64u

static volatile uint8_t rx_queue[RX_QUEUE_SIZE];

static volatile uint8_t rx_head = 0u;
static volatile uint8_t rx_tail = 0u;
static volatile uint8_t rx_overflow = 0u;

static char command[UART_COMMAND_MAX];
static uint8_t command_len = 0u;


/* ---------------------------------------------------------
 * Asynchronous TX queue (sent by DMA)
 * --------------------------------------------------------- */

#define TX_BUFFER_COUNT 2u

typedef enum
{
    TX_FREE = 0u,
    TX_BUILDING,
    TX_READY,
    TX_SENDING
} TxBufferState;

static volatile uint8_t tx_packet[TX_BUFFER_COUNT][UART_SPECTRUM_LEN];

static volatile uint16_t tx_length[TX_BUFFER_COUNT];

/* 1 = the packet in this buffer is a statistics (update-rate) packet. */
static volatile uint8_t tx_is_stats[TX_BUFFER_COUNT];

static volatile TxBufferState tx_state[TX_BUFFER_COUNT] =
{
    TX_FREE,
    TX_FREE
};

/*
 * -1 means that no buffer is currently being sent by the DMA
 * (the DMA copies it into the UART hardware FIFO).
 */
static volatile int8_t tx_active_buffer = -1;

/* Debugger-visible count of replaced/dropped spectrum packets. */
volatile uint32_t tx_dropped_packets = 0u;

/* Debugger-visible result of the UART transmit DMA set-up (HAL_DMA_OK = 0). */
volatile uint8_t uart_tx_dma_status = 0u;

/* Debugger-visible count of transmit DMA transfers that never finished and were
 * aborted by the watchdog (should stay 0). */
volatile uint32_t tx_dma_recoveries = 0u;

/* Cycle counter value when the running DMA transfer was started. */
static volatile uint32_t tx_start_cycles = 0u;


/* ---------------------------------------------------------
 * Packet encoding helpers
 * --------------------------------------------------------- */

static void PutU32LE(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}


/* ---------------------------------------------------------
 * UART initialisation
 * --------------------------------------------------------- */

uint8_t UARTProtocol_Init(void)
{
    HAL_UART_RxIrqEnable();

    tx_active_buffer = -1;

    tx_state[0] = TX_FREE;
    tx_state[1] = TX_FREE;

    tx_length[0] = 0u;
    tx_length[1] = 0u;

    tx_dropped_packets = 0u;

    /* The packets are sent by DMA straight out of tx_packet[][]. */
    uart_tx_dma_status = HAL_UART_TxDMA_Init(&tx_packet[0][0],
                                             (uint16_t)sizeof(tx_packet));

    if (uart_tx_dma_status != HAL_DMA_OK)
        return 0u;

    return 1u;
}


/* ---------------------------------------------------------
 * UART RX interrupt
 * --------------------------------------------------------- */

void UARTProtocol_RxByteISR(void)
{
    uint8_t data;
    uint8_t next;

    while (HAL_UART_RxAvailable() != 0u)
    {
        data = HAL_UART_ReadByte();

        next = (uint8_t)(
            (rx_head + 1u) % RX_QUEUE_SIZE
        );

        if (next != rx_tail)
        {
            rx_queue[rx_head] = data;
            rx_head = next;
        }
        else
        {
            rx_overflow = 1u;
        }
    }
}


/* ---------------------------------------------------------
 * TX queue helpers
 * --------------------------------------------------------- */

/*
 * Find a READY packet.
 * Called from the TX ISR.
 */
static int8_t FindReadyTxBuffer(void)
{
    uint8_t i;

    for (i = 0u; i < TX_BUFFER_COUNT; ++i)
    {
        if (tx_state[i] == TX_READY)
        {
            return (int8_t)i;
        }
    }

    return -1;
}


/*
 * Reserve a TX buffer so a packet can be built directly inside it
 * (no intermediate copy).
 *
 * allow_replace:
 *   0 = use only a FREE buffer
 *   1 = if necessary, replace an older READY packet
 *
 * A packet currently being transmitted is never overwritten.
 * Returns the buffer index (now TX_BUILDING) or -1.
 * tx_dropped_packets counts spectrum packets that were replaced or lost.
 */
static int8_t TxReserve(uint8_t allow_replace, uint8_t is_stats)
{
    int8_t selected = -1;
    uint8_t i;
    uint8_t old_state;

    old_state = HAL_EnterCritical();

    /* Prefer a FREE buffer. */
    for (i = 0u; i < TX_BUFFER_COUNT; ++i)
    {
        if (tx_state[i] == TX_FREE)
        {
            selected = (int8_t)i;
            break;
        }
    }

    /* Both occupied: a READY packet may be replaced by the newest one. */
    if ((selected < 0) && (allow_replace != 0u))
    {
        for (i = 0u; i < TX_BUFFER_COUNT; ++i)
        {
            /* A waiting statistics packet is never replaced by a spectrum:
             * at high Fs spectra arrive faster than the UART can send them
             * and would otherwise erase the once-per-second rate packet. */
            if ((tx_state[i] == TX_READY) &&
                ((tx_is_stats[i] == 0u) || (is_stats != 0u)))
            {
                selected = (int8_t)i;
                ++tx_dropped_packets;
                break;
            }
        }
    }

    if (selected >= 0)
    {
        tx_state[(uint8_t)selected] = TX_BUILDING;
        tx_is_stats[(uint8_t)selected] = is_stats;
    }
    else if (allow_replace != 0u)
    {
        ++tx_dropped_packets;
    }

    HAL_ExitCritical(old_state);

    return selected;
}


/*
 * Start the DMA on a READY packet, if the DMA is idle.
 * Must be called with interrupts disabled (critical section or ISR).
 */
static void TxStartNext(void)
{
    int8_t ready;

    if (tx_active_buffer >= 0)
        return;                     /* a packet is being sent: the DMA-done
                                       interrupt starts the next one */

    ready = FindReadyTxBuffer();

    if (ready < 0)
        return;

    tx_active_buffer = ready;
    tx_state[(uint8_t)ready] = TX_SENDING;
    tx_start_cycles = HAL_CycleCounter_Get();

    if (HAL_UART_TxDMA_Start(tx_packet[(uint8_t)ready],
                             tx_length[(uint8_t)ready]) == 0u)
    {
        /* The DMA could not be started: the packet is lost. */
        tx_state[(uint8_t)ready] = TX_FREE;
        tx_length[(uint8_t)ready] = 0u;
        tx_active_buffer = -1;
        ++tx_dropped_packets;
    }
}


/*
 * Watchdog, called from the main loop: if the running DMA transfer has not
 * finished after HAL_UART_TX_TIMEOUT_CYCLES, its done interrupt was lost or the
 * transfer never started. Abort it, free its buffer and go on with the next
 * packet, so the stream can never freeze for good.
 */
static void TxWatchdog(void)
{
    uint8_t old_state;
    uint32_t elapsed;
    int8_t b;

    if (tx_active_buffer < 0)
        return;

    old_state = HAL_EnterCritical();

    b = tx_active_buffer;

    if (b >= 0)
    {
        /* The cycle counter counts down and is 24 bits wide. */
        elapsed = (tx_start_cycles - HAL_CycleCounter_Get()) &
                  (HAL_CYCLE_COUNTER_RANGE - 1u);

        if (elapsed > HAL_UART_TX_TIMEOUT_CYCLES)
        {
            HAL_UART_TxDMA_Abort();

            tx_state[(uint8_t)b] = TX_FREE;
            tx_length[(uint8_t)b] = 0u;
            tx_active_buffer = -1;

            ++tx_dma_recoveries;
            ++tx_dropped_packets;

            TxStartNext();
        }
    }

    HAL_ExitCritical(old_state);
}


/* Hand a finished packet to the transmit DMA. */
static void TxCommit(uint8_t b, uint16_t length)
{
    uint8_t old_state = HAL_EnterCritical();

    tx_length[b] = length;
    tx_state[b] = TX_READY;

    /* Idle DMA: start sending now. Busy DMA: the DMA-done interrupt does it. */
    TxStartNext();

    HAL_ExitCritical(old_state);
}


/* ---------------------------------------------------------
 * UART transmit DMA done interrupt
 *
 * Called once per packet, when the DMA has copied the last byte of the packet
 * into the UART hardware FIFO. The software buffer can be released even though
 * the UART is still physically transmitting the last few bytes.
 * --------------------------------------------------------- */

/* Spectrum-packet transmit time in microseconds (DMA start -> last byte in
 * the UART FIFO), watch in the debugger. Only spectrum packets (141 bytes, or 76
 * bytes with an 8-bit ADC) are counted. avg/min/max cover everything since START. */
volatile uint32_t tx_time_us_last = 0u;
volatile uint32_t tx_time_us_avg  = 0u;
volatile uint32_t tx_time_us_min  = 0u;
volatile uint32_t tx_time_us_max  = 0u;
static uint32_t tx_time_sum = 0u;      /* sum of us, fine for over an hour */
static uint32_t tx_time_n   = 0u;

void UARTProtocol_ResetTimingStats(void)
{
    uint8_t old_state = HAL_EnterCritical();

    tx_time_us_last = 0u;
    tx_time_us_avg  = 0u;
    tx_time_us_min  = 0u;
    tx_time_us_max  = 0u;
    tx_time_sum = 0u;
    tx_time_n   = 0u;

    HAL_ExitCritical(old_state);
}

void UARTProtocol_TxDmaDoneISR(void)
{
    int8_t b = tx_active_buffer;
    uint32_t cyc;
    uint32_t us;

    if (b >= 0)
    {
        if ((tx_length[(uint8_t)b] == UART_SPECTRUM_LEN) ||
            (tx_length[(uint8_t)b] == UART_SPECTRUM8_LEN) ||
            (tx_length[(uint8_t)b] == UART_SPECTRUM12_LEN) ||
            (tx_length[(uint8_t)b] == UART_SPECTRUM10_LEN))
        {
            cyc = (tx_start_cycles - HAL_CycleCounter_Get()) &
                  (HAL_CYCLE_COUNTER_RANGE - 1u);
            us = cyc / HAL_CYCLES_PER_US;

            tx_time_us_last = us;
            tx_time_sum += us;
            ++tx_time_n;
            tx_time_us_avg = tx_time_sum / tx_time_n;

            if ((tx_time_n == 1u) || (us < tx_time_us_min))
                tx_time_us_min = us;
            if (us > tx_time_us_max)
                tx_time_us_max = us;
        }

        tx_state[(uint8_t)b] = TX_FREE;
        tx_length[(uint8_t)b] = 0u;
        tx_active_buffer = -1;
    }

    /* Another READY packet may be waiting. */
    TxStartNext();
}


/* ---------------------------------------------------------
 * TX busy status
 * --------------------------------------------------------- */

uint8_t UARTProtocol_IsTxBusy(void)
{
    uint8_t i;
    uint8_t busy = 0u;
    uint8_t old_state = HAL_EnterCritical();

    if (tx_active_buffer >= 0)
    {
        busy = 1u;
    }

    for (i = 0u; i < TX_BUFFER_COUNT; ++i)
    {
        if ((tx_state[i] == TX_READY) ||
            (tx_state[i] == TX_BUILDING) ||
            (tx_state[i] == TX_SENDING))
        {
            busy = 1u;
        }
    }

    HAL_ExitCritical(old_state);

    return busy;
}


/* ---------------------------------------------------------
 * Blocking transmission helper
 *
 * Used only for the configuration packet before streaming.
 * --------------------------------------------------------- */

static uint8_t StartPacket(
    const uint8_t *data,
    uint16_t length
)
{
    uint16_t i;

    if ((data == 0) || (length > UART_SPECTRUM_LEN))
        return 0u;

    for (i = 0u; i < length; ++i)
    {
        while (HAL_UART_TxFifoNotFull() == 0u)
        {
            /* Wait for space in hardware FIFO. */
        }

        HAL_UART_WriteByte(data[i]);
    }

    return 1u;
}


/* ---------------------------------------------------------
 * ADC configuration packet
 * --------------------------------------------------------- */

uint8_t UARTProtocol_SendConfig(const UartAdcConfig *cfg)
{
    uint8_t p[UART_CONFIG_LEN];
    uint32_t guard = 4000000UL;

    if (cfg == 0)
        return 0u;

    /*
     * A previous spectrum packet may still be queued after STOP.
     * Wait (bounded) for the asynchronous TX queue (the DMA) to drain into
     * the UART FIFO. The wait is bounded so a stuck queue can never hang
     * the firmware before the configuration packet is sent.
     *
     * NOTE: the UART TX-complete status bit is deliberately NOT polled. It is a
     * sticky bit that is cleared by every status read (the TX ISR reads
     * the status register), so it may never become 1 again and the
     * firmware would wait forever. It is not needed: the UART FIFO keeps
     * byte order, so the configuration packet always precedes any
     * spectrum bytes written afterwards.
     */
    while ((UARTProtocol_IsTxBusy() != 0u) && (guard != 0u))
    {
        --guard;
    }

    p[0] = 0xA5u;
    p[1] = 0x5Au;
    p[2] = UART_PACKET_CONFIG;

    p[3] = 1u;                        /* protocol version */
    p[4] = cfg->resolution_bits;
    p[5] = cfg->coding;
    p[6] = 0u;

    PutU32LE(&p[7],  (uint32_t)cfg->v_min_uv);
    PutU32LE(&p[11], (uint32_t)cfg->v_max_uv);
    PutU32LE(&p[15], (uint32_t)cfg->code_min);
    PutU32LE(&p[19], (uint32_t)cfg->code_max);
    PutU32LE(&p[23], (uint32_t)cfg->gain_ppm);
    PutU32LE(&p[27], (uint32_t)cfg->offset_uv);

    /*
     * StartPacket() returns once every byte has been accepted by the
     * UART FIFO; the hardware sends them in order, ahead of any
     * spectrum packet queued later.
     */
    if (StartPacket(p, UART_CONFIG_LEN) == 0u)
        return 0u;

    return 1u;
}


/* Spectrum packet format: 16-bit bins, 8-bit bins, two 12-bit bins in 3 bytes or
 * four 10-bit bins in 5 bytes. */
#define SPEC_FMT_16   0u
#define SPEC_FMT_8    1u
#define SPEC_FMT_12   2u
#define SPEC_FMT_10   3u
static volatile uint8_t spectrum_format = SPEC_FMT_12;     /* 12-bit ADC at power-on */

void UARTProtocol_SetSpectrumBits(uint8_t adc_bits)
{
    if (adc_bits == 8u)
        spectrum_format = SPEC_FMT_8;
    else if (adc_bits == 10u)
        spectrum_format = SPEC_FMT_10;
    else if (adc_bits == 12u)
        spectrum_format = SPEC_FMT_12;
    else
        spectrum_format = SPEC_FMT_16;
}


/* ---------------------------------------------------------
 * Spectrum packet
 *
 * Built directly inside a TX buffer; the transmit DMA sends it.
 * A READY packet may be replaced by a newer spectrum.
 * --------------------------------------------------------- */

uint8_t UARTProtocol_SendSpectrum(
    uint32_t frame_id,
    uint32_t fs_hz,
    const uint16_t *magnitudes
)
{
    volatile uint8_t *p;
    int8_t b;
    uint16_t i;
    uint16_t v;
    uint8_t fmt = spectrum_format;
    uint16_t j;
    uint16_t a;
    uint16_t w[4];
    uint8_t k;

    if (magnitudes == 0)
        return 0u;

    b = TxReserve(1u, 0u);

    if (b < 0)
        return 0u;

    p = tx_packet[(uint8_t)b];

    p[0] = 0xA5u;
    p[1] = 0x5Au;
    p[2] = (fmt == SPEC_FMT_8)  ? UART_PACKET_SPECTRUM8  :
           (fmt == SPEC_FMT_10) ? UART_PACKET_SPECTRUM10 :
           (fmt == SPEC_FMT_12) ? UART_PACKET_SPECTRUM12 : UART_PACKET_SPECTRUM;

    p[3] = (uint8_t)(frame_id & 0xFFu);
    p[4] = (uint8_t)((frame_id >> 8) & 0xFFu);
    p[5] = (uint8_t)((frame_id >> 16) & 0xFFu);
    p[6] = (uint8_t)((frame_id >> 24) & 0xFFu);

    p[7] = (uint8_t)(fs_hz & 0xFFu);
    p[8] = (uint8_t)((fs_hz >> 8) & 0xFFu);
    p[9] = (uint8_t)((fs_hz >> 16) & 0xFFu);
    p[10] = (uint8_t)((fs_hz >> 24) & 0xFFu);

    if (fmt == SPEC_FMT_10)
    {
        /* Four 10-bit magnitudes in 5 bytes (a 40-bit little-endian stream):
         *   byte 0 = w0[7:0]                 byte 1 = w1[5:0] << 2 | w0[9:8]
         *   byte 2 = w2[3:0] << 4 | w1[9:6]  byte 3 = w3[1:0] << 6 | w2[9:4]
         *   byte 4 = w3[9:2]
         * 65 bins = 16 groups (80 bytes) + the last bin alone (w[7:0], w[9:8]) =
         * 82 bytes. A magnitude never exceeds the ADC range (1023 at 10 bits);
         * it is clamped to 10 bits just in case. */
        j = 11u;

        for (i = 0u; (i + 3u) < FFT_BINS; i += 4u)
        {
            for (k = 0u; k < 4u; ++k)
            {
                w[k] = magnitudes[i + k];

                if (w[k] > 1023u)
                    w[k] = 1023u;
            }

            p[j++] = (uint8_t)(w[0] & 0xFFu);
            p[j++] = (uint8_t)((w[0] >> 8) | ((w[1] & 0x3Fu) << 2));
            p[j++] = (uint8_t)((w[1] >> 6) | ((w[2] & 0x0Fu) << 4));
            p[j++] = (uint8_t)((w[2] >> 4) | ((w[3] & 0x03u) << 6));
            p[j++] = (uint8_t)(w[3] >> 2);
        }

        if (i < FFT_BINS)
        {
            a = magnitudes[i];

            if (a > 1023u)
                a = 1023u;

            p[j++] = (uint8_t)(a & 0xFFu);
            p[j++] = (uint8_t)((a >> 8) & 0x03u);
        }

        TxCommit((uint8_t)b, UART_SPECTRUM10_LEN);
    }
    else if (fmt == SPEC_FMT_12)
    {
        /* Two 12-bit magnitudes in 3 bytes:
         *   byte 0 = a[7:0]   byte 1 = b[3:0] << 4 | a[11:8]   byte 2 = b[11:4]
         * 65 bins = 32 pairs (96 bytes) + the last bin alone (a[7:0], a[11:8]) =
         * 98 bytes. A magnitude never exceeds the ADC range (4095 at 12 bits);
         * it is clamped to 12 bits just in case. */
        j = 11u;

        for (i = 0u; (i + 1u) < FFT_BINS; i += 2u)
        {
            a = magnitudes[i];
            v = magnitudes[i + 1u];

            if (a > 4095u)
                a = 4095u;
            if (v > 4095u)
                v = 4095u;

            p[j++] = (uint8_t)(a & 0xFFu);
            p[j++] = (uint8_t)(((a >> 8) & 0x0Fu) | ((v & 0x0Fu) << 4));
            p[j++] = (uint8_t)(v >> 4);
        }

        if (i < FFT_BINS)
        {
            a = magnitudes[i];

            if (a > 4095u)
                a = 4095u;

            p[j++] = (uint8_t)(a & 0xFFu);
            p[j++] = (uint8_t)((a >> 8) & 0x0Fu);
        }

        TxCommit((uint8_t)b, UART_SPECTRUM12_LEN);
    }
    else if (fmt == SPEC_FMT_8)
    {
        /* 8-bit ADC: every magnitude is at most 255 (clamped just in case). */
        for (i = 0u; i < FFT_BINS; ++i)
        {
            v = magnitudes[i];
            p[11u + i] = (v > 255u) ? 255u : (uint8_t)v;
        }

        TxCommit((uint8_t)b, UART_SPECTRUM8_LEN);
    }
    else
    {
        for (i = 0u; i < FFT_BINS; ++i)
        {
            v = magnitudes[i];
            p[11u + (2u * i)] = (uint8_t)(v & 0xFFu);
            p[12u + (2u * i)] = (uint8_t)(v >> 8);
        }

        TxCommit((uint8_t)b, UART_SPECTRUM_LEN);
    }

    return 1u;
}


/* ---------------------------------------------------------
 * Statistics packet (spectrum update rate, once per second)
 * --------------------------------------------------------- */

uint8_t UARTProtocol_SendStats(uint32_t spectrum_rate_hz, uint32_t sample_rate_measured_hz)
{
    volatile uint8_t *p;
    int8_t b;

    /* A statistics packet is small and rare, so it may take over a waiting
     * (not yet sending) spectrum: a lost spectrum does not matter, a lost
     * rate report leaves the PC showing a stale value. */
    b = TxReserve(1u, 1u);

    if (b < 0)
        return 0u;

    p = tx_packet[(uint8_t)b];

    p[0] = 0xA5u;
    p[1] = 0x5Au;
    p[2] = UART_PACKET_STATS;

    p[3] = (uint8_t)(spectrum_rate_hz & 0xFFu);
    p[4] = (uint8_t)((spectrum_rate_hz >> 8) & 0xFFu);
    p[5] = (uint8_t)((spectrum_rate_hz >> 16) & 0xFFu);
    p[6] = (uint8_t)((spectrum_rate_hz >> 24) & 0xFFu);

    p[7]  = (uint8_t)(sample_rate_measured_hz & 0xFFu);
    p[8]  = (uint8_t)((sample_rate_measured_hz >> 8) & 0xFFu);
    p[9]  = (uint8_t)((sample_rate_measured_hz >> 16) & 0xFFu);
    p[10] = (uint8_t)((sample_rate_measured_hz >> 24) & 0xFFu);

    TxCommit((uint8_t)b, UART_STATS_LEN);

    return 1u;
}


/* ---------------------------------------------------------
 * RX queue
 * --------------------------------------------------------- */

static uint8_t PopRx(uint8_t *value)
{
    uint8_t old_state = HAL_EnterCritical();

    if (rx_tail == rx_head)
    {
        HAL_ExitCritical(old_state);
        return 0u;
    }

    *value = rx_queue[rx_tail];

    rx_tail = (uint8_t)(
        (rx_tail + 1u) % RX_QUEUE_SIZE
    );

    HAL_ExitCritical(old_state);

    return 1u;
}


/* ---------------------------------------------------------
 * Application functions implemented in main.c
 * --------------------------------------------------------- */

extern void Application_SetLPF(
    uint8_t enabled,
    uint32_t cutoff_hz,
    uint16_t slope_db_dec
);

extern void Application_StartStreaming(void);
extern void Application_StopStreaming(void);
extern void Application_SetFs(uint32_t fs_hz);
extern void Application_SetDcMode(uint8_t mode);
extern void Application_SetTxDecimation(uint32_t n);
extern void Application_SetAdc(uint8_t bits);


/* ---------------------------------------------------------
 * SET_LPF command parser
 *
 *   SET_LPF,0                  disable the filter
 *   SET_LPF,<cutoff>           enable, 40 dB/decade
 *   SET_LPF,<cutoff>,<slope>   enable, slope = 10/20/40/60/80/100 dB/decade
 * --------------------------------------------------------- */

static void HandleSetLpf(const char *arg)
{
    unsigned long cutoff = 0u;
    unsigned long slope = 40u;
    uint8_t valid = 0u;

    if ((arg[0] == '0') && (arg[1] == '\0'))
    {
        Application_SetLPF(0u, 0u, 40u);
        return;
    }

    while ((*arg >= '0') && (*arg <= '9'))
    {
        valid = 1u;
        cutoff = (cutoff * 10u) + (unsigned long)(*arg - '0');

        if (cutoff > 10000000UL)
            return;

        ++arg;
    }

    if (valid == 0u)
        return;

    if (*arg == ',')
    {
        ++arg;
        slope = 0u;
        valid = 0u;

        while ((*arg >= '0') && (*arg <= '9'))
        {
            valid = 1u;
            slope = (slope * 10u) + (unsigned long)(*arg - '0');

            if (slope > 1000UL)
                return;

            ++arg;
        }

        if (valid == 0u)
            return;
    }

    if (*arg != '\0')
        return;

        Application_SetLPF(1u, (uint32_t)cutoff, (uint16_t)slope);
}


/* ---------------------------------------------------------
 * SET_FS command parser:  SET_FS,<sampling frequency in Hz>
 * The firmware limits the value to the range allowed by the ADC resolution (main.c) and the
 * spectrum packets report the Fs it really uses.
 * --------------------------------------------------------- */

static void HandleSetFs(const char *arg)
{
    unsigned long fs = 0u;
    uint8_t valid = 0u;

    while ((*arg >= '0') && (*arg <= '9'))
    {
        valid = 1u;
        fs = (fs * 10u) + (unsigned long)(*arg - '0');

        if (fs > FS_PARSE_MAX_HZ)
            return;

        ++arg;
    }

    if ((valid == 0u) || (*arg != '\0'))
        return;

    Application_SetFs((uint32_t)fs);
}


/* ---------------------------------------------------------
 * SET_DEC command parser:  SET_DEC,<n>
 * --------------------------------------------------------- */

static void HandleSetDec(const char *arg)
{
    unsigned long n = 0u;
    uint8_t valid = 0u;

    while ((*arg >= '0') && (*arg <= '9'))
    {
        valid = 1u;
        n = (n * 10u) + (unsigned long)(*arg - '0');

        if (n > 100000UL)
            return;

        ++arg;
    }

    if ((valid == 0u) || (*arg != '\0'))
        return;

    Application_SetTxDecimation((uint32_t)n);
}


/* ---------------------------------------------------------
 * SET_ADC command parser:  SET_ADC,<bits>
 *   bits      8, 10 or 12
 * Anything else is ignored. Single-ended or differential input is fixed by the
 * schematic, not by this command; the configuration packet that follows reports
 * the resolution and the input range the ADC really uses.
 * --------------------------------------------------------- */

static void HandleSetAdc(const char *arg)
{
    unsigned long bits = 0u;
    uint8_t valid = 0u;

    while ((*arg >= '0') && (*arg <= '9'))
    {
        valid = 1u;
        bits = (bits * 10u) + (unsigned long)(*arg - '0');

        if (bits > 100UL)
            return;

        ++arg;
    }

    if ((valid == 0u) || (*arg != '\0'))
        return;

    if ((bits != 8UL) && (bits != 10UL) && (bits != 12UL))
        return;

    Application_SetAdc((uint8_t)bits);
}


/* ---------------------------------------------------------
 * UART command processing
 *
 * Supported commands:
 * START
 * STOP
 * SET_LPF,0
 * SET_LPF,<cutoff>[,<slope_db_per_decade>]
 * SET_WIN,<id>
 * SET_DCMODE,<n>   1 = raw ADC, 2 = midpoint subtraction, 3 = mean subtraction,
 *                  4 = mean subtraction without adding the DC back to bin 0
 * SET_DEC,<n>       send every nth spectrum to the PC (1..255)
 * SET_FS,<hz>       sampling frequency
 * SET_ADC,<bits>   ADC resolution (8, 10 or 12 bits)
 * --------------------------------------------------------- */

void UARTProtocol_ProcessCommands(void)
{
    TxWatchdog();

    uint8_t ch;

    /* Cheap empty test first: PopRx() disables interrupts while it looks. */
    while ((rx_tail != rx_head) && PopRx(&ch))
    {
        if ((ch == '\r') || (ch == '\n'))
        {
            if (command_len > 0u)
            {
                command[command_len] = '\0';

                if (strcmp(command, "START") == 0)
                {
                    Application_StartStreaming();
                }
                else if (strcmp(command, "STOP") == 0)
                {
                    Application_StopStreaming();
                }

                /* Select FFT window. */
                else if (strncmp(command, "SET_WIN,", 8u) == 0)
                {
                    if ((command[8] >= '0') &&
                        (command[8] < (char)('0' + WINDOW_COUNT)) &&
                        (command[9] == '\0'))
                    {
                        FFT_SetWindow(
                            (uint8_t)(command[8] - '0')
                        );
                    }
                }

                /* DC mode: 1 raw, 2 midpoint, 3 mean (DC in bin 0), 4 mean (no DC). */
                else if (strncmp(command, "SET_DCMODE,", 11u) == 0)
                {
                    if ((command[11] >= '1') && (command[11] <= '4') &&
                        (command[12] == '\0'))
                    {
                        Application_SetDcMode(
                            (uint8_t)(command[11] - '0')
                        );
                    }
                }

                /* Send every nth spectrum to the PC. */
                else if (strncmp(command, "SET_DEC,", 8u) == 0)
                {
                    HandleSetDec(&command[8]);
                }

                /* Sampling frequency in Hz. */
                else if (strncmp(command, "SET_FS,", 7u) == 0)
                {
                    HandleSetFs(&command[7]);
                }

                /* ADC resolution and input range. */
                else if (strncmp(command, "SET_ADC,", 8u) == 0)
                {
                    HandleSetAdc(&command[8]);
                }

                /* Enable or disable the digital LPF. */
                else if (strncmp(command, "SET_LPF,", 8u) == 0)
                {
                    HandleSetLpf(&command[8]);
                }

                command_len = 0u;
            }
        }
        else if ((ch >= 32u) && (ch <= 126u))
        {
            if (command_len < (UART_COMMAND_MAX - 1u))
            {
                command[command_len++] = (char)ch;
            }
            else
            {
                command_len = 0u;
            }
        }
    }
}