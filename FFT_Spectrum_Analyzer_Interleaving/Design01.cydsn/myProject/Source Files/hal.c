#include "hal.h"       /* also pulls in project.h (MCU-Specific) */
#include "DMA_1_dma.h" /* MCU-Specific: DMA_1 = ADC_1 acquisition (even samples) */
#include "DMA_3_dma.h" /* MCU-Specific: DMA_3 = ADC_2 acquisition (odd samples)  */
#include "DMA_2_dma.h" /* MCU-Specific: DMA_2 = UART transmission */
#include "DMA_ISR.h"   /* MCU-Specific: DMA_3 block-done interrupt */

/*
 * Setup functions. They run once at start-up (or once per packet), so being
 * normal (non-inline) functions costs nothing. The fast-path functions are
 * always-inline functions in hal.h.
 *
 * TopDesign components used here:
 *   Sample_Clk -> DFF.clk ; DFF.q -> ADC_1.soc ; NOT(DFF.q) -> ADC_2.soc
 *   ADC_1 (ADC_SAR) .eoc -> DMA_1.drq        (DMA_1.nrq not connected)
 *   ADC_2 (ADC_SAR) .eoc -> DMA_3.drq        DMA_3.nrq -> DMA_ISR
 *   UART_1.tx_interrupt  -> DMA_2.drq        DMA_2.nrq -> UART_TX_ISR
 */

/* ---------------------------------------------------------
 * System
 * --------------------------------------------------------- */

void HAL_Init(void)
{
    CyGlobalIntDisable;     /* MCU-Specific: stays off until HAL_GlobalIntEnable() */
}

void HAL_GlobalIntEnable(void)
{
    CyGlobalIntEnable;      /* MCU-Specific */
}

void HAL_CycleCounter_Init(void)
{
    /* SysTick as a free-running 24-bit counter, its periodic interrupt off. */
    CySysTickStart();                           /* MCU-Specific */
    CySysTickDisableInterrupt();                /* MCU-Specific */
    CySysTickSetReload(0x00FFFFFFu);            /* MCU-Specific */
    CySysTickClear();                           /* MCU-Specific */
}

/* ---------------------------------------------------------
 * ADC
 * --------------------------------------------------------- */

void HAL_ADC_Init(void)
{
    ADC_1_Start();                              /* MCU-Specific */
    ADC_2_Start();                              /* MCU-Specific */
}

void HAL_ADC_SetResolution(uint8_t bits)
{
    CyDelayUs(5u);                              /* a running conversion (<= 1.5 us) ends */
    ADC_1_SetResolution(bits);                  /* MCU-Specific: 8, 10 or 12 */
    ADC_2_SetResolution(bits);                  /* MCU-Specific */
}


/* ---------------------------------------------------------
 * Sampling clock (drives the soc input of the ADC)
 * --------------------------------------------------------- */

void HAL_SampleClk_SetDivider(uint16_t divider)
{
    Sample_Clk_SetDividerValue(divider);        /* MCU-Specific */
}

void HAL_SampleClk_Start(void)
{
    Sample_Clk_Start();                         /* MCU-Specific */
}

void HAL_SampleClk_Stop(void)
{
    Sample_Clk_Stop();                          /* MCU-Specific */
}

/* ---------------------------------------------------------
 * Sampling phase of the two interleaved ADCs
 *
 * run = 0: the flip-flop input D is 0, so the next clock edge clears Q.
 * A few edges with run = 0 therefore leave Q = 0 whatever its state was.
 * run = 1: D = NOT(Q), the flip-flop toggles on every Sample_Clk edge:
 * first edge Q = 1 (ADC_1.soc rises), second edge Q = 0 (ADC_2.soc rises) ...
 * --------------------------------------------------------- */

void HAL_SamplePhase_Prime(uint16_t settle_us)
{
    Phase_Ctrl_Write(0u);                       /* MCU-Specific: run = 0 */
    Sample_Clk_Start();                         /* MCU-Specific */
    CyDelayUs(settle_us);                       /* MCU-Specific */
    Sample_Clk_Stop();                          /* MCU-Specific */
    Phase_Ctrl_Write(1u);                       /* MCU-Specific: run = 1 */
}

/* ---------------------------------------------------------
 * ADC acquisition by DMA  (DMA_1)
 *
 * One transfer descriptor (TD) per block, chained in a ring: TD i fills block i
 * and TD (count-1) continues with TD 0. Every TD needs its own request for
 * EVERY burst (no auto-execute-next, which would start each block with a stale,
 * duplicated sample) and signals TERMOUT0 when it is done (-> DMA_ISR).
 * --------------------------------------------------------- */

#define ADC_DMA_BURST_BYTES   2u    /* one 16-bit result per burst */

static uint8_t adc_dma_td_a[HAL_ADC_DMA_MAX_BLOCKS];   /* DMA_1, ADC_1 */
static uint8_t adc_dma_td_b[HAL_ADC_DMA_MAX_BLOCKS];   /* DMA_3, ADC_2 */

uint8_t HAL_ADC_DMA_Init(volatile int16_t *buffers_a, volatile int16_t *buffers_b,
                         uint8_t block_count, uint16_t block_samples)
{
    uint8_t i;
    uint8_t next;
    uint32_t total_samples;
    uint16_t block_bytes;

    if ((block_count == 0u) || (block_count > HAL_ADC_DMA_MAX_BLOCKS) ||
        (block_samples == 0u))
        return HAL_DMA_ERR_RANGE;

    total_samples = (uint32_t)block_count * (uint32_t)block_samples;
    block_bytes = (uint16_t)(block_samples * sizeof(int16_t));

    /* Each channel has ONE upper 16-bit destination address, so each buffer
     * area has to be inside one 64 KB page. */
    if ((HI16((uint32_t)&buffers_a[0]) !=
         HI16((uint32_t)&buffers_a[total_samples - 1u])) ||
        (HI16((uint32_t)&buffers_b[0]) !=
         HI16((uint32_t)&buffers_b[total_samples - 1u])))
        return HAL_DMA_ERR_PAGE;

    (void)DMA_1_DmaInitialize(
        ADC_DMA_BURST_BYTES,                      /* 2 bytes per burst: one 16-bit result */
        1u,                                       /* one request (ADC_1 end of conversion) per burst */
        HI16((uint32_t)ADC_1_SAR_WRK_PTR),
        HI16((uint32_t)&buffers_a[0])
    );

    if (DMA_1_DmaHandle == DMA_INVALID_CHANNEL)
        return HAL_DMA_ERR_CHANNEL;

    (void)DMA_3_DmaInitialize(
        ADC_DMA_BURST_BYTES,
        1u,                                       /* one request (ADC_2 end of conversion) per burst */
        HI16((uint32_t)ADC_2_SAR_WRK_PTR),
        HI16((uint32_t)&buffers_b[0])
    );

    if (DMA_3_DmaHandle == DMA_INVALID_CHANNEL)
    {
        DMA_1_DmaRelease();
        return HAL_DMA_ERR_CHANNEL;
    }

    for (i = 0u; i < block_count; ++i)
    {
        adc_dma_td_a[i] = CyDmaTdAllocate();
        adc_dma_td_b[i] = CyDmaTdAllocate();

        if ((adc_dma_td_a[i] == DMA_INVALID_TD) ||
            (adc_dma_td_b[i] == DMA_INVALID_TD))
        {
            if (adc_dma_td_a[i] != DMA_INVALID_TD)
                CyDmaTdFree(adc_dma_td_a[i]);
            if (adc_dma_td_b[i] != DMA_INVALID_TD)
                CyDmaTdFree(adc_dma_td_b[i]);

            while (i > 0u)
            {
                --i;
                CyDmaTdFree(adc_dma_td_a[i]);
                CyDmaTdFree(adc_dma_td_b[i]);
            }
            DMA_1_DmaRelease();
            DMA_3_DmaRelease();
            return HAL_DMA_ERR_TD;
        }
    }

    for (i = 0u; i < block_count; ++i)
    {
        next = (uint8_t)((i + 1u) % block_count);

        /* ADC_1 (even samples): no TERMOUT, it never raises the interrupt. */
        if (CyDmaTdSetConfiguration(adc_dma_td_a[i], block_bytes, adc_dma_td_a[next],
                (uint8_t)CY_DMA_TD_INC_DST_ADR) != CYRET_SUCCESS)
            return HAL_DMA_ERR_TD_CONFIG;

        if (CyDmaTdSetAddress(adc_dma_td_a[i],
                LO16((uint32_t)ADC_1_SAR_WRK_PTR),
                LO16((uint32_t)&buffers_a[(uint32_t)i * block_samples])) != CYRET_SUCCESS)
            return HAL_DMA_ERR_TD_CONFIG;

        /* ADC_2 (odd samples, always the later of a pair): TERMOUT0 -> DMA_ISR. */
        if (CyDmaTdSetConfiguration(adc_dma_td_b[i], block_bytes, adc_dma_td_b[next],
                (uint8_t)(CY_DMA_TD_INC_DST_ADR | DMA_3__TD_TERMOUT_EN)) != CYRET_SUCCESS)
            return HAL_DMA_ERR_TD_CONFIG;

        if (CyDmaTdSetAddress(adc_dma_td_b[i],
                LO16((uint32_t)ADC_2_SAR_WRK_PTR),
                LO16((uint32_t)&buffers_b[(uint32_t)i * block_samples])) != CYRET_SUCCESS)
            return HAL_DMA_ERR_TD_CONFIG;
    }

    return HAL_DMA_OK;
}

void HAL_ADC_DMA_Disable(void)
{
    (void)CyDmaChDisable(DMA_1_DmaHandle);      /* MCU-Specific */
    (void)CyDmaChDisable(DMA_3_DmaHandle);      /* MCU-Specific */
}

void HAL_ADC_DMA_ClearPending(void)
{
    (void)CyDmaClearPendingDrq(DMA_1_DmaHandle);   /* MCU-Specific */
    (void)CyDmaClearPendingDrq(DMA_3_DmaHandle);   /* MCU-Specific */
    DMA_ISR_ClearPending();                        /* MCU-Specific */
}

uint8_t HAL_ADC_DMA_Start(void)
{
    if (CyDmaChSetInitialTd(DMA_1_DmaHandle, adc_dma_td_a[0]) != CYRET_SUCCESS)
        return 0u;
    if (CyDmaChSetInitialTd(DMA_3_DmaHandle, adc_dma_td_b[0]) != CYRET_SUCCESS)
        return 0u;

    /* preserveTds = 1: the DMA controller restores every TD after it finished. */
    if (CyDmaChEnable(DMA_1_DmaHandle, 1u) != CYRET_SUCCESS)
        return 0u;
    if (CyDmaChEnable(DMA_3_DmaHandle, 1u) != CYRET_SUCCESS)
        return 0u;

    return 1u;
}

void HAL_ADC_DMA_ISR_Start(HAL_IsrHandler handler)
{
    DMA_ISR_StartEx(handler);                   /* MCU-Specific */
}

void HAL_ADC_DMA_ISR_SetPriority(uint8_t priority)
{
    DMA_ISR_SetPriority(priority);              /* MCU-Specific */
}

/* ---------------------------------------------------------
 * UART
 * --------------------------------------------------------- */

void HAL_UART_Init(void)
{
    UART_1_Start();                             /* MCU-Specific */
}

void HAL_UART_RxISR_Start(HAL_IsrHandler handler)
{
    UART_RX_ISR_StartEx(handler);               /* MCU-Specific */
}

void HAL_UART_RxISR_SetPriority(uint8_t priority)
{
    UART_RX_ISR_SetPriority(priority);          /* MCU-Specific */
}

void HAL_UART_RxIrqEnable(void)
{
    UART_1_SetRxInterruptMode(UART_1_RX_STS_FIFO_NOTEMPTY);   /* MCU-Specific */
}

/* ---------------------------------------------------------
 * UART transmission by DMA  (DMA_2)
 *
 * The request is the level of UART_1.tx_interrupt, which is high while the TX
 * FIFO is not full (TX interrupt mode = FIFO_NOT_FULL). One byte is copied per
 * request, so the DMA runs exactly as fast as the UART can take the bytes.
 * One TD sends one packet; it disables the channel when done and signals
 * TERMOUT0 (-> UART_TX_ISR). The TD is rewritten for every packet.
 * --------------------------------------------------------- */

static uint8_t uart_tx_dma_td = DMA_INVALID_TD;

uint8_t HAL_UART_TxDMA_Init(volatile uint8_t *buffers, uint16_t total_bytes)
{
    if (total_bytes == 0u)
        return HAL_DMA_ERR_RANGE;

    /* One upper 16-bit source address for the whole channel. */
    if (HI16((uint32_t)&buffers[0]) !=
        HI16((uint32_t)&buffers[total_bytes - 1u]))
        return HAL_DMA_ERR_PAGE;

    (void)DMA_2_DmaInitialize(
        1u,                                       /* 1 byte per burst */
        1u,                                       /* one request per burst */
        HI16((uint32_t)&buffers[0]),
        HI16((uint32_t)UART_1_TXDATA_PTR)
    );

    if (DMA_2_DmaHandle == DMA_INVALID_CHANNEL)
        return HAL_DMA_ERR_CHANNEL;

    uart_tx_dma_td = CyDmaTdAllocate();

    if (uart_tx_dma_td == DMA_INVALID_TD)
    {
        DMA_2_DmaRelease();
        return HAL_DMA_ERR_TD;
    }

    /* tx_interrupt = "TX FIFO not full" is the DMA request. The CPU no longer
     * takes a TX interrupt per FIFO refill. */
    UART_1_SetTxInterruptMode(UART_1_TX_STS_FIFO_NOT_FULL);   /* MCU-Specific */

    return HAL_DMA_OK;
}

uint8_t HAL_UART_TxDMA_Start(const volatile uint8_t *data, uint16_t length)
{
    if ((data == 0) || (length == 0u))
        return 0u;

    /*
     * Start from a clean channel. This function is also called from the DMA-done
     * interrupt itself (back-to-back packets): make sure the channel has really
     * finished (CyDmaChDisable waits for an active TD) before the descriptor is
     * rewritten and the channel is enabled again, so that a late "channel done"
     * of the previous packet can never switch off or overwrite the new one.
     */
    (void)CyDmaChDisable(DMA_2_DmaHandle);

    /* One packet, then the channel disables itself and signals TERMOUT0. */
    if (CyDmaTdSetConfiguration(uart_tx_dma_td, length, CY_DMA_DISABLE_TD,
            (uint8_t)(CY_DMA_TD_INC_SRC_ADR | DMA_2__TD_TERMOUT_EN)) != CYRET_SUCCESS)
        return 0u;

    if (CyDmaTdSetAddress(uart_tx_dma_td,
            LO16((uint32_t)data),
            LO16((uint32_t)UART_1_TXDATA_PTR)) != CYRET_SUCCESS)
        return 0u;

    if (CyDmaChSetInitialTd(DMA_2_DmaHandle, uart_tx_dma_td) != CYRET_SUCCESS)
        return 0u;

    /* preserveTds = 0: the TD is rewritten for every packet, so the DMA controller
     * must NOT restore an old copy of it when the packet has finished. */
    if (CyDmaChEnable(DMA_2_DmaHandle, 0u) != CYRET_SUCCESS)
        return 0u;

    return 1u;
}

void HAL_UART_TxDMA_Abort(void)
{
    (void)CyDmaChDisable(DMA_2_DmaHandle);          /* MCU-Specific */
    (void)CyDmaClearPendingDrq(DMA_2_DmaHandle);    /* MCU-Specific */
}

/*
 * UART_TX_ISR is fed by DMA_2.nrq: it fires once per packet, when the last
 * byte has been copied into the UART FIFO.
 */
void HAL_UART_TxDMA_ISR_Start(HAL_IsrHandler handler)
{
    UART_TX_ISR_StartEx(handler);               /* MCU-Specific */
}

void HAL_UART_TxDMA_ISR_SetPriority(uint8_t priority)
{
    UART_TX_ISR_SetPriority(priority);          /* MCU-Specific */
}