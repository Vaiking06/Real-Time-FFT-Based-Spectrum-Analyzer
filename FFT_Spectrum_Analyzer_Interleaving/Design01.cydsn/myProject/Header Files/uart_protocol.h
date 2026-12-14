#ifndef UART_PROTOCOL_H
#define UART_PROTOCOL_H

#include <stdint.h>

#define UART_PACKET_CONFIG   0x01u
#define UART_PACKET_SPECTRUM 0x02u
#define UART_PACKET_STATS    0x03u
#define UART_PACKET_SPECTRUM8 0x04u   /* spectrum with 1 byte per bin (8-bit ADC) */
#define UART_PACKET_SPECTRUM12 0x05u  /* 12-bit magnitudes, 2 per 3 bytes (12-bit ADC) */
#define UART_PACKET_SPECTRUM10 0x06u  /* 10-bit magnitudes, 4 per 5 bytes (10-bit ADC) */

#define UART_CONFIG_LEN      31u
#define UART_SPECTRUM_LEN    141u   /* 11 header bytes + 65 bins x 2 bytes */
#define UART_SPECTRUM8_LEN   76u    /* 11 header bytes + 65 bins x 1 byte  */
#define UART_SPECTRUM12_LEN  109u   /* 11 header bytes + 98 (32 pairs x 3 + 1 bin x 2) */
#define UART_SPECTRUM10_LEN  93u    /* 11 header bytes + 82 (16 groups x 5 + 1 bin x 2) */
#define UART_STATS_LEN       11u
#define UART_COMMAND_MAX     48u

/* Returns 1 if the UART transmit DMA was set up, 0 on error. */
uint8_t UARTProtocol_Init(void);

void UARTProtocol_RxByteISR(void);
/* Interrupt of the transmit DMA: called once per packet, when the DMA has
 * copied its last byte into the UART FIFO. */
void UARTProtocol_TxDmaDoneISR(void);

void UARTProtocol_ProcessCommands(void);

/* ADC description sent to the PC in the configuration packet. */
typedef struct
{
    uint8_t resolution_bits;
    uint8_t coding;      /* 0 unsigned straight binary, 1 offset binary, 2 two's complement */
    int32_t v_min_uv;    /* input voltage of code_min, in microvolts */
    int32_t v_max_uv;    /* input voltage of code_max, in microvolts */
    int32_t code_min;
    int32_t code_max;
    int32_t gain_ppm;    /* 1000000 = no gain error */
    int32_t offset_uv;
} UartAdcConfig;

uint8_t UARTProtocol_SendConfig(const UartAdcConfig *cfg);

/*
 * Spectrum packet format, chosen by the ADC resolution (set while streaming is
 * stopped). Magnitudes are in ADC codes, so they never exceed the ADC range:
 *   8 bit    1 byte per bin        UART_PACKET_SPECTRUM8   (76 bytes)
 *   10 bit   4 bins in 5 bytes     UART_PACKET_SPECTRUM10  (93 bytes)
 *   12 bit   2 bins in 3 bytes     UART_PACKET_SPECTRUM12  (109 bytes)
 *   other    2 bytes per bin       UART_PACKET_SPECTRUM    (141 bytes)
 */
void UARTProtocol_SetSpectrumBits(uint8_t adc_bits);

uint8_t UARTProtocol_SendSpectrum(
    uint32_t frame_id,
    uint32_t fs_hz,
    const uint16_t *magnitudes
);

/*
 * Statistics packet: A5 5A 03 + spectrum_rate_hz (u32, little endian) +
 * sample_rate_measured_hz (u32: the sample rate the ADCs really deliver, blocks
 * per second * FFT size; the PC compares it with Fs).
 * Sent by the application once per second. Returns 0 if no TX buffer was
 * free (the caller simply tries again).
 */
uint8_t UARTProtocol_SendStats(uint32_t spectrum_rate_hz, uint32_t sample_rate_measured_hz);

uint8_t UARTProtocol_IsTxBusy(void);

void UARTProtocol_ResetTimingStats(void);

#endif